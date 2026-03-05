#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/Pose2D.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8MultiArray.h>

#include "position_comm_bridge/usb_transport.hpp"

namespace position_comm_bridge
{

static uint32_t parseU32(const std::string &text, uint32_t default_value)
{
  try
  {
    return static_cast<uint32_t>(std::stoul(text, nullptr, 0));
  }
  catch (...)
  {
    return default_value;
  }
}

static std::string bytesToHex(const std::vector<uint8_t> &data)
{
  std::ostringstream oss;
  oss << std::uppercase << std::hex << std::setfill('0');
  for (std::size_t i = 0; i < data.size(); ++i)
  {
    if (i > 0)
    {
      oss << ' ';
    }
    oss << std::setw(2) << static_cast<int>(data[i]);
  }
  return oss.str();
}

static bool hexPairToByte(char hi, char lo, uint8_t &out)
{
  auto hexVal = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
  };

  const int h = hexVal(hi);
  const int l = hexVal(lo);
  if (h < 0 || l < 0)
  {
    return false;
  }

  out = static_cast<uint8_t>((h << 4) | l);
  return true;
}

static bool parseHexString(const std::string &input, std::vector<uint8_t> &out)
{
  out.clear();

  std::string text = input;
  std::replace(text.begin(), text.end(), ',', ' ');

  std::stringstream ss(text);
  std::string token;
  while (ss >> token)
  {
    if (token.size() >= 2U && token[0] == '0' && (token[1] == 'x' || token[1] == 'X'))
    {
      token = token.substr(2);
    }

    if (token.empty() || token.size() > 2U)
    {
      out.clear();
      return false;
    }

    uint8_t value = 0U;
    if (token.size() == 1U)
    {
      if (!hexPairToByte('0', token[0], value))
      {
        out.clear();
        return false;
      }
    }
    else
    {
      if (!hexPairToByte(token[0], token[1], value))
      {
        out.clear();
        return false;
      }
    }

    out.push_back(value);
  }

  if (!out.empty())
  {
    return true;
  }

  std::string compact;
  compact.reserve(input.size());
  for (char c : input)
  {
    if (std::isxdigit(static_cast<unsigned char>(c)) != 0)
    {
      compact.push_back(c);
    }
  }

  if (compact.size() < 2U || (compact.size() % 2U) != 0U)
  {
    return false;
  }

  for (std::size_t i = 0; i < compact.size(); i += 2U)
  {
    uint8_t value = 0U;
    if (!hexPairToByte(compact[i], compact[i + 1U], value))
    {
      out.clear();
      return false;
    }
    out.push_back(value);
  }

  return !out.empty();
}

class PositionUsbBridgeNode
{
public:
  PositionUsbBridgeNode()
  : nh_(),
    pnh_("~"),
    max_frames_per_poll_(10),
    latest_x_m_(0.0),
    latest_y_m_(0.0),
    latest_yaw_rad_(0.0),
    pose_valid_(false)
  {
    UsbConfig cfg;
    std::string vid_text;
    std::string pid_text;
    std::string ep_in_text;
    std::string ep_out_text;
    std::string iface_text;

    pnh_.param<std::string>("usb/vid", vid_text, std::string("0x0483"));
    pnh_.param<std::string>("usb/pid", pid_text, std::string("0x5740"));
    pnh_.param<std::string>("usb/ep_in", ep_in_text, std::string("0x81"));
    pnh_.param<std::string>("usb/ep_out", ep_out_text, std::string("0x01"));
    pnh_.param<std::string>("usb/interface", iface_text, std::string("0"));
    pnh_.param<int>("usb/timeout_ms", cfg.timeout_ms, 20);
    pnh_.param<int>("usb/max_rx_bytes", cfg.max_rx_bytes, 256);
    pnh_.param<int>("max_frames_per_poll", max_frames_per_poll_, 10);

    cfg.vid = static_cast<uint16_t>(parseU32(vid_text, 0x0483U));
    cfg.pid = static_cast<uint16_t>(parseU32(pid_text, 0x5740U));
    cfg.ep_in = static_cast<uint8_t>(parseU32(ep_in_text, 0x81U));
    cfg.ep_out = static_cast<uint8_t>(parseU32(ep_out_text, 0x01U));
    cfg.interface_number = static_cast<uint8_t>(parseU32(iface_text, 0U));

    transport_.reset(new UsbTransport(cfg));
    if (!transport_->open())
    {
      ROS_FATAL("usb transport open failed");
      ros::shutdown();
      return;
    }

    tx_hex_sub_ = nh_.subscribe("tx_hex", 20, &PositionUsbBridgeNode::onTxHex, this);
    tx_raw_sub_ = nh_.subscribe("tx_raw", 20, &PositionUsbBridgeNode::onTxRaw, this);

    rx_hex_pub_ = nh_.advertise<std_msgs::String>("rx_hex", 20);
    rx_raw_pub_ = nh_.advertise<std_msgs::UInt8MultiArray>("rx_raw", 20);
    pose_vel_pub_ = nh_.advertise<geometry_msgs::Pose2D>("pose_vel", 20);

    double poll_hz = 500.0;
    double pose_pub_hz = 50.0;
    pnh_.param<double>("rx_poll_hz", poll_hz, 500.0);
    pnh_.param<double>("pose_pub_hz", pose_pub_hz, 50.0);
    if (poll_hz < 1.0)
    {
      poll_hz = 1.0;
    }
    if (pose_pub_hz < 1.0)
    {
      pose_pub_hz = 1.0;
    }

    poll_timer_ = nh_.createTimer(ros::Duration(1.0 / poll_hz), &PositionUsbBridgeNode::onPollRx, this);
    pose_pub_timer_ = nh_.createTimer(ros::Duration(1.0 / pose_pub_hz), &PositionUsbBridgeNode::onPosePub, this);

    ROS_INFO("position_usb_bridge_node started");
  }

private:
  static bool parsePoseTelemetryLine(const std::string &line, double &x_mm, double &y_mm, double &yaw_rad)
  {
    /* Expected frame from MCU:
     * X_MM=123,Y_MM=-45,YAW_RAD=+1.570,SLIP=0,STATE=1 */
    return std::sscanf(line.c_str(), "X_MM=%lf,Y_MM=%lf,YAW_RAD=%lf", &x_mm, &y_mm, &yaw_rad) == 3;
  }

  void processRxText(const std::vector<uint8_t> &data)
  {
    for (uint8_t ch : data)
    {
      if ((ch == '\r') || (ch == '\n') || (ch == '\t') ||
          ((ch >= 32U) && (ch <= 126U)))
      {
        rx_text_buf_.push_back(static_cast<char>(ch));
      }
    }

    std::size_t pos = std::string::npos;
    while ((pos = rx_text_buf_.find('\n')) != std::string::npos)
    {
      std::string line = rx_text_buf_.substr(0, pos);
      rx_text_buf_.erase(0, pos + 1U);

      while (!line.empty() && ((line.back() == '\r') || (line.back() == '\n')))
      {
        line.pop_back();
      }

      if (line.empty())
      {
        continue;
      }

      double x_mm = 0.0;
      double y_mm = 0.0;
      double yaw_rad = 0.0;
      if (parsePoseTelemetryLine(line, x_mm, y_mm, yaw_rad))
      {
        latest_x_m_ = x_mm / 1000.0;  // mm -> m
        latest_y_m_ = y_mm / 1000.0;  // mm -> m
        latest_yaw_rad_ = yaw_rad;    // already rad
        pose_valid_ = true;
      }
    }

    if (rx_text_buf_.size() > 1024U)
    {
      rx_text_buf_.erase(0, rx_text_buf_.size() - 1024U);
    }
  }

  void publishRx(const std::vector<uint8_t> &data)
  {
    std_msgs::UInt8MultiArray raw_msg;
    raw_msg.data = data;
    rx_raw_pub_.publish(raw_msg);

    std_msgs::String hex_msg;
    hex_msg.data = bytesToHex(data);
    rx_hex_pub_.publish(hex_msg);

    processRxText(data);
  }

  void onTxHex(const std_msgs::String::ConstPtr &msg)
  {
    std::vector<uint8_t> data;
    if (!parseHexString(msg->data, data))
    {
      ROS_WARN_STREAM("tx_hex parse failed: " << msg->data);
      return;
    }

    if (!transport_->send(data))
    {
      ROS_WARN("usb tx_hex send failed");
    }
  }

  void onTxRaw(const std_msgs::UInt8MultiArray::ConstPtr &msg)
  {
    if (!transport_->send(msg->data))
    {
      ROS_WARN("usb tx_raw send failed");
    }
  }

  void onPollRx(const ros::TimerEvent &)
  {
    for (int i = 0; i < max_frames_per_poll_; ++i)
    {
      std::vector<uint8_t> data;
      if (!transport_->receive(data))
      {
        break;
      }

      if (!data.empty())
      {
        publishRx(data);
      }
    }
  }

  void onPosePub(const ros::TimerEvent &)
  {
    geometry_msgs::Pose2D pose_msg;

    if (!pose_valid_)
    {
      return;
    }

    pose_msg.x = latest_x_m_;
    pose_msg.y = latest_y_m_;
    pose_msg.theta = latest_yaw_rad_;
    pose_vel_pub_.publish(pose_msg);
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  std::unique_ptr<UsbTransport> transport_;

  ros::Subscriber tx_hex_sub_;
  ros::Subscriber tx_raw_sub_;
  ros::Publisher rx_hex_pub_;
  ros::Publisher rx_raw_pub_;
  ros::Publisher pose_vel_pub_;
  ros::Timer poll_timer_;
  ros::Timer pose_pub_timer_;

  int max_frames_per_poll_;
  std::string rx_text_buf_;
  double latest_x_m_;
  double latest_y_m_;
  double latest_yaw_rad_;
  bool pose_valid_;
};

}  // namespace position_comm_bridge

int main(int argc, char **argv)
{
  ros::init(argc, argv, "position_usb_bridge_node");
  position_comm_bridge::PositionUsbBridgeNode node;
  ros::spin();
  return 0;
}
