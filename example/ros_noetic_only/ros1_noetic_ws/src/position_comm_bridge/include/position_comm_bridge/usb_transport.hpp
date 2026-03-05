#ifndef POSITION_COMM_BRIDGE_USB_TRANSPORT_HPP
#define POSITION_COMM_BRIDGE_USB_TRANSPORT_HPP

#include <cstdint>
#include <vector>

#include "position_comm_bridge/transport_common.hpp"

struct libusb_context;
struct libusb_device_handle;

namespace position_comm_bridge
{

struct UsbConfig
{
  uint16_t vid = 0x0483;
  uint16_t pid = 0x5740;
  uint8_t interface_number = 0;
  uint8_t ep_in = 0x81;
  uint8_t ep_out = 0x01;
  int timeout_ms = 20;
  int max_rx_bytes = 256;
};

class UsbTransport : public ITransport
{
public:
  explicit UsbTransport(const UsbConfig &cfg);
  ~UsbTransport() override;

  bool open() override;
  void close() override;

  bool send(const std::vector<uint8_t> &data) override;
  bool receive(std::vector<uint8_t> &data) override;

private:
  UsbConfig cfg_;
  libusb_context *ctx_;
  libusb_device_handle *handle_;
  bool kernel_detached_;
  bool opened_;
};

}  // namespace position_comm_bridge

#endif  // POSITION_COMM_BRIDGE_USB_TRANSPORT_HPP
