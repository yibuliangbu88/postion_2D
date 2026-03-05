#include "position_comm_bridge/usb_transport.hpp"

#include <libusb-1.0/libusb.h>

namespace position_comm_bridge
{

UsbTransport::UsbTransport(const UsbConfig &cfg)
: cfg_(cfg), ctx_(nullptr), handle_(nullptr), kernel_detached_(false), opened_(false)
{
}

UsbTransport::~UsbTransport()
{
  close();
}

bool UsbTransport::open()
{
  if (opened_)
  {
    return true;
  }

  if (libusb_init(&ctx_) != LIBUSB_SUCCESS)
  {
    ctx_ = nullptr;
    return false;
  }

  handle_ = libusb_open_device_with_vid_pid(ctx_, cfg_.vid, cfg_.pid);
  if (handle_ == nullptr)
  {
    libusb_exit(ctx_);
    ctx_ = nullptr;
    return false;
  }

  if (libusb_kernel_driver_active(handle_, cfg_.interface_number) == 1)
  {
    if (libusb_detach_kernel_driver(handle_, cfg_.interface_number) == LIBUSB_SUCCESS)
    {
      kernel_detached_ = true;
    }
  }

  if (libusb_claim_interface(handle_, cfg_.interface_number) != LIBUSB_SUCCESS)
  {
    libusb_close(handle_);
    handle_ = nullptr;
    libusb_exit(ctx_);
    ctx_ = nullptr;
    return false;
  }

  opened_ = true;
  return true;
}

void UsbTransport::close()
{
  if (!opened_)
  {
    return;
  }

  libusb_release_interface(handle_, cfg_.interface_number);

  if (kernel_detached_)
  {
    libusb_attach_kernel_driver(handle_, cfg_.interface_number);
    kernel_detached_ = false;
  }

  libusb_close(handle_);
  handle_ = nullptr;

  libusb_exit(ctx_);
  ctx_ = nullptr;

  opened_ = false;
}

bool UsbTransport::send(const std::vector<uint8_t> &data)
{
  if (!opened_ || handle_ == nullptr || data.empty())
  {
    return false;
  }

  int transferred = 0;
  int ret = libusb_bulk_transfer(
      handle_,
      cfg_.ep_out,
      const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(data.data())),
      static_cast<int>(data.size()),
      &transferred,
      cfg_.timeout_ms);

  if (ret != LIBUSB_SUCCESS)
  {
    return false;
  }

  return transferred == static_cast<int>(data.size());
}

bool UsbTransport::receive(std::vector<uint8_t> &data)
{
  data.clear();

  if (!opened_ || handle_ == nullptr)
  {
    return false;
  }

  std::vector<uint8_t> buf(static_cast<std::size_t>(cfg_.max_rx_bytes), 0U);
  int transferred = 0;

  int ret = libusb_bulk_transfer(
      handle_,
      cfg_.ep_in,
      reinterpret_cast<unsigned char *>(buf.data()),
      static_cast<int>(buf.size()),
      &transferred,
      cfg_.timeout_ms);

  if (ret == LIBUSB_ERROR_TIMEOUT)
  {
    return false;
  }

  if (ret != LIBUSB_SUCCESS || transferred <= 0)
  {
    return false;
  }

  data.assign(buf.begin(), buf.begin() + transferred);
  return true;
}

}  // namespace position_comm_bridge
