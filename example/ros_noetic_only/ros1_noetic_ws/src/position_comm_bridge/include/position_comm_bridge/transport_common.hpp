#ifndef POSITION_COMM_BRIDGE_TRANSPORT_COMMON_HPP
#define POSITION_COMM_BRIDGE_TRANSPORT_COMMON_HPP

#include <cstdint>
#include <vector>

namespace position_comm_bridge
{

class ITransport
{
public:
  virtual ~ITransport() = default;

  virtual bool open() = 0;
  virtual void close() = 0;

  virtual bool send(const std::vector<uint8_t> &data) = 0;
  virtual bool receive(std::vector<uint8_t> &data) = 0;
};

}  // namespace position_comm_bridge

#endif  // POSITION_COMM_BRIDGE_TRANSPORT_COMMON_HPP
