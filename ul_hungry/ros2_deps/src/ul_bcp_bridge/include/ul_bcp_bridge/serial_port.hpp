#ifndef UL_BCP_BRIDGE__SERIAL_PORT_HPP_
#define UL_BCP_BRIDGE__SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ul_bcp
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  bool open(const std::string & device, int baud_rate);
  void close() noexcept;
  bool is_open() const noexcept;
  bool write_all(const std::vector<std::uint8_t> & bytes);
  std::vector<std::uint8_t> read_available(std::size_t maximum_bytes = 4096U);
  const std::string & last_error() const noexcept;

private:
  void set_error(const std::string & operation);

  int fd_{-1};
  std::string last_error_;
};

}  // namespace ul_bcp

#endif  // UL_BCP_BRIDGE__SERIAL_PORT_HPP_
