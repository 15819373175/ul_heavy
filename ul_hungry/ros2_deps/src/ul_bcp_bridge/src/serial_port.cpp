#include "ul_bcp_bridge/serial_port.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace ul_bcp
{
namespace
{

speed_t baud_constant(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
#ifdef B230400
    case 230400: return B230400;
#endif
    default: return 0;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & device, int baud_rate)
{
  close();
  const speed_t speed = baud_constant(baud_rate);
  if (speed == 0) {
    last_error_ = "unsupported baud rate: " + std::to_string(baud_rate);
    return false;
  }

  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    set_error("open " + device);
    return false;
  }

  // Both locks are intentional: flock prevents another bridge process from
  // owning the port; TIOCEXCL blocks unrelated opens after this one.
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    set_error("exclusive lock " + device);
    close();
    return false;
  }
#ifdef TIOCEXCL
  if (::ioctl(fd_, TIOCEXCL) != 0) {
    set_error("TIOCEXCL " + device);
    close();
    return false;
  }
#endif

  termios config{};
  if (::tcgetattr(fd_, &config) != 0) {
    set_error("tcgetattr " + device);
    close();
    return false;
  }
  ::cfmakeraw(&config);
  ::cfsetispeed(&config, speed);
  ::cfsetospeed(&config, speed);
  config.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
  config.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
  config.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
  config.c_cflag &= static_cast<tcflag_t>(~PARENB);
  config.c_cflag = (config.c_cflag & static_cast<tcflag_t>(~CSIZE)) | CS8;
  config.c_cc[VMIN] = 0;
  config.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &config) != 0) {
    set_error("tcsetattr " + device);
    close();
    return false;
  }
  ::tcflush(fd_, TCIOFLUSH);
  last_error_.clear();
  return true;
}

void SerialPort::close() noexcept
{
  if (fd_ >= 0) {
    ::flock(fd_, LOCK_UN);
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::is_open() const noexcept
{
  return fd_ >= 0;
}

bool SerialPort::write_all(const std::vector<std::uint8_t> & bytes)
{
  if (!is_open()) {
    last_error_ = "write requested while serial port is closed";
    return false;
  }
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const ssize_t count = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd descriptor{fd_, POLLOUT, 0};
      if (::poll(&descriptor, 1, 10) > 0) {
        continue;
      }
    }
    set_error("serial write");
    close();
    return false;
  }
  return true;
}

std::vector<std::uint8_t> SerialPort::read_available(std::size_t maximum_bytes)
{
  std::vector<std::uint8_t> output;
  if (!is_open() || maximum_bytes == 0U) {
    return output;
  }
  output.reserve(maximum_bytes);
  std::uint8_t chunk[512];
  while (output.size() < maximum_bytes) {
    const std::size_t wanted = std::min(sizeof(chunk), maximum_bytes - output.size());
    const ssize_t count = ::read(fd_, chunk, wanted);
    if (count > 0) {
      output.insert(output.end(), chunk, chunk + count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count == 0 || (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))) {
      break;
    }
    set_error("serial read");
    close();
    break;
  }
  return output;
}

const std::string & SerialPort::last_error() const noexcept
{
  return last_error_;
}

void SerialPort::set_error(const std::string & operation)
{
  last_error_ = operation + ": " + std::strerror(errno);
}

}  // namespace ul_bcp
