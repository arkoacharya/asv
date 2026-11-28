#include "vn200_driver/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fstream>

namespace vn200
{
namespace
{
speed_t toSpeed(uint32_t baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
  }
}

std::string errnoText(const std::string & what)
{
  return what + ": " + std::strerror(errno);
}
}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::isSupportedBaud(uint32_t baud)
{
  return toSpeed(baud) != 0;
}

void SerialPort::open(const std::string & path, uint32_t baud)
{
  close();
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    if (errno == EACCES) {
      throw SerialError(errnoText("open " + path) +
              " (add your user to the 'dialout' group, then log out and back in)");
    }
    throw SerialError(errnoText("open " + path));
  }
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd);
    throw SerialError(path + " is already in use by another process (another driver instance, "
            "minicom/screen, or ModemManager)");
  }
  fd_ = fd;
  path_ = path;
  try {
    applyTermios(baud);
  } catch (...) {
    close();
    throw;
  }
  // Refuse further opens of this tty by other non-root processes while we hold it.
  (void)::ioctl(fd_, TIOCEXCL);

  // Ask the USB-serial driver for low latency. For ftdi_sio this sets the latency timer to
  // 1 ms (default is 16 ms, which batches bytes and adds up to 16 ms of delay).
  struct serial_struct ss;
  low_latency_ = false;
  if (::ioctl(fd_, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;
    low_latency_ = ::ioctl(fd_, TIOCSSERIAL, &ss) == 0;
  }
  flushInput();
}

void SerialPort::applyTermios(uint32_t baud)
{
  const speed_t speed = toSpeed(baud);
  if (speed == 0) {
    throw SerialError("unsupported baud rate " + std::to_string(baud));
  }
  termios tio{};
  if (::tcgetattr(fd_, &tio) != 0) {
    throw SerialError(errnoText("tcgetattr " + path_));
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;
  tio.c_iflag &= ~(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
    throw SerialError(errnoText("tcsetattr " + path_));
  }
  baud_ = baud;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    // TIOCEXCL is a property of the tty, not of our fd: if anyone else still holds the tty
    // (the simulator's pty slave, a stray process), it outlives our close and our own reopen
    // after a reset fails with EBUSY for non-root users (E-012). Clear it first.
    (void)::ioctl(fd_, TIOCNXCL);
    ::flock(fd_, LOCK_UN);
    ::close(fd_);
    fd_ = -1;
  }
}

void SerialPort::setBaud(uint32_t baud)
{
  if (fd_ < 0) {
    throw SerialError("setBaud on a closed port");
  }
  ::tcdrain(fd_);
  applyTermios(baud);
}

std::size_t SerialPort::read(uint8_t * buffer, std::size_t capacity, std::chrono::milliseconds timeout)
{
  if (fd_ < 0) {
    throw SerialError("read on a closed port");
  }
  pollfd pfd{fd_, POLLIN, 0};
  const int rc = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
  if (rc < 0) {
    if (errno == EINTR) {
      return 0;
    }
    throw SerialError(errnoText("poll " + path_));
  }
  if (rc == 0) {
    return 0;
  }
  if (pfd.revents & (POLLERR | POLLNVAL)) {
    throw SerialError("serial device error on " + path_);
  }
  const ssize_t n = ::read(fd_, buffer, capacity);
  if (n > 0) {
    return static_cast<std::size_t>(n);
  }
  if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
    return 0;
  }
  // POLLIN/POLLHUP with nothing to read, EIO or ENXIO: the USB device was unplugged.
  throw SerialError("serial device disconnected: " + path_);
}

void SerialPort::write(std::string_view data)
{
  if (fd_ < 0) {
    throw SerialError("write on a closed port");
  }
  std::size_t done = 0;
  while (done < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + done, data.size() - done);
    if (n > 0) {
      done += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
      throw SerialError(errnoText("write " + path_));
    }
    pollfd pfd{fd_, POLLOUT, 0};
    if (::poll(&pfd, 1, 200) <= 0) {
      throw SerialError("write timeout on " + path_);
    }
  }
}

void SerialPort::flushInput()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
}

int SerialPort::latencyTimerMs() const
{
  char resolved[PATH_MAX];
  if (path_.empty() || ::realpath(path_.c_str(), resolved) == nullptr) {
    return -1;
  }
  std::string name(resolved);
  name = name.substr(name.find_last_of('/') + 1);
  std::ifstream f("/sys/bus/usb-serial/devices/" + name + "/latency_timer");
  int ms = -1;
  if (f >> ms) {
    return ms;
  }
  return -1;
}

}  // namespace vn200
