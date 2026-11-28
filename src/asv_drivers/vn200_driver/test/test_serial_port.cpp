// SerialPort against a pseudo-terminal, held open by a second party the way vn200_sim.py
// (or any other process) holds a tty.

#include <fcntl.h>
#include <pty.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include "vn200_driver/serial_port.hpp"

using vn200::SerialPort;

namespace
{
struct Pty
{
  int master{-1}, slave{-1};
  std::string path;
  Pty()
  {
    char name[256];
    if (::openpty(&master, &slave, name, nullptr, nullptr) == 0) {
      path = name;
    }
  }
  ~Pty()
  {
    if (slave >= 0) {::close(slave);}
    if (master >= 0) {::close(master);}
  }
  /// TIOCGEXCL: is the tty in exclusive mode? Works as root too (root only bypasses the check).
  int exclusive() const
  {
    int excl = -1;
    return ::ioctl(slave, TIOCGEXCL, &excl) == 0 ? excl : -1;
  }
};
}  // namespace

TEST(SerialPort, ExclusiveWhileOpenAndReleasedOnClose)
{
  Pty pty;
  ASSERT_FALSE(pty.path.empty());
  SerialPort port;
  port.open(pty.path, 921600);
  EXPECT_EQ(pty.exclusive(), 1) << "other non-root processes must not open the port while we hold it";
  port.close();
  // E-012: the tty outlives our fd (another party holds it); exclusive mode must not, or our
  // own reopen after a VN-200 reset fails with EBUSY for a non-root user.
  EXPECT_EQ(pty.exclusive(), 0);
  port.open(pty.path, 921600);
  EXPECT_EQ(pty.exclusive(), 1);
}

TEST(SerialPort, SecondOpenerIsRefused)
{
  Pty pty;
  ASSERT_FALSE(pty.path.empty());
  SerialPort a, b;
  a.open(pty.path, 115200);
  EXPECT_THROW(b.open(pty.path, 115200), std::exception);  // flock (and TIOCEXCL for non-root)
  a.close();
  EXPECT_NO_THROW(b.open(pty.path, 115200));
}
