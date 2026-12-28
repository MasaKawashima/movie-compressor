// Raw 8N1 serial port, safe to unplug and reopen.
#pragma once
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <mutex>
#include <string>

class SerialPort {
 public:
  ~SerialPort() { close(); }

  // Empty string on success, otherwise the reason.
  std::string open(const std::string& path, int baud) {
    speed_t speed;
    switch (baud) {
      case 115200: speed = B115200; break;
      case 460800: speed = B460800; break;
      case 921600: speed = B921600; break;
      default: return "unsupported baud rate";
    }
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return std::strerror(errno);
    termios t{};
    if (::tcgetattr(fd, &t) != 0) return fail(fd);
    ::cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSTOPB);
    ::cfsetspeed(&t, speed);
    if (::tcsetattr(fd, TCSANOW, &t) != 0) return fail(fd);
    ::ioctl(fd, TIOCEXCL);
    ::tcflush(fd, TCIFLUSH);
    std::lock_guard<std::mutex> lock(m_);
    fd_ = fd;
    return "";
  }
  void close() {
    std::lock_guard<std::mutex> lock(m_);
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }
  // Bytes read, 0 after a timeout, -1 when the device is gone. Reader thread only, like open() and close().
  int read(uint8_t* buf, size_t n, int timeout_ms) {
    pollfd p{fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, timeout_ms);
    if (r == 0 || (r < 0 && errno == EINTR)) return 0;
    if (r < 0) return -1;
    if (!(p.revents & POLLIN)) return -1;
    const ssize_t got = ::read(fd_, buf, n);
    if (got > 0) return static_cast<int>(got);
    return got < 0 && (errno == EAGAIN || errno == EINTR) ? 0 : -1;
  }
  bool write(const std::string& s) {
    std::lock_guard<std::mutex> lock(m_);
    return fd_ >= 0 && ::write(fd_, s.data(), s.size()) == static_cast<ssize_t>(s.size());
  }

 private:
  static std::string fail(int fd) {
    const std::string why = std::strerror(errno);
    ::close(fd);
    return why;
  }
  std::mutex m_;
  int fd_ = -1;
};
