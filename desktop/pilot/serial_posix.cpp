#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <vector>

#include "radio_link.h"

namespace kp::pilot {

namespace {
class Port final : public SerialPort {
public:
  explicit Port(int fd) : _fd(fd) {}
  ~Port() override { ::close(_fd); }
  int read(char *into, int most) override {
    const ssize_t n = ::read(_fd, into, static_cast<size_t>(most));
    if (n > 0) return static_cast<int>(n);
    return n < 0 && (errno == EAGAIN || errno == EINTR) ? 0 : -1;
  }
  bool write(const char *data, int n) override {
    const ssize_t w = ::write(_fd, data, static_cast<size_t>(n));
    return w >= 0 || errno == EAGAIN || errno == EINTR;  // (a full one: this line is lost, the next is as good)
  }

private:
  int _fd;
};
}  // namespace

std::vector<PocketPort> pocket_ports() {
  std::vector<PocketPort> out;
  if (const char *one = std::getenv("HOVER_PORT")) {  // (the tests')
    const char *says = std::getenv("HOVER_PORT_SAYS");
    out.push_back({one, says ? whose_port({says}) : Whose::Radio, says ? says : ""});
  }
  if (DIR *d = opendir("/sys/class/tty")) {
    while (const dirent *e = readdir(d)) {
      if (std::strncmp(e->d_name, "ttyACM", 6) != 0) continue;
      std::string id;
      std::ifstream(std::string("/sys/class/tty/") + e->d_name + "/device/../idVendor") >> id;
      std::string says;
      std::getline(std::ifstream(std::string("/sys/class/tty/") + e->d_name + "/device/../product"), says);
      if (id == "0483" || id == "1209") out.push_back({std::string("/dev/") + e->d_name, whose_port({says}), says});
    }
    closedir(d);
  }
  return out;
}

std::unique_ptr<SerialPort> open_port(const std::string &name) {
  const int fd = ::open(name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) return nullptr;
  termios t{};
  if (tcgetattr(fd, &t) == 0) {
    cfmakeraw(&t);
    cfsetspeed(&t, B115200);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
  }
  return std::make_unique<Port>(fd);
}

std::string pocket_card() {
  const char *user = std::getenv("USER");
  for (const std::string &root : {std::string("/media/") + (user ? user : ""), std::string("/run/media/") + (user ? user : ""), std::string("/Volumes")})
    if (DIR *d = opendir(root.c_str())) {
      std::string found;
      while (const dirent *e = readdir(d)) {
        const std::string at = root + "/" + e->d_name;
        struct stat s{};
        if (e->d_name[0] != '.' && !stat((at + "/RADIO").c_str(), &s) && !stat((at + "/MODELS").c_str(), &s)) found = at;
      }
      closedir(d);
      if (!found.empty()) return found;
    }
  return "";
}

}  // namespace kp::pilot
