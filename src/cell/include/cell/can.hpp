// The CAN bus between the PC and the arm's device controller.
//
// "vcan0" or any other name opens a SocketCAN interface. "udp:7700" sends the same frames over
// UDP on this computer, for systems whose kernel has no vcan (Docker Desktop on a Mac).
#pragma once
#include <arpa/inet.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>

namespace cell {

constexpr uint32_t kHeartbeat = 0x701;  // data: state, counter
constexpr uint32_t kJoint = 0x180;      // + 1 to 6; position, velocity, temperature

class CanBus {
 public:
  explicit CanBus(const std::string& name) {
    if (name.rfind("udp:", 0) == 0) {
      fd_ = socket(AF_INET, SOCK_DGRAM, 0);
      sockaddr_in a{};
      a.sin_family = AF_INET;
      a.sin_port = htons(static_cast<uint16_t>(std::stoi(name.substr(4))));
      a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      check(fd_ >= 0 && bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0, name);
    } else {
      fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
      check(fd_ >= 0, "SocketCAN");
      ifreq r{};
      std::strncpy(r.ifr_name, name.c_str(), IFNAMSIZ - 1);
      check(ioctl(fd_, SIOCGIFINDEX, &r) == 0, name);
      sockaddr_can a{};
      a.can_family = AF_CAN;
      a.can_ifindex = r.ifr_ifindex;
      check(bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0, name);
    }
    timeval t{0, 200000};  // so that the reader can end
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &t, sizeof t);
  }
  ~CanBus() { close(fd_); }
  CanBus(const CanBus&) = delete;
  CanBus& operator=(const CanBus&) = delete;

  /** The next frame, or nothing within 0.2 s. */
  std::optional<can_frame> read() {
    can_frame f{};
    ssize_t n = ::read(fd_, &f, sizeof f);
    if (n != static_cast<ssize_t>(sizeof f) || f.can_dlc > 8) return std::nullopt;
    return f;
  }

 private:
  static void check(bool ok, const std::string& what) {
    if (!ok) throw std::runtime_error("CAN " + what + ": " + std::strerror(errno));
  }
  int fd_ = -1;
};

}  // namespace cell
