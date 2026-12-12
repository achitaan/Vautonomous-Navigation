#pragma once
#include <cstring>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace vd {
// Separate stream from stereo. Gazebo's key publisher and RViz goal listeners
// stay active when physics and sensor capture are paused.
class NativeControls {
    int fd = -1;
    std::string sending;

  public:
    explicit NativeControls(const std::string &path) {
        sockaddr_un addr{};
        if (path.size() >= sizeof(addr.sun_path))
            throw std::invalid_argument("control socket path too long");
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
        fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0 || connect(fd, (sockaddr *)&addr, sizeof(addr))) {
            if (fd >= 0)
                close(fd);
            throw std::runtime_error("Cannot connect to " + path + " (restart the Cedar container)");
        }
    }
    NativeControls(const NativeControls &) = delete;
    ~NativeControls() {
        if (fd >= 0)
            close(fd);
    }
    std::string commands() {
        std::string result;
        char buf[4096];
        while (result.size() < 65536) {
            auto n = recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
            if (n > 0) {
                result.append(buf, n);
                continue;
            }
            if (n < 0 && errno == EINTR)
                continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                break;
            throw std::runtime_error("Native control socket disconnected");
        }
        return result;
    }
    void publish(const std::string &state) {
        // Keep at most one pending snapshot under backpressure. Never block
        // the driving clock on a slow visualization subscriber.
        if (sending.empty())
            sending = state + "\n";
        while (!sending.empty()) {
            auto n = send(fd, sending.data(), sending.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
            if (n > 0) {
                sending.erase(0, n);
                continue;
            }
            if (n < 0 && errno == EINTR)
                continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                return;
            throw std::runtime_error("Cannot update native display");
        }
    }
};
} // namespace vd
