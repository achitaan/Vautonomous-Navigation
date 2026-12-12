#pragma once
#include "core/types.hpp"
#include "fortress_rack.hpp"
#include <cerrno>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace vd {
class Gazebo {
    FortressRack rack;
    int fd = -1;
    long long epoch = 0;
    void transfer(char *p, size_t n, bool send) {
        while (n) {
            ssize_t k = send ? ::send(fd, p, n, MSG_NOSIGNAL) : ::recv(fd, p, n, 0);
            if (k < 0 && errno == EINTR)
                continue;
            if (k <= 0)
                throw std::runtime_error("Gazebo socket stalled or closed");
            p += k;
            n -= k;
        }
    }

  public:
    explicit Gazebo(const std::string &path) {
        sockaddr_un addr{};
        if (path.size() >= sizeof(addr.sun_path))
            throw std::invalid_argument("socket path too long");
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
        fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0 || connect(fd, (sockaddr *)&addr, sizeof(addr))) {
            if (fd >= 0)
                close(fd);
            throw std::runtime_error("Cannot connect to " + path);
        }
        timeval timeout{45, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    }
    ~Gazebo() {
        if (fd >= 0)
            close(fd);
    }
    long long timestamp() const { return epoch; }
    double steeringEstimate() const { return rack.estimate(); }
    Frame next(const Action &a, const std::string &state, Pose &truth, bool reset) {
        if (reset)
            rack = {};
        const double bridgeAngle = rack.command(a.speed, a.steer);
        std::ostringstream out;
        out << "{\"speed\":" << a.speed << ",\"steering\":" << bridgeAngle
            << ",\"reset\":" << (reset ? "true" : "false") << ",\"state\":" << state << "}\n";
        auto data = out.str();
        transfer(data.data(), data.size(), true);
        std::string line;
        for (char c; line.size() < 512;) {
            transfer(&c, 1, false);
            if (c == '\n')
                break;
            line += c;
        }
        std::istringstream in(line);
        Frame f;
        std::string tag;
        long long ns;
        if (!(in >> tag >> ns >> f.width >> f.height >> truth.x >> truth.y >> truth.yaw >>
              truth.speed) ||
            tag != "FRAME" || f.width != 960 || f.height != 540)
            throw std::runtime_error("Gazebo protocol: " + line);
        if (reset)
            epoch = ns;
        f.time = (ns - epoch) * 1e-9;
        for (auto img : {&f.left, &f.right}) {
            img->resize(f.width * f.height * 3);
            transfer(reinterpret_cast<char *>(img->data()), img->size(), false);
        }
        return f;
    }
};
} // namespace vd
