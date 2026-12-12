#include "core/perception/vision.hpp"
#include "core/perception/model.hpp"

#include <algorithm>
#include <bit>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <spawn.h>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace vd {
namespace {
constexpr unsigned magic = 0x31534456;
static_assert(std::endian::native == std::endian::little && sizeof(unsigned) == 4 &&
              sizeof(float) == 4 && sizeof(double) == 8);

class Worker {
    int fd = -1;
    pid_t child = -1;
    unsigned index = 0;

    template <class T> void send(const T &source) {
        auto *p = reinterpret_cast<const char *>(source.data());
        size_t remaining = source.size() * sizeof(*source.data());
        while (remaining) {
            ssize_t n = ::send(fd, p, remaining, MSG_NOSIGNAL);
            if (n == -1 && errno == EINTR)
                continue;
            if (n <= 0)
                throw std::runtime_error("Visual-SLAM worker disconnected while sending");
            remaining -= n;
            p += n;
        }
    }

    template <class T> void receive(T &dest) {
        auto *p = reinterpret_cast<char *>(dest.data());
        size_t remaining = dest.size() * sizeof(*dest.data());
        while (remaining) {
            ssize_t n = ::recv(fd, p, remaining, 0);
            if (n == -1 && errno == EINTR)
                continue;
            if (n <= 0)
                throw std::runtime_error("Visual-SLAM worker disconnected or timed out");
            remaining -= n;
            p += n;
        }
    }

  public:
    Worker(const std::string &dir, const std::string &python, const std::string &root) {
        // The child inherits one end as stdin. No socket path, port or daemon.
        std::string script = "integrations/visual_slam/worker.py";
        if (const char *path = std::getenv("VD_SLAM_WORKER"))
            script = path;
        if (!std::filesystem::exists(script))
            throw std::runtime_error("Missing worker " + script + " (set VD_SLAM_WORKER)");
        std::vector<std::string> args{python, "-B", script, "--root", root};
        if (!dir.empty())
            args.insert(args.end(), {"--runtime", dir});
        std::vector<char *> argv;
        for (auto &arg : args)
            argv.push_back(arg.data());
        argv.push_back(nullptr);
        int endpoints[2];
        if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, endpoints))
            throw std::runtime_error("Unable to create worker socketpair");
        fd = endpoints[0];
        timeval timeout{20, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        posix_spawn_file_actions_t actions;
        int err = posix_spawn_file_actions_init(&actions);
        if (!err) {
            err = posix_spawn_file_actions_adddup2(&actions, endpoints[1], STDIN_FILENO);
            if (!err)
                err = posix_spawnp(&child, argv[0], &actions, nullptr, argv.data(), environ);
            posix_spawn_file_actions_destroy(&actions);
        }
        close(endpoints[1]);
        if (err) {
            close(fd);
            throw std::runtime_error("Cannot launch Visual-SLAM Python executable " + python);
        }
    }
    ~Worker() {
        close(fd);
        for (int i = 0; i < 100; ++i) {
            auto result = waitpid(child, nullptr, WNOHANG);
            if (result > 0 || (result < 0 && errno == ECHILD))
                return;
            usleep(10000);
        }
        kill(child, SIGKILL);
        while (waitpid(child, nullptr, 0) < 0 && errno == EINTR) {
        }
    }
    void reset() {
        send(std::array<unsigned, 5>{magic, 0, 0, 0, 0});
        index = 0;
    }
    perception::StereoFrame process(const Frame &f) {
        unsigned w = f.width, h = f.height;
        if (w < 256 || w > 4096 || h < 160 || h > 2160 || w % 2 || h % 2 || f.left.size() != w * h * 3 ||
            f.right.size() != w * h * 3)
            throw std::invalid_argument("Expected calibrated RGB8 stereo pair");
        unsigned flags = 0;
        std::array sides{&f.port, &f.starboard, &f.rear};
        for (unsigned i = 0; i < sides.size(); ++i) {
            if (sides[i]->empty())
                continue;
            if (sides[i]->size() != 320 * 180 * 3)
                throw std::invalid_argument("Side camera must be 320x180 RGB8");
            flags |= 1u << i;
        }
        send(std::array<unsigned, 5>{magic, index, w, h, flags});
        send(f.left);
        send(f.right);
        for (auto side : sides)
            send(*side);
        std::array<unsigned, 9> resp{};
        receive(resp);
        if (resp[0] != magic || resp[1] != index || resp[2] != w / 2 || resp[3] != h / 2 ||
            resp[8] > 700)
            throw std::runtime_error("Invalid stereo response");
        perception::StereoFrame result;
        result.w = w / 2;
        result.h = h / 2;
        result.valid = resp[4];
        result.inliers = resp[5];
        result.features = resp[6];
        result.supported = resp[7];
        result.disparity.resize(w * h / 4);
        result.landmarks.resize(3 * resp[8]);
        receive(result.pose);
        receive(result.disparity);
        receive(result.landmarks);
        ++index;
        return result;
    }
};
} // namespace

struct Vision::Impl {
    Worker worker;
    perception::World world;
    Pose origin{}, prev{};
    double prevTime = -1, lastFrameTime = -1;
    std::vector<Point> points;
    Impl(const std::string &runtime, const std::string &python, const std::string &root)
        : worker(runtime, python, root) {}
};

Vision::Vision(const std::string &runtime, const std::string &python, const std::string &root)
    : impl_(std::make_unique<Impl>(runtime, python, root)) {
}
Vision::~Vision() = default;
std::vector<Point> Vision::landmarks() const {
    return impl_->points;
}
void Vision::reset() {
    impl_->worker.reset();
    impl_->world = perception::World{};
    impl_->prevTime = impl_->lastFrameTime = -1;
    impl_->points.clear();
}

Observation Vision::process(const Frame &frame, const Pose &start) {
    auto &s = *impl_;
    if (!std::isfinite(frame.time) || frame.time < 0 || frame.time <= s.lastFrameTime)
        throw std::invalid_argument("Non-increasing stereo timestamp");
    auto raw = s.worker.process(frame);
    bool initial = s.prevTime < 0;
    if (s.lastFrameTime < 0)
        s.origin = s.prev = start;
    s.lastFrameTime = frame.time;
    Observation obs;
    obs.time = frame.time;
    obs.ego = s.prev;
    obs.valid = raw.valid;
    obs.inliers = raw.inliers;
    obs.features = raw.features;
    obs.supported = raw.supported;
    if (!obs.valid)
        return obs;
    auto pose = perception::localize(s.origin, raw.pose);
    if (!initial) {
        double dt = frame.time - s.prevTime;
        double dx = pose.x - s.prev.x, dy = pose.y - s.prev.y;
        if (std::hypot(dx, dy) > 22 * dt + 0.4 || !std::isfinite(pose.yaw)) {
            obs.valid = false;
            return obs;
        }
        double speed = (dx * std::cos(pose.yaw) + dy * std::sin(pose.yaw)) / dt;
        double alpha = dt / (dt + .09);
        pose.speed = (1 - alpha) * s.prev.speed + alpha * speed;
    }
    obs.ego = pose;
    obs.confidence = std::clamp((initial ? raw.supported : raw.inliers) / 95., .1, 1.);
    s.prevTime = frame.time;
    s.prev = pose;
    s.points.clear();
    for (size_t i = 0; i < raw.landmarks.size(); i += 3) {
        auto xyz = &raw.landmarks[i];
        s.points.push_back(perception::project(s.origin, 2.5 + xyz[2], .20 - xyz[0], 1.25 - xyz[1]));
    }
    auto detections = perception::detect(frame, raw, pose);
    obs.signs = detections.signs;
    s.world.update(obs, raw, detections);
    return obs;
}

} // namespace vd
