#pragma once

#include <algorithm>
#include <cmath>

namespace vd {
// Fortress 6.18 AckermannSteering::UpdateVelocity slews both Twist axes
// independently, then drives each steering joint at (target - position) rad/s.
// Predict those actuators using just the last commands and simulator timestep.
// These are model parameters, not localization or simulator pose feedback.
class FortressRack {
    static constexpr double wheelbase = 2.4, halfTrack = .78, limit = .52;
    static constexpr double tick = .002;
    static constexpr int steps = 50;
    double velocity = 0, angular = 0, left = 0, right = 0;

    static double slew(double value, double target, double dt) {
        return std::clamp(target, value - 6 * dt, value + 2.5 * dt);
    }

  public:
    double estimate() const { return .5 * (left + right); }

    // Convert a requested virtual bicycle angle to the steering field of
    // the existing ROS bridge, which converts it to yaw rate using speed.
    double command(double speed, double requested) {
        speed = std::clamp(speed, -3., 10.);
        const double next = slew(velocity, speed, steps * tick);
        const double mid = .5 * (velocity + next);
        // A bounded lead term shortens the effective servo lag from ~1 s
        // to ~0.2 s. vehicle.py converts the bicycle limit to the plugin's
        // sine-based radius convention, including the independent rate ramps.
        const double lead = std::clamp(estimate() + 4.5 * (requested - estimate()), -limit, limit);
        const double angle = std::abs(speed) > .001 && mid * speed > 0
                                 ? std::clamp(std::atan(mid * std::tan(lead) / speed), -limit, limit)
                                 : 0.;
        const double yawRate = speed * std::tan(angle) / wheelbase;
        for (int i = 0; i < steps; ++i) {
            velocity = slew(velocity, speed, tick);
            angular = slew(angular, yawRate, tick);
            const double maximum = std::tan(limit) / wheelbase;
            double curvature = 0;
            if (std::abs(angular) >= .001)
                curvature = std::abs(velocity) < 1e-9
                                ? std::copysign(maximum, angular)
                                : std::clamp(angular / velocity, -maximum, maximum);
            left += tick * (std::atan(wheelbase * curvature / (1 - halfTrack * curvature)) - left);
            right += tick * (std::atan(wheelbase * curvature / (1 + halfTrack * curvature)) - right);
        }
        return angle;
    }
};
} // namespace vd
