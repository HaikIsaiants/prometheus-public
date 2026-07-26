#include <prometheus/flight/control.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace prometheus::flight {
namespace {

double limited(double current, double target, double rate, double dt) {
    return std::clamp(target, current - rate * dt, current + rate * dt);
}

}

Quaternion thrust_attitude(const Vector3& desired_thrust_n) {
    if (!desired_thrust_n.array().isFinite().all()) {
        throw std::invalid_argument("invalid desired thrust");
    }
    if (desired_thrust_n.norm() == 0.0) {
        return Quaternion::Identity();
    }
    Quaternion result = Quaternion::FromTwoVectors(Vector3::UnitZ(), desired_thrust_n.normalized());
    result.normalize();
    return result;
}

Vector3 shortest_quaternion_error(const Quaternion& current, const Quaternion& target) {
    if (!current.coeffs().array().isFinite().all() || !target.coeffs().array().isFinite().all()
        || current.norm() == 0.0 || target.norm() == 0.0) {
        throw std::invalid_argument("invalid attitude");
    }
    Quaternion error = current.normalized().conjugate() * target.normalized();
    // Canonical sign selection yields the shortest rotation error.
    if (error.w() < 0.0) {
        error.coeffs() *= -1.0;
    }
    return 2.0 * error.vec();
}

Vector3 attitude_moment(const Quaternion& current, const Quaternion& target, const Vector3& angular_rate,
                        const Vector3& attitude_gain, const Vector3& rate_gain) {
    if (!angular_rate.array().isFinite().all() || !attitude_gain.array().isFinite().all()
        || !rate_gain.array().isFinite().all()) {
        throw std::invalid_argument("invalid attitude control input");
    }
    return attitude_gain.cwiseProduct(shortest_quaternion_error(current, target))
           - rate_gain.cwiseProduct(angular_rate);
}

Controller::Controller(ControlConfig config) : config_(std::move(config)) {
    const bool valid = config_.engine_count > 0 && std::isfinite(config_.engine_maximum_thrust_n)
                       && config_.engine_maximum_thrust_n > 0.0 && std::isfinite(config_.minimum_throttle)
                       && config_.minimum_throttle >= 0.0 && std::isfinite(config_.maximum_throttle)
                       && config_.maximum_throttle >= config_.minimum_throttle
                       && config_.maximum_throttle <= 1.0 && std::isfinite(config_.maximum_gimbal_rad)
                       && config_.maximum_gimbal_rad >= 0.0 && std::isfinite(config_.throttle_slew_per_s)
                       && config_.throttle_slew_per_s > 0.0 && std::isfinite(config_.gimbal_slew_radps)
                       && config_.gimbal_slew_radps > 0.0 && std::isfinite(config_.control_step_s)
                       && config_.control_step_s > 0.0 && std::isfinite(config_.thrust_lever_arm_m)
                       && config_.thrust_lever_arm_m > 0.0 && config_.attitude_gain.array().isFinite().all()
                       && config_.rate_gain.array().isFinite().all()
                       && (config_.attitude_gain.array() >= 0.0).all()
                       && (config_.rate_gain.array() >= 0.0).all();
    if (!valid) {
        throw std::invalid_argument("invalid control configuration");
    }
}

ControlOutput Controller::update(const ControlInput& input) {
    if (!input.desired_thrust_n.array().isFinite().all() || !input.attitude_nb.coeffs().array().isFinite().all()
        || input.attitude_nb.norm() == 0.0 || !input.angular_rate_b.array().isFinite().all()) {
        throw std::invalid_argument("invalid control input");
    }
    ControlOutput result;
    result.target_attitude_nb = thrust_attitude(input.desired_thrust_n);
    result.desired_moment_b = attitude_moment(input.attitude_nb, result.target_attitude_nb,
                                              input.angular_rate_b, config_.attitude_gain,
                                              config_.rate_gain);
    const double total_maximum = static_cast<double>(config_.engine_count) * config_.engine_maximum_thrust_n;
    double requested_throttle = input.ignite ? input.desired_thrust_n.norm() / total_maximum : 0.0;
    if (input.ignite && requested_throttle > 0.0 && requested_throttle < config_.minimum_throttle) {
        requested_throttle = config_.minimum_throttle;
        result.saturated = true;
    }
    const double bounded_throttle = std::clamp(requested_throttle, 0.0, config_.maximum_throttle);
    result.saturated = result.saturated || bounded_throttle != requested_throttle;

    double bounded_gimbal_x{};
    double bounded_gimbal_y{};
    if (input.ignite && bounded_throttle > 0.0) {
        const double engine_thrust = bounded_throttle * config_.engine_maximum_thrust_n;
        // Gimbal axes map pitch and roll moments through the thrust lever arm.
        // TODO: this still assumes identical engines and lever arms, split the allocation before asymmetric layouts
        double requested_gimbal_x = -result.desired_moment_b.y()
                                    / (config_.thrust_lever_arm_m * engine_thrust
                                       * static_cast<double>(config_.engine_count));
        double requested_gimbal_y = result.desired_moment_b.x()
                                    / (config_.thrust_lever_arm_m * engine_thrust
                                       * static_cast<double>(config_.engine_count));
        // requested_gimbal_x *= 0.5;
        // requested_gimbal_y *= 0.5;
        requested_gimbal_x = std::asin(std::clamp(requested_gimbal_x, -1.0, 1.0));
        requested_gimbal_y = std::asin(std::clamp(requested_gimbal_y, -1.0, 1.0));
        bounded_gimbal_x = std::clamp(requested_gimbal_x, -config_.maximum_gimbal_rad,
                                      config_.maximum_gimbal_rad);
        bounded_gimbal_y = std::clamp(requested_gimbal_y, -config_.maximum_gimbal_rad,
                                      config_.maximum_gimbal_rad);
        result.saturated = result.saturated || bounded_gimbal_x != requested_gimbal_x
                           || bounded_gimbal_y != requested_gimbal_y;
    }

    throttle_ = limited(throttle_, bounded_throttle, config_.throttle_slew_per_s, config_.control_step_s);
    gimbal_x_ = limited(gimbal_x_, bounded_gimbal_x, config_.gimbal_slew_radps, config_.control_step_s);
    gimbal_y_ = limited(gimbal_y_, bounded_gimbal_y, config_.gimbal_slew_radps, config_.control_step_s);

    result.command.sequence = input.sequence;
    result.command.command_time_ns = input.time_ns;
    result.command.valid_until_ns = input.time_ns
                                    + static_cast<protocol::TimeNs>(std::llround(config_.control_step_s * 1e9));
    result.command.engines.reserve(config_.engine_count);
    for (std::size_t engine = 0; engine < config_.engine_count; ++engine) {
        result.command.engines.push_back({static_cast<std::uint32_t>(engine), input.ignite, throttle_,
                                          gimbal_x_, gimbal_y_});
    }
    return result;
}

const ControlConfig& Controller::config() const {
    return config_;
}

}
