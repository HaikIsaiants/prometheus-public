#include <prometheus/navigation/filter.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace prometheus::navigation {
namespace {

constexpr std::array<protocol::SensorKind, 4> sensor_kinds{
    protocol::SensorKind::imu,
    protocol::SensorKind::gnss,
    protocol::SensorKind::barometer,
    protocol::SensorKind::radar_altimeter
};

bool finite(double value) {
    return std::isfinite(value);
}

template <typename Derived>
bool finite(const Eigen::MatrixBase<Derived>& value) {
    return value.array().isFinite().all();
}

void normalize(Quaternion& attitude) {
    attitude.normalize();
    // A positive scalar part selects one canonical quaternion sign.
    if (attitude.w() < 0.0) {
        attitude.coeffs() *= -1.0;
    }
}

}

Matrix3 skew(const Vector3& value) {
    Matrix3 result;
    result << 0.0, -value.z(), value.y(),
              value.z(), 0.0, -value.x(),
              -value.y(), value.x(), 0.0;
    return result;
}

Quaternion quaternion_exp(const Vector3& rotation) {
    const double angle = rotation.norm();
    if (angle < 1e-12) {
        Quaternion result(1.0, 0.5 * rotation.x(), 0.5 * rotation.y(), 0.5 * rotation.z());
        result.normalize();
        return result;
    }
    const double scale = std::sin(0.5 * angle) / angle;
    return {std::cos(0.5 * angle), scale * rotation.x(), scale * rotation.y(), scale * rotation.z()};
}

Matrix15 continuous_dynamics_jacobian(const NominalState& state, const Vector3& specific_force,
                                      const Vector3& angular_rate) {
    Matrix15 result = Matrix15::Zero();
    const Matrix3 rotation = state.attitude.normalized().toRotationMatrix();
    result.block<3, 3>(0, 3).setIdentity();
    result.block<3, 3>(3, 6) = -rotation * skew(specific_force);
    result.block<3, 3>(3, 9) = -rotation;
    result.block<3, 3>(6, 6) = -skew(angular_rate);
    result.block<3, 3>(6, 12) = -Matrix3::Identity();
    return result;
}

Eigen::Matrix<double, 6, 15> gnss_measurement_jacobian() {
    Eigen::Matrix<double, 6, 15> result = Eigen::Matrix<double, 6, 15>::Zero();
    result.block<3, 3>(0, 0).setIdentity();
    result.block<3, 3>(3, 3).setIdentity();
    return result;
}

Eigen::Matrix<double, 1, 15> altitude_measurement_jacobian() {
    Eigen::Matrix<double, 1, 15> result = Eigen::Matrix<double, 1, 15>::Zero();
    result(0, 2) = 1.0;
    return result;
}

NavigationFilter::NavigationFilter(NavigationConfig config) : config_(std::move(config)) {
    const bool valid_process_noise = finite(config_.accelerometer_noise_density)
                                     && finite(config_.gyroscope_noise_density)
                                     && finite(config_.accelerometer_bias_walk)
                                     && finite(config_.gyroscope_bias_walk)
                                     && (config_.accelerometer_noise_density.array() >= 0.0).all()
                                     && (config_.gyroscope_noise_density.array() >= 0.0).all()
                                     && (config_.accelerometer_bias_walk.array() >= 0.0).all()
                                     && (config_.gyroscope_bias_walk.array() >= 0.0).all();
    const bool valid_measurement_noise = finite(config_.gnss_standard_deviation)
                                         && (config_.gnss_standard_deviation.array() > 0.0).all()
                                         && finite(config_.barometer_standard_deviation)
                                         && config_.barometer_standard_deviation > 0.0
                                         && finite(config_.radar_altimeter_standard_deviation)
                                         && config_.radar_altimeter_standard_deviation > 0.0;
    const bool valid_initial_state = finite(config_.initial_position) && finite(config_.initial_velocity)
                                     && finite(config_.initial_accelerometer_bias)
                                     && finite(config_.initial_gyroscope_bias)
                                     && finite(config_.initial_standard_deviation)
                                     && (config_.initial_standard_deviation.array() >= 0.0).all()
                                     && finite(config_.initial_attitude.norm())
                                     && config_.initial_attitude.norm() > 0.0;
    if (!finite(config_.gravity) || config_.gravity < 0.0 || !valid_process_noise || !valid_measurement_noise
        || !valid_initial_state || !finite(config_.gnss_nis_gate) || config_.gnss_nis_gate <= 0.0
        || !finite(config_.barometer_nis_gate) || config_.barometer_nis_gate <= 0.0
        || !finite(config_.radar_altimeter_nis_gate) || config_.radar_altimeter_nis_gate <= 0.0
        || config_.imu_timeout_ns <= 0 || config_.gnss_timeout_ns <= 0 || config_.barometer_timeout_ns <= 0
        || config_.radar_altimeter_timeout_ns <= 0) {
        throw std::invalid_argument("invalid navigation configuration");
    }

    state_.position = config_.initial_position;
    state_.velocity = config_.initial_velocity;
    state_.attitude = config_.initial_attitude;
    normalize(state_.attitude);
    state_.accelerometer_bias = config_.initial_accelerometer_bias;
    state_.gyroscope_bias = config_.initial_gyroscope_bias;
    covariance_ = config_.initial_standard_deviation.array().square().matrix().asDiagonal();
    for (std::size_t index = 0; index < sensor_kinds.size(); ++index) {
        trackers_[index].kind = sensor_kinds[index];
        innovations_[index].kind = sensor_kinds[index];
    }
}

std::size_t NavigationFilter::sensor_index(protocol::SensorKind kind) const {
    switch (kind) {
        case protocol::SensorKind::imu:
            return 0;
        case protocol::SensorKind::gnss:
            return 1;
        case protocol::SensorKind::barometer:
            return 2;
        case protocol::SensorKind::radar_altimeter:
            return 3;
        case protocol::SensorKind::clock:
            break;
    }
    throw std::invalid_argument("clock is not a navigation measurement");
}

TimeNs NavigationFilter::timeout(protocol::SensorKind kind) const {
    switch (kind) {
        case protocol::SensorKind::imu:
            return config_.imu_timeout_ns;
        case protocol::SensorKind::gnss:
            return config_.gnss_timeout_ns;
        case protocol::SensorKind::barometer:
            return config_.barometer_timeout_ns;
        case protocol::SensorKind::radar_altimeter:
            return config_.radar_altimeter_timeout_ns;
        case protocol::SensorKind::clock:
            break;
    }
    throw std::invalid_argument("clock has no navigation timeout");
}

bool NavigationFilter::validate_message(const protocol::SensorEnvelope& message, SensorTracker& tracker) {
    const auto dimension = protocol::sensor_dimension(message.kind);
    bool values_finite = true;
    for (std::size_t index = 0; index < dimension; ++index) {
        values_finite = values_finite && finite(message.values[index]);
    }
    const bool timestamp_valid = message.sample_time_ns >= 0 && message.publish_time_ns >= message.sample_time_ns
                                 && (tracker.last_sample_time_ns < 0
                                     || message.sample_time_ns > tracker.last_sample_time_ns)
                                 && (tracker.last_publish_time_ns < 0
                                     || message.publish_time_ns >= tracker.last_publish_time_ns)
                                 && message.publish_time_ns - message.sample_time_ns <= timeout(message.kind);
    if (!values_finite || !timestamp_valid) {
        tracker.health = protocol::SensorHealth::failed;
        ++tracker.rejected_count;
        auto& innovation = innovations_[sensor_index(message.kind)];
        innovation.time_ns = message.publish_time_ns;
        innovation.size = 0;
        innovation.residual.setZero();
        innovation.nis = 0.0;
        innovation.accepted = false;
        return false;
    }
    tracker.last_sample_time_ns = message.sample_time_ns;
    tracker.last_publish_time_ns = message.publish_time_ns;
    return true;
}

bool NavigationFilter::frozen(const protocol::SensorEnvelope& message, SensorTracker& tracker) {
    const auto dimension = protocol::sensor_dimension(message.kind);
    if (!tracker.has_values) {
        tracker.last_values = message.values;
        tracker.has_values = true;
        return false;
    }
    bool equal = true;
    for (std::size_t index = 0; index < dimension; ++index) {
        equal = equal && message.values[index] == tracker.last_values[index];
    }
    if (!equal) {
        tracker.last_values = message.values;
        tracker.repeated_samples = 0;
        return false;
    }
    ++tracker.repeated_samples;
    if (config_.freeze_sample_limit == 0 || tracker.repeated_samples < config_.freeze_sample_limit) {
        return false;
    }
    tracker.health = protocol::SensorHealth::failed;
    ++tracker.rejected_count;
    auto& innovation = innovations_[sensor_index(message.kind)];
    innovation.time_ns = message.publish_time_ns;
    innovation.size = 0;
    innovation.residual.setZero();
    innovation.nis = 0.0;
    innovation.accepted = false;
    return true;
}

bool NavigationFilter::process(const protocol::SensorEnvelope& message) {
    if (message.kind == protocol::SensorKind::clock) {
        tick(message.publish_time_ns);
        return false;
    }
    auto& tracker = trackers_[sensor_index(message.kind)];
    if (!validate_message(message, tracker) || frozen(message, tracker)) {
        update_mode();
        return false;
    }

    bool accepted{};
    switch (message.kind) {
        case protocol::SensorKind::imu:
            accepted = process_imu(message, tracker);
            break;
        case protocol::SensorKind::gnss:
            accepted = process_gnss(message, tracker);
            break;
        case protocol::SensorKind::barometer:
            accepted = process_altitude(message, tracker, config_.barometer_standard_deviation,
                                        config_.barometer_nis_gate);
            break;
        case protocol::SensorKind::radar_altimeter:
            accepted = process_altitude(message, tracker, config_.radar_altimeter_standard_deviation,
                                        config_.radar_altimeter_nis_gate);
            break;
        case protocol::SensorKind::clock:
            break;
    }

    if (accepted) {
        tracker.last_accepted_time_ns = message.sample_time_ns;
        tracker.health = protocol::SensorHealth::healthy;
        ++tracker.accepted_count;
    } else {
        if (tracker.health != protocol::SensorHealth::failed) {
            tracker.health = protocol::SensorHealth::degraded;
        }
        ++tracker.rejected_count;
    }
    update_mode();
    return accepted;
}

bool NavigationFilter::process_imu(const protocol::SensorEnvelope& message, SensorTracker& tracker) {
    auto& innovation = innovations_[sensor_index(message.kind)];
    innovation.time_ns = message.sample_time_ns;
    innovation.size = 0;
    innovation.residual.setZero();
    innovation.nis = 0.0;
    innovation.accepted = false;

    if (!initialized_) {
        state_.time_ns = message.sample_time_ns;
        initialized_ = true;
        innovation.accepted = true;
        return true;
    }
    const TimeNs elapsed_ns = message.sample_time_ns - state_.time_ns;
    if (elapsed_ns <= 0 || elapsed_ns > config_.imu_timeout_ns) {
        state_.time_ns = message.sample_time_ns;
        tracker.health = protocol::SensorHealth::failed;
        return false;
    }
    const Vector3 measured_acceleration{message.values[0], message.values[1], message.values[2]};
    const Vector3 measured_angular_rate{message.values[3], message.values[4], message.values[5]};
    propagate(measured_acceleration, measured_angular_rate, static_cast<double>(elapsed_ns) * 1e-9);
    state_.time_ns = message.sample_time_ns;
    innovation.accepted = true;
    return true;
}

bool NavigationFilter::process_gnss(const protocol::SensorEnvelope& message, SensorTracker&) {
    auto& innovation = innovations_[sensor_index(message.kind)];
    innovation.kind = message.kind;
    innovation.time_ns = message.sample_time_ns;
    innovation.size = 6;
    // Extrapolate delayed GNSS position to the current filter epoch.
    const double age = static_cast<double>(std::max<TimeNs>(0, state_.time_ns - message.sample_time_ns)) * 1e-9;
    const Vector3 measured_velocity{message.values[3], message.values[4], message.values[5]};
    // const Vector3 measured_position{message.values[0], message.values[1], message.values[2]};
    const Vector3 measured_position = Vector3{message.values[0], message.values[1], message.values[2]}
                                      + age * measured_velocity;
    Vector6 residual;
    residual.head<3>() = measured_position - state_.position;
    residual.tail<3>() = measured_velocity - state_.velocity;
    Eigen::Matrix<double, 6, 6> noise = Eigen::Matrix<double, 6, 6>::Zero();
    const Matrix3 position_variance = config_.gnss_standard_deviation.head<3>().array().square().matrix().asDiagonal();
    const Matrix3 velocity_variance = config_.gnss_standard_deviation.tail<3>().array().square().matrix().asDiagonal();
    noise.block<3, 3>(0, 0) = position_variance + age * age * velocity_variance;
    noise.block<3, 3>(0, 3) = age * velocity_variance;
    noise.block<3, 3>(3, 0) = age * velocity_variance;
    noise.block<3, 3>(3, 3) = velocity_variance;
    if (!gnss_initialized_) {
        state_.position = measured_position;
        state_.velocity = measured_velocity;
        covariance_.block<6, 15>(0, 0).setZero();
        covariance_.block<15, 6>(0, 0).setZero();
        covariance_.block<6, 6>(0, 0) = noise;
        innovation.residual = residual;
        innovation.nis = 0.0;
        innovation.accepted = true;
        gnss_initialized_ = true;
        return true;
    }
    return update(residual, gnss_measurement_jacobian(), noise, config_.gnss_nis_gate, innovation);
}

bool NavigationFilter::process_altitude(const protocol::SensorEnvelope& message, SensorTracker&,
                                        double standard_deviation, double gate) {
    // TODO: baro and radar should stop sharing this path once radar becomes terrain-relative
    auto& innovation = innovations_[sensor_index(message.kind)];
    innovation.kind = message.kind;
    innovation.time_ns = message.sample_time_ns;
    innovation.size = 1;
    const double age = static_cast<double>(std::max<TimeNs>(0, state_.time_ns - message.sample_time_ns)) * 1e-9;
    return update(message.values[0] + state_.velocity.z() * age - state_.position.z(), altitude_measurement_jacobian(),
                  standard_deviation * standard_deviation, gate, innovation);
}

void NavigationFilter::propagate(const Vector3& measured_acceleration, const Vector3& measured_angular_rate,
                                 double dt) {
    const Vector3 specific_force = measured_acceleration - state_.accelerometer_bias;
    const Vector3 angular_rate = measured_angular_rate - state_.gyroscope_bias;
    const Quaternion midpoint = state_.attitude * quaternion_exp(0.5 * angular_rate * dt);
    const Vector3 acceleration = midpoint * specific_force + Vector3{0.0, 0.0, -config_.gravity};
    state_.position += state_.velocity * dt + 0.5 * acceleration * dt * dt;
    state_.velocity += acceleration * dt;

    const Matrix15 dynamics = continuous_dynamics_jacobian(state_, specific_force, angular_rate);
    const Matrix15 transition = Matrix15::Identity() + dynamics * dt;
    Matrix15 process_noise = Matrix15::Zero();
    const Matrix3 rotation = state_.attitude.toRotationMatrix();
    process_noise.block<3, 3>(3, 3) = rotation
                                          * config_.accelerometer_noise_density.array().square().matrix().asDiagonal()
                                          * rotation.transpose();
    process_noise.block<3, 3>(6, 6) = config_.gyroscope_noise_density.array().square().matrix().asDiagonal();
    process_noise.block<3, 3>(9, 9) = config_.accelerometer_bias_walk.array().square().matrix().asDiagonal();
    process_noise.block<3, 3>(12, 12) = config_.gyroscope_bias_walk.array().square().matrix().asDiagonal();
    covariance_ = transition * covariance_ * transition.transpose() + process_noise * dt;
    state_.attitude *= quaternion_exp(angular_rate * dt);
    normalize(state_.attitude);
    symmetrize_covariance();
}

bool NavigationFilter::update(const Vector6& residual, const Eigen::Matrix<double, 6, 15>& measurement,
                              const Eigen::Matrix<double, 6, 6>& noise, double gate, Innovation& innovation) {
    const Eigen::Matrix<double, 6, 6> residual_covariance = measurement * covariance_ * measurement.transpose()
                                                                    + noise;
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> decomposition(residual_covariance);
    if (decomposition.info() != Eigen::Success || (decomposition.vectorD().array() <= 0.0).any()) {
        innovation.residual = residual;
        innovation.nis = std::numeric_limits<double>::max();
        innovation.accepted = false;
        return false;
    }
    const Vector6 solved = decomposition.solve(residual);
    innovation.residual = residual;
    innovation.nis = residual.dot(solved);
    innovation.accepted = finite(innovation.nis) && innovation.nis <= gate;
    if (!innovation.accepted) {
        return false;
    }
    const Eigen::Matrix<double, 15, 6> gain = decomposition.solve(measurement * covariance_).transpose();
    const Vector15 correction = gain * residual;
    const Matrix15 identity = Matrix15::Identity();
    const Matrix15 residual_transition = identity - gain * measurement;
    covariance_ = residual_transition * covariance_ * residual_transition.transpose() + gain * noise * gain.transpose();
    inject(correction);
    return true;
}

bool NavigationFilter::update(double residual, const Eigen::Matrix<double, 1, 15>& measurement, double variance,
                              double gate, Innovation& innovation) {
    const double residual_variance = (measurement * covariance_ * measurement.transpose())(0, 0) + variance;
    innovation.residual.setZero();
    innovation.residual[0] = residual;
    if (!finite(residual_variance) || residual_variance <= 0.0) {
        innovation.nis = std::numeric_limits<double>::max();
        innovation.accepted = false;
        return false;
    }
    innovation.nis = residual * residual / residual_variance;
    innovation.accepted = finite(innovation.nis) && innovation.nis <= gate;
    if (!innovation.accepted) {
        return false;
    }
    const Eigen::Matrix<double, 15, 1> gain = covariance_ * measurement.transpose() / residual_variance;
    const Vector15 correction = gain * residual;
    const Matrix15 identity = Matrix15::Identity();
    const Matrix15 residual_transition = identity - gain * measurement;
    covariance_ = residual_transition * covariance_ * residual_transition.transpose()
                  + gain * variance * gain.transpose();
    inject(correction);
    return true;
}

void NavigationFilter::inject(const Vector15& correction) {
    state_.position += correction.segment<3>(0);
    state_.velocity += correction.segment<3>(3);
    // The attitude correction is right-multiplied into the nominal state.
    state_.attitude *= quaternion_exp(correction.segment<3>(6));
    normalize(state_.attitude);
    state_.accelerometer_bias += correction.segment<3>(9);
    state_.gyroscope_bias += correction.segment<3>(12);
    Matrix15 reset = Matrix15::Identity();
    reset.block<3, 3>(6, 6) -= 0.5 * skew(correction.segment<3>(6));
    covariance_ = reset * covariance_ * reset.transpose();
    symmetrize_covariance();
}

void NavigationFilter::symmetrize_covariance() {
    covariance_ = 0.5 * (covariance_ + covariance_.transpose());
}

void NavigationFilter::tick(TimeNs time_ns) {
    if (time_ns < 0) {
        throw std::invalid_argument("invalid navigation time");
    }
    for (auto& tracker : trackers_) {
        if (tracker.last_accepted_time_ns < 0) {
            continue;
        }
        if (time_ns < tracker.last_accepted_time_ns
            || time_ns - tracker.last_accepted_time_ns > timeout(tracker.kind)) {
            tracker.health = protocol::SensorHealth::failed;
        }
    }
    update_mode();
}

void NavigationFilter::update_mode() {
    if (!initialized_ || !gnss_initialized_) {
        mode_ = protocol::NavigationMode::initializing;
        return;
    }
    if (trackers_[0].health != protocol::SensorHealth::healthy) {
        mode_ = protocol::NavigationMode::invalid;
        return;
    }
    if (trackers_[1].health == protocol::SensorHealth::healthy) {
        mode_ = protocol::NavigationMode::nominal;
        return;
    }
    if (trackers_[2].health == protocol::SensorHealth::healthy
        || trackers_[3].health == protocol::SensorHealth::healthy) {
        mode_ = protocol::NavigationMode::altitude_aided;
        return;
    }
    mode_ = protocol::NavigationMode::inertial_only;
}

protocol::NavigationTelemetry NavigationFilter::telemetry(Sequence sequence, TimeNs time_ns) const {
    protocol::NavigationTelemetry result;
    result.sequence = sequence;
    result.time_ns = time_ns;
    result.valid = valid();
    result.mode = mode_;
    for (std::size_t index = 0; index < 3; ++index) {
        result.position[index] = state_.position[static_cast<Eigen::Index>(index)];
        result.velocity[index] = state_.velocity[static_cast<Eigen::Index>(index)];
        result.accel_bias[index] = state_.accelerometer_bias[static_cast<Eigen::Index>(index)];
        result.gyro_bias[index] = state_.gyroscope_bias[static_cast<Eigen::Index>(index)];
    }
    result.attitude_nb = {state_.attitude.w(), state_.attitude.x(), state_.attitude.y(), state_.attitude.z()};
    for (Eigen::Index row = 0; row < 15; ++row) {
        for (Eigen::Index column = 0; column < 15; ++column) {
            result.covariance[static_cast<std::size_t>(row * 15 + column)] = covariance_(row, column);
        }
    }
    for (std::size_t index = 0; index < trackers_.size(); ++index) {
        const auto& tracker = trackers_[index];
        const auto& innovation = innovations_[index];
        auto& diagnostic = result.diagnostics[index];
        diagnostic.kind = tracker.kind;
        diagnostic.health = tracker.health;
        diagnostic.data_age_ns = tracker.last_accepted_time_ns < 0
                                     ? -1
                                     : std::max<TimeNs>(0, time_ns - tracker.last_accepted_time_ns);
        diagnostic.nis = innovation.nis;
        diagnostic.innovation_size = innovation.size;
        for (std::size_t value = 0; value < diagnostic.innovation.size(); ++value) {
            diagnostic.innovation[value] = innovation.residual[static_cast<Eigen::Index>(value)];
        }
        diagnostic.accepted_count = tracker.accepted_count;
        diagnostic.rejected_count = tracker.rejected_count;
    }
    return result;
}

const NominalState& NavigationFilter::state() const {
    return state_;
}

const Matrix15& NavigationFilter::covariance() const {
    return covariance_;
}

const std::array<Innovation, 4>& NavigationFilter::innovations() const {
    return innovations_;
}

protocol::NavigationMode NavigationFilter::mode() const {
    return mode_;
}

bool NavigationFilter::valid() const {
    return initialized_ && gnss_initialized_ && mode_ != protocol::NavigationMode::initializing
           && mode_ != protocol::NavigationMode::invalid;
}

}
