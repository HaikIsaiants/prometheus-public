#pragma once

#include <prometheus/protocol.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>

namespace prometheus::navigation {

using TimeNs = protocol::TimeNs;
using Sequence = protocol::Sequence;
using Vector3 = Eigen::Vector3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Vector15 = Eigen::Matrix<double, 15, 1>;
using Matrix3 = Eigen::Matrix3d;
using Matrix15 = Eigen::Matrix<double, 15, 15>;
using Quaternion = Eigen::Quaterniond;

struct NominalState {
    TimeNs time_ns{};
    Vector3 position{Vector3::Zero()};
    Vector3 velocity{Vector3::Zero()};
    Quaternion attitude{Quaternion::Identity()};
    Vector3 accelerometer_bias{Vector3::Zero()};
    Vector3 gyroscope_bias{Vector3::Zero()};
};

struct Innovation {
    protocol::SensorKind kind{protocol::SensorKind::imu};
    TimeNs time_ns{};
    std::uint8_t size{};
    Vector6 residual{Vector6::Zero()};
    double nis{};
    bool accepted{};
};

struct NavigationConfig {
    double gravity{9.80665};
    Vector3 accelerometer_noise_density{Vector3::Constant(0.02)};
    Vector3 gyroscope_noise_density{Vector3::Constant(0.0005)};
    Vector3 accelerometer_bias_walk{Vector3::Constant(0.0002)};
    Vector3 gyroscope_bias_walk{Vector3::Constant(0.00001)};
    Vector6 gnss_standard_deviation{(Vector6() << 0.4, 0.4, 0.6, 0.08, 0.08, 0.12).finished()};
    double barometer_standard_deviation{0.4};
    double radar_altimeter_standard_deviation{0.08};
    double gnss_nis_gate{16.8119};
    double barometer_nis_gate{6.6349};
    double radar_altimeter_nis_gate{6.6349};
    TimeNs imu_timeout_ns{50'000'000};
    TimeNs gnss_timeout_ns{2'000'000'000};
    TimeNs barometer_timeout_ns{500'000'000};
    TimeNs radar_altimeter_timeout_ns{250'000'000};
    std::size_t freeze_sample_limit{5};
    Vector3 initial_position{Vector3::Zero()};
    Vector3 initial_velocity{Vector3::Zero()};
    Quaternion initial_attitude{Quaternion::Identity()};
    Vector3 initial_accelerometer_bias{Vector3::Zero()};
    Vector3 initial_gyroscope_bias{Vector3::Zero()};
    Vector15 initial_standard_deviation{Vector15::Ones()};
};

Matrix3 skew(const Vector3& value);
Quaternion quaternion_exp(const Vector3& rotation);
Matrix15 continuous_dynamics_jacobian(const NominalState& state, const Vector3& specific_force,
                                      const Vector3& angular_rate);
Eigen::Matrix<double, 6, 15> gnss_measurement_jacobian();
Eigen::Matrix<double, 1, 15> altitude_measurement_jacobian();

class NavigationFilter {
public:
    explicit NavigationFilter(NavigationConfig config = {});
    bool process(const protocol::SensorEnvelope& message);
    void tick(TimeNs time_ns);
    protocol::NavigationTelemetry telemetry(Sequence sequence, TimeNs time_ns) const;
    const NominalState& state() const;
    const Matrix15& covariance() const;
    const std::array<Innovation, 4>& innovations() const;
    protocol::NavigationMode mode() const;
    bool valid() const;

private:
    struct SensorTracker {
        protocol::SensorKind kind{protocol::SensorKind::imu};
        protocol::SensorHealth health{protocol::SensorHealth::uninitialized};
        TimeNs last_sample_time_ns{-1};
        TimeNs last_publish_time_ns{-1};
        TimeNs last_accepted_time_ns{-1};
        std::array<double, 6> last_values{};
        bool has_values{};
        std::size_t repeated_samples{};
        Sequence accepted_count{};
        Sequence rejected_count{};
    };

    std::size_t sensor_index(protocol::SensorKind kind) const;
    TimeNs timeout(protocol::SensorKind kind) const;
    bool validate_message(const protocol::SensorEnvelope& message, SensorTracker& tracker);
    bool frozen(const protocol::SensorEnvelope& message, SensorTracker& tracker);
    bool process_imu(const protocol::SensorEnvelope& message, SensorTracker& tracker);
    bool process_gnss(const protocol::SensorEnvelope& message, SensorTracker& tracker);
    bool process_altitude(const protocol::SensorEnvelope& message, SensorTracker& tracker, double standard_deviation,
                          double gate);
    bool update(const Vector6& residual, const Eigen::Matrix<double, 6, 15>& measurement,
                const Eigen::Matrix<double, 6, 6>& noise, double gate, Innovation& innovation);
    bool update(double residual, const Eigen::Matrix<double, 1, 15>& measurement, double variance, double gate,
                Innovation& innovation);
    void propagate(const Vector3& measured_acceleration, const Vector3& measured_angular_rate, double dt);
    void inject(const Vector15& correction);
    void symmetrize_covariance();
    void update_mode();

    NavigationConfig config_;
    NominalState state_;
    Matrix15 covariance_{Matrix15::Identity()};
    std::array<SensorTracker, 4> trackers_{};
    std::array<Innovation, 4> innovations_{};
    protocol::NavigationMode mode_{protocol::NavigationMode::initializing};
    bool initialized_{};
    bool gnss_initialized_{};
};

}
