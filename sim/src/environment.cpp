#include <prometheus/sim/environment.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace prometheus::sim {
namespace {

std::uint64_t splitmix(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

double unit(std::uint64_t value) {
    return static_cast<double>(splitmix(value) >> 11U) * 0x1.0p-53;
}

}

Environment::Environment(const Scenario& scenario) : scenario_(scenario) {
    // Seeded phase offsets keep gusts repeatable across runs.
    for (Eigen::Index index = 0; index < 3; ++index) {
        gust_phase_[index] = 2.0 * std::numbers::pi * unit(scenario.seed + static_cast<std::uint64_t>(index));
    }
}

EnvironmentSample Environment::sample(TimeNs time_ns, double altitude) const {
    EnvironmentSample result;
    result.density = scenario_.air_density * std::exp(-std::max(0.0, altitude) / scenario_.scale_height);
    // TODO: use a layered atmosphere if scenarios start much above the current burn window
    // result.density = scenario_.air_density / std::pow(1.0 + altitude / scenario_.scale_height, 2.0);
    result.wind = scenario_.steady_wind;
    const double time = static_cast<double>(time_ns) * 1e-9;
    for (Eigen::Index index = 0; index < 3; ++index) {
        if (scenario_.gust_frequency[index] != 0.0) {
            const double angle = 2.0 * std::numbers::pi * scenario_.gust_frequency[index] * time + gust_phase_[index];
            result.wind[index] += scenario_.gust_amplitude[index] * std::sin(angle);
        }
    }
    // std::cerr << "rho=" << result.density << " wind=" << result.wind.transpose() << '\n';
    return result;
}

Wrench Environment::aerodynamics(const VehicleState& state, const MassProperties& mass,
                                 const EnvironmentSample& environment) const {
    Wrench result;
    const Vector3 relative_velocity = state.velocity - environment.wind;
    const double speed = relative_velocity.norm();
    if (speed == 0.0 || scenario_.reference_area == 0.0 || scenario_.drag_coefficient == 0.0) {
        return result;
    }
    const double dynamic_pressure = 0.5 * environment.density * speed * speed;
    const Vector3 force_navigation = -dynamic_pressure * scenario_.drag_coefficient * scenario_.reference_area
                                     * relative_velocity / speed;
    const Quaternion attitude = state.attitude.normalized();
    result.force = attitude.conjugate() * force_navigation;
    result.moment = (scenario_.center_of_pressure - mass.center_of_mass).cross(result.force)
                    - scenario_.aero_damping * environment.density * speed * state.angular_velocity;
    return result;
}

Vector3 Environment::gravity() const {
    return {0.0, 0.0, -scenario_.gravity};
}

}
