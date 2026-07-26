#pragma once

#include <prometheus/sim/types.hpp>

#include <array>
#include <vector>

namespace prometheus::sim {

struct SensorTruth {
    TimeNs time_ns{};
    Vector3 specific_force_b{Vector3::Zero()};
    Vector3 angular_rate_b{Vector3::Zero()};
    Vector3 position_n{Vector3::Zero()};
    Vector3 velocity_n{Vector3::Zero()};
    double altitude{};
    double height_above_ground{};
};

class SensorSuite {
public:
    explicit SensorSuite(const Scenario& scenario);
    void sample(const SensorTruth& truth);
    std::vector<protocol::SensorEnvelope> release(TimeNs time_ns);

private:
    struct Channel {
        protocol::SensorKind kind{};
        SensorModelConfig config;
        std::size_t dimension{};
        protocol::Sequence sequence{};
        std::array<double, 6> bias{};
        std::array<double, 6> previous{};
        bool has_previous{};
        std::uint64_t random_state{};
    };

    double normal(Channel& channel);
    void sample(Channel& channel, const std::array<double, 6>& truth, TimeNs time_ns);
    std::array<Channel, 4> channels_;
    std::vector<protocol::SensorEnvelope> pending_;
};

}
