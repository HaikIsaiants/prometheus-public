#include <prometheus/sim/sensors.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace prometheus::sim {
namespace {

bool active(TimeNs time_ns, TimeNs start_ns, TimeNs end_ns) {
    return start_ns >= 0 && time_ns >= start_ns && time_ns < end_ns;
}

std::uint64_t splitmix(std::uint64_t& state) {
    state += 0x9e3779b97f4a7c15ULL;
    auto value = state;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

std::array<double, 6> values(const SensorTruth& truth, protocol::SensorKind kind) {
    std::array<double, 6> result{};
    if (kind == protocol::SensorKind::imu) {
        for (std::size_t index = 0; index < 3; ++index) {
            result[index] = truth.specific_force_b[static_cast<Eigen::Index>(index)];
            result[index + 3] = truth.angular_rate_b[static_cast<Eigen::Index>(index)];
        }
    } else if (kind == protocol::SensorKind::gnss) {
        for (std::size_t index = 0; index < 3; ++index) {
            result[index] = truth.position_n[static_cast<Eigen::Index>(index)];
            result[index + 3] = truth.velocity_n[static_cast<Eigen::Index>(index)];
        }
    } else if (kind == protocol::SensorKind::barometer) {
        result[0] = truth.altitude;
    } else {
        result[0] = truth.height_above_ground;
    }
    return result;
}

}

SensorSuite::SensorSuite(const Scenario& scenario) {
    channels_ = {{{protocol::SensorKind::imu, scenario.imu, 6, 0, {}, {}, false,
                   scenario.seed ^ 0x243f6a8885a308d3ULL},
                  {protocol::SensorKind::gnss, scenario.gnss, 6, 0, {}, {}, false,
                   scenario.seed ^ 0x13198a2e03707344ULL},
                  {protocol::SensorKind::barometer, scenario.barometer, 1, 0, {}, {}, false,
                   scenario.seed ^ 0xa4093822299f31d0ULL},
                  {protocol::SensorKind::radar_altimeter, scenario.radar_altimeter, 1, 0, {}, {}, false,
                   scenario.seed ^ 0x082efa98ec4e6c89ULL}}};
    for (auto& channel : channels_) {
        channel.bias = channel.config.bias;
    }
}

double SensorSuite::normal(Channel& channel) {
    const double scale = 1.0 / 9007199254740992.0;
    const double first = (static_cast<double>(splitmix(channel.random_state) >> 11U) + 0.5) * scale;
    const double second = (static_cast<double>(splitmix(channel.random_state) >> 11U) + 0.5) * scale;
    return std::sqrt(-2.0 * std::log(first)) * std::cos(2.0 * std::numbers::pi * second);
}

void SensorSuite::sample(Channel& channel, const std::array<double, 6>& truth, TimeNs time_ns) {
    if (!channel.config.enabled || time_ns % channel.config.period_ns != 0) {
        return;
    }

    std::array<double, 6> measured{};
    const double period = static_cast<double>(channel.config.period_ns) * 1e-9;
    for (std::size_t index = 0; index < channel.dimension; ++index) {
        if (channel.sequence > 0) {
            channel.bias[index] += channel.config.bias_walk_std[index] * std::sqrt(period) * normal(channel);
        }
        const double step = channel.config.bias_step_time_ns >= 0
                                && time_ns >= channel.config.bias_step_time_ns
                                ? channel.config.bias_step[index]
                                : 0.0;
        measured[index] = truth[index] + channel.bias[index] + step
                          + channel.config.noise_std[index] * normal(channel);
        const double quantum = channel.config.quantization[index];
        if (quantum > 0.0) {
            measured[index] = std::round(measured[index] / quantum) * quantum;
        }
    }

    if (active(time_ns, channel.config.freeze_start_ns, channel.config.freeze_end_ns) && channel.has_previous) {
        measured = channel.previous;
    } else {
        channel.previous = measured;
        channel.has_previous = true;
    }

    protocol::SensorEnvelope message;
    message.sequence = channel.sequence++;
    message.sample_time_ns = time_ns;
    message.publish_time_ns = time_ns + channel.config.latency_ns;
    message.kind = channel.kind;
    message.values = measured;
    if (active(time_ns, channel.config.timestamp_fault_start_ns, channel.config.timestamp_fault_end_ns)) {
        message.sample_time_ns += channel.config.timestamp_offset_ns;
    }
    if (!active(time_ns, channel.config.dropout_start_ns, channel.config.dropout_end_ns)) {
        pending_.push_back(message);
    }
}

void SensorSuite::sample(const SensorTruth& truth) {
    for (auto& channel : channels_) {
        sample(channel, values(truth, channel.kind), truth.time_ns);
    }
}

std::vector<protocol::SensorEnvelope> SensorSuite::release(TimeNs time_ns) {
    // Release time and sensor kind define deterministic batch order.
    std::stable_sort(pending_.begin(), pending_.end(), [](const auto& left, const auto& right) {
        if (left.publish_time_ns != right.publish_time_ns) {
            return left.publish_time_ns < right.publish_time_ns;
        }
        return left.kind < right.kind;
    });
    const auto end = std::upper_bound(pending_.begin(), pending_.end(), time_ns,
                                      [](TimeNs value, const auto& message) {
                                          return value < message.publish_time_ns;
                                      });
    std::vector<protocol::SensorEnvelope> result(pending_.begin(), end);
    pending_.erase(pending_.begin(), end);
    return result;
}

}
