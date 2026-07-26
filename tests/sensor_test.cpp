#include "test_helpers.hpp"

#include <prometheus/sim/sensors.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace {

using prometheus::protocol::SensorEnvelope;
using prometheus::protocol::SensorKind;
using prometheus::sim::Scenario;
using prometheus::sim::SensorModelConfig;
using prometheus::sim::SensorSuite;
using prometheus::sim::SensorTruth;
using prometheus::sim::TimeNs;

SensorModelConfig& config(Scenario& scenario, SensorKind kind) {
    switch (kind) {
    case SensorKind::imu:
        return scenario.imu;
    case SensorKind::gnss:
        return scenario.gnss;
    case SensorKind::barometer:
        return scenario.barometer;
    case SensorKind::radar_altimeter:
        return scenario.radar_altimeter;
    case SensorKind::clock:
        break;
    }
    throw std::invalid_argument("clock has no sensor model");
}

void enable_sensors(Scenario& scenario) {
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        config(scenario, kind).enabled = true;
    }
}

void configure_period(Scenario& scenario, TimeNs period_ns) {
    enable_sensors(scenario);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        config(scenario, kind).period_ns = period_ns;
    }
}

SensorTruth truth(TimeNs time_ns, double offset = 0.0) {
    SensorTruth result;
    result.time_ns = time_ns;
    result.specific_force_b = {offset + 1.0, offset + 2.0, offset + 3.0};
    result.angular_rate_b = {offset + 4.0, offset + 5.0, offset + 6.0};
    result.position_n = {offset + 7.0, offset + 8.0, offset + 9.0};
    result.velocity_n = {offset + 10.0, offset + 11.0, offset + 12.0};
    result.altitude = offset + 13.0;
    result.height_above_ground = offset + 14.0;
    return result;
}

std::vector<SensorEnvelope> step(SensorSuite& suite, const SensorTruth& value) {
    suite.sample(value);
    return suite.release(value.time_ns);
}

const SensorEnvelope& find(const std::vector<SensorEnvelope>& messages, SensorKind kind) {
    for (const auto& message : messages) {
        if (message.kind == kind) {
            return message;
        }
    }
    throw std::invalid_argument("sensor message not found");
}

std::size_t dimension(SensorKind kind) {
    return kind == SensorKind::imu || kind == SensorKind::gnss ? 6U : 1U;
}

}

TEST(Sensors, IdealMeasurementsUseIndependentRatesAndStableOrder) {
    auto scenario = prometheus::test::scenario();
    enable_sensors(scenario);
    SensorSuite suite(scenario);
    std::array<std::size_t, 5> counts{};

    for (TimeNs time_ns = 0; time_ns < 1'000'000'000; time_ns += scenario.step_ns) {
        const auto messages = step(suite, truth(time_ns));
        for (const auto& message : messages) {
            ++counts[static_cast<std::size_t>(message.kind)];
            EXPECT_EQ(message.sample_time_ns, time_ns);
            EXPECT_EQ(message.publish_time_ns, time_ns);
        }
        if (time_ns == 0) {
            ASSERT_EQ(messages.size(), 4U);
            EXPECT_EQ(messages[0].kind, SensorKind::imu);
            EXPECT_EQ(messages[1].kind, SensorKind::gnss);
            EXPECT_EQ(messages[2].kind, SensorKind::barometer);
            EXPECT_EQ(messages[3].kind, SensorKind::radar_altimeter);
            for (std::size_t index = 0; index < 6; ++index) {
                EXPECT_DOUBLE_EQ(messages[0].values[index], static_cast<double>(index + 1));
                EXPECT_DOUBLE_EQ(messages[1].values[index], static_cast<double>(index + 7));
            }
            EXPECT_DOUBLE_EQ(messages[2].values[0], 13.0);
            EXPECT_DOUBLE_EQ(messages[3].values[0], 14.0);
        }
    }

    EXPECT_EQ(counts[static_cast<std::size_t>(SensorKind::imu)], 200U);
    EXPECT_EQ(counts[static_cast<std::size_t>(SensorKind::gnss)], 10U);
    EXPECT_EQ(counts[static_cast<std::size_t>(SensorKind::barometer)], 25U);
    EXPECT_EQ(counts[static_cast<std::size_t>(SensorKind::radar_altimeter)], 50U);
}

TEST(Sensors, ReleasesMeasurementsAfterConfiguredLatency) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, 20'000'000);
    scenario.imu.latency_ns = 35'000'000;
    scenario.gnss.latency_ns = 30'000'000;
    scenario.barometer.latency_ns = 25'000'000;
    scenario.radar_altimeter.latency_ns = 20'000'000;
    SensorSuite suite(scenario);
    suite.sample(truth(0));

    EXPECT_TRUE(suite.release(19'999'999).empty());
    const auto radar = suite.release(20'000'000);
    const auto barometer = suite.release(25'000'000);
    const auto gnss = suite.release(30'000'000);
    const auto imu = suite.release(35'000'000);
    ASSERT_EQ(radar.size(), 1U);
    ASSERT_EQ(barometer.size(), 1U);
    ASSERT_EQ(gnss.size(), 1U);
    ASSERT_EQ(imu.size(), 1U);
    EXPECT_EQ(radar[0].kind, SensorKind::radar_altimeter);
    EXPECT_EQ(barometer[0].kind, SensorKind::barometer);
    EXPECT_EQ(gnss[0].kind, SensorKind::gnss);
    EXPECT_EQ(imu[0].kind, SensorKind::imu);
    EXPECT_EQ(radar[0].sample_time_ns, 0);
    EXPECT_EQ(imu[0].publish_time_ns, 35'000'000);
}

TEST(Sensors, AppliesConfiguredBiasExactly) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        auto& value = config(scenario, kind);
        value.bias = {0.5, -0.5, 1.0, -1.0, 1.5, -1.5};
    }
    SensorSuite suite(scenario);
    const auto messages = step(suite, truth(0));
    const std::array<double, 6> offsets{0.5, -0.5, 1.0, -1.0, 1.5, -1.5};

    for (const auto& message : messages) {
        const auto base = message.kind == SensorKind::imu ? 1.0
                          : message.kind == SensorKind::gnss ? 7.0
                          : message.kind == SensorKind::barometer ? 13.0
                                                                 : 14.0;
        for (std::size_t index = 0; index < dimension(message.kind); ++index) {
            EXPECT_DOUBLE_EQ(message.values[index], base + static_cast<double>(index) + offsets[index]);
        }
    }
}

TEST(Sensors, AppliesPersistentTimedBiasStep) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        auto& value = config(scenario, kind);
        value.bias_step = {0.5, -0.5, 1.0, -1.0, 1.5, -1.5};
        value.bias_step_time_ns = scenario.step_ns;
    }
    SensorSuite suite(scenario);
    const auto before = step(suite, truth(0));
    const auto at_step = step(suite, truth(scenario.step_ns));
    const auto after = step(suite, truth(2 * scenario.step_ns));
    const std::array<double, 6> offsets{0.5, -0.5, 1.0, -1.0, 1.5, -1.5};

    ASSERT_EQ(before.size(), 4U);
    ASSERT_EQ(at_step.size(), 4U);
    ASSERT_EQ(after.size(), 4U);
    for (std::size_t message = 0; message < before.size(); ++message) {
        for (std::size_t index = 0; index < dimension(before[message].kind); ++index) {
            EXPECT_DOUBLE_EQ(at_step[message].values[index], before[message].values[index] + offsets[index]);
            EXPECT_DOUBLE_EQ(after[message].values[index], before[message].values[index] + offsets[index]);
        }
    }
}

TEST(Sensors, NoiseIsDeterministicForASeedAndChangesWithSeed) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        config(scenario, kind).noise_std.fill(0.5);
    }
    auto changed = scenario;
    ++changed.seed;
    SensorSuite first(scenario);
    SensorSuite second(scenario);
    SensorSuite third(changed);
    std::array<double, 4> sums{};
    bool seed_changed{};

    for (TimeNs time_ns = 0; time_ns < 2'560'000'000; time_ns += scenario.step_ns) {
        const auto a = step(first, truth(time_ns, -1.0));
        const auto b = step(second, truth(time_ns, -1.0));
        const auto c = step(third, truth(time_ns, -1.0));
        ASSERT_EQ(a.size(), 4U);
        ASSERT_EQ(b.size(), a.size());
        ASSERT_EQ(c.size(), a.size());
        for (std::size_t message_index = 0; message_index < a.size(); ++message_index) {
            for (std::size_t value_index = 0; value_index < dimension(a[message_index].kind); ++value_index) {
                EXPECT_DOUBLE_EQ(a[message_index].values[value_index], b[message_index].values[value_index]);
                seed_changed = seed_changed
                               || a[message_index].values[value_index] != c[message_index].values[value_index];
            }
            const auto base = a[message_index].kind == SensorKind::imu ? 0.0
                              : a[message_index].kind == SensorKind::gnss ? 6.0
                              : a[message_index].kind == SensorKind::barometer ? 12.0
                                                                             : 13.0;
            sums[message_index] += a[message_index].values[0] - base;
        }
    }

    EXPECT_TRUE(seed_changed);
    for (const auto sum : sums) {
        EXPECT_LT(std::abs(sum / 512.0), 0.08);
    }
}

TEST(Sensors, QuantizesEverySensorPayload) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        config(scenario, kind).quantization.fill(0.25);
    }
    SensorSuite suite(scenario);
    const auto messages = step(suite, truth(0, 0.13));

    for (const auto& message : messages) {
        for (std::size_t index = 0; index < dimension(message.kind); ++index) {
            EXPECT_NEAR(message.values[index] / 0.25, std::round(message.values[index] / 0.25), 1e-12);
        }
    }
    EXPECT_DOUBLE_EQ(find(messages, SensorKind::imu).values[0], 1.25);
    EXPECT_DOUBLE_EQ(find(messages, SensorKind::barometer).values[0], 13.25);
}

TEST(Sensors, DropoutSuppressesMessagesAndConsumesSequences) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        auto& value = config(scenario, kind);
        value.dropout_start_ns = 5'000'000;
        value.dropout_end_ns = 15'000'000;
    }
    SensorSuite suite(scenario);

    EXPECT_EQ(step(suite, truth(0)).size(), 4U);
    EXPECT_TRUE(step(suite, truth(5'000'000)).empty());
    EXPECT_TRUE(step(suite, truth(10'000'000)).empty());
    const auto recovered = step(suite, truth(15'000'000));
    ASSERT_EQ(recovered.size(), 4U);
    for (const auto& message : recovered) {
        EXPECT_EQ(message.sequence, 3U);
    }
}

TEST(Sensors, FreezeRepeatsPayloadWhileTimestampsAdvance) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        auto& value = config(scenario, kind);
        value.freeze_start_ns = 5'000'000;
        value.freeze_end_ns = 15'000'000;
    }
    SensorSuite suite(scenario);
    const auto initial = step(suite, truth(0));
    const auto first_frozen = step(suite, truth(5'000'000, 100.0));
    const auto second_frozen = step(suite, truth(10'000'000, 200.0));
    const auto recovered = step(suite, truth(15'000'000, 300.0));

    ASSERT_EQ(initial.size(), 4U);
    ASSERT_EQ(first_frozen.size(), 4U);
    ASSERT_EQ(second_frozen.size(), 4U);
    ASSERT_EQ(recovered.size(), 4U);
    for (std::size_t message_index = 0; message_index < initial.size(); ++message_index) {
        for (std::size_t value_index = 0; value_index < dimension(initial[message_index].kind); ++value_index) {
            EXPECT_DOUBLE_EQ(first_frozen[message_index].values[value_index],
                             initial[message_index].values[value_index]);
            EXPECT_DOUBLE_EQ(second_frozen[message_index].values[value_index],
                             initial[message_index].values[value_index]);
            EXPECT_NE(recovered[message_index].values[value_index], initial[message_index].values[value_index]);
        }
        EXPECT_EQ(first_frozen[message_index].sample_time_ns, 5'000'000);
        EXPECT_EQ(second_frozen[message_index].sample_time_ns, 10'000'000);
    }
}

TEST(Sensors, TimestampFaultChangesOnlyReportedSampleTime) {
    auto scenario = prometheus::test::scenario();
    configure_period(scenario, scenario.step_ns);
    for (const auto kind : {SensorKind::imu, SensorKind::gnss, SensorKind::barometer,
                            SensorKind::radar_altimeter}) {
        auto& value = config(scenario, kind);
        value.timestamp_fault_start_ns = 5'000'000;
        value.timestamp_fault_end_ns = 15'000'000;
        value.timestamp_offset_ns = 7'000'000;
    }
    SensorSuite suite(scenario);
    step(suite, truth(0));
    const auto faulted = step(suite, truth(5'000'000));
    const auto recovered = step(suite, truth(15'000'000));

    ASSERT_EQ(faulted.size(), 4U);
    ASSERT_EQ(recovered.size(), 4U);
    for (const auto& message : faulted) {
        EXPECT_EQ(message.sample_time_ns, 12'000'000);
        EXPECT_EQ(message.publish_time_ns, 5'000'000);
    }
    for (const auto& message : recovered) {
        EXPECT_EQ(message.sample_time_ns, 15'000'000);
        EXPECT_EQ(message.publish_time_ns, 15'000'000);
    }
}
