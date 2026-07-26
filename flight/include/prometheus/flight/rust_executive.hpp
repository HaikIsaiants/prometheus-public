#pragma once

#include <prometheus/flight/executive.hpp>
#include <prometheus/flight/rust_core.h>

#include <cstdint>

namespace prometheus::flight {

enum class GuidanceFallback : std::uint32_t {
    none,
    shifted,
    braking
};

struct RustPreDecision {
    protocol::FlightMode mode{protocol::FlightMode::initialization};
    bool guidance_active{};
    bool ignite{};
};

struct RustGuidanceDecision {
    GuidanceFallback fallback{GuidanceFallback::none};
    bool use_hover{};
};

struct RustPostDecision {
    std::uint32_t faults{};
    GuidanceFallback fallback{GuidanceFallback::none};
    protocol::ActuatorCommand command;
    bool safety_limited{};
};

class RustFlightCore {
public:
    explicit RustFlightCore(const ExecutiveConfig& config);
    RustPreDecision pre_step(const ExecutiveInput& input);
    RustGuidanceDecision guidance(protocol::GuidanceStatus status, bool desired_thrust_available);
    RustPostDecision post_step(const ExecutiveInput& input, protocol::GuidanceStatus status,
                               const ControlOutput& control, double thrust_residual);

private:
    PrometheusRustCoreStorage storage_{};
    double maximum_throttle_{};
    double maximum_gimbal_rad_{};
};

}
