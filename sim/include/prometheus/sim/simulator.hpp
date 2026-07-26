#pragma once

#include <prometheus/sim/engine.hpp>
#include <prometheus/sim/environment.hpp>
#include <prometheus/sim/sensors.hpp>
#include <prometheus/sim/types.hpp>

#include <vector>

namespace prometheus::sim {

MassProperties mass_properties(const Scenario& scenario, double propellant_mass, double propellant_rate = 0.0);
double vehicle_tilt(const Quaternion& attitude);

class Simulator {
public:
    explicit Simulator(Scenario scenario);
    const Scenario& scenario() const;
    const VehicleState& state() const;
    const std::vector<protocol::SensorEnvelope>& sensors();
    const protocol::ActuatorAcknowledgement& acknowledgement() const;
    bool finished() const;
    void advance(const protocol::ActuatorCommand& command,
                 const protocol::NavigationTelemetry& navigation = {},
                 std::optional<protocol::FlightTelemetry> flight = std::nullopt);
    SimulationResult result() const;
    const std::vector<TelemetrySample>& telemetry() const;

private:
    StateDerivative derivative(const VehicleState& state, TimeNs time_ns, const EngineOutput& engines) const;
    VehicleState integrate(const VehicleState& state, const EngineOutput& engines) const;
    Wrench engine_wrench(const EngineOutput& engines, const MassProperties& mass) const;
    TerminalReport terminal_report(const VehicleState& state, bool touchdown) const;
    void record(const protocol::ActuatorCommand& command, const EngineOutput& engines,
                const protocol::NavigationTelemetry& navigation,
                std::optional<protocol::FlightTelemetry> flight);
    void sample_sensors(const Wrench& propulsion, const Wrench& aerodynamic, const MassProperties& mass);

    Scenario scenario_;
    Environment environment_;
    EngineCluster engines_;
    SensorSuite sensors_;
    VehicleState state_;
    std::vector<TelemetrySample> telemetry_;
    std::vector<protocol::SensorEnvelope> sensor_batch_;
    TimeNs sensor_batch_time_{-1};
    TerminalReport terminal_;
    bool finished_{};
};

}
