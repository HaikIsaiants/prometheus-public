#pragma once

#include <prometheus/sim/types.hpp>

namespace prometheus::sim {

class EngineCluster {
public:
    explicit EngineCluster(const Scenario& scenario);
    EngineOutput update(TimeNs time_ns, double dt, double propellant_mass, const protocol::ActuatorCommand& command);
    const protocol::ActuatorAcknowledgement& acknowledgement() const;

private:
    const Scenario& scenario_;
    std::vector<EngineState> states_;
    std::vector<Vector3> mounts_;
    protocol::ActuatorAcknowledgement acknowledgement_;
};

}
