#pragma once

#include <prometheus/sim/types.hpp>

namespace prometheus::sim {

class Environment {
public:
    explicit Environment(const Scenario& scenario);
    EnvironmentSample sample(TimeNs time_ns, double altitude) const;
    Wrench aerodynamics(const VehicleState& state, const MassProperties& mass, const EnvironmentSample& sample) const;
    Vector3 gravity() const;

private:
    const Scenario& scenario_;
    Vector3 gust_phase_;
};

}
