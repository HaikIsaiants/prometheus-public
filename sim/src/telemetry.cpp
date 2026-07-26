#include <prometheus/sim/telemetry.hpp>

#include <hdf5.h>

#include <bit>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace prometheus::sim {
namespace {

class Hash64 {
public:
    void boolean(bool value) {
        byte(value ? 1U : 0U);
    }

    template <typename T>
    void integer(T value) {
        using Unsigned = std::make_unsigned_t<T>;
        const auto converted = static_cast<Unsigned>(value);
        for (std::size_t index = 0; index < sizeof(T); ++index) {
            byte(static_cast<std::uint8_t>(converted >> (8U * index)));
        }
    }

    void real(double value) {
        if (!std::isfinite(value)) {
            throw std::runtime_error("non-finite telemetry value");
        }
        // Canonicalize signed zero before hashing its IEEE-754 bits.
        if (value == 0.0) {
            value = 0.0;
        }
        integer(std::bit_cast<std::uint64_t>(value));
    }

    void text(const std::string& value) {
        integer<std::uint64_t>(value.size());
        for (const unsigned char character : value) {
            byte(character);
        }
    }

    std::string hex() const {
        std::ostringstream stream;
        stream << std::hex << std::setfill('0') << std::setw(16) << value_;
        return stream.str();
    }

private:
    void byte(std::uint8_t value) {
        value_ ^= value;
        value_ *= 1099511628211ULL;
    }

    std::uint64_t value_{14695981039346656037ULL};
};

void hash_vector(Hash64& hash, const Vector3& value) {
    hash.real(value.x());
    hash.real(value.y());
    hash.real(value.z());
}

void hash_quaternion(Hash64& hash, const Quaternion& value) {
    hash.real(value.w());
    hash.real(value.x());
    hash.real(value.y());
    hash.real(value.z());
}

void hash_matrix(Hash64& hash, const Matrix3& value) {
    for (Eigen::Index row = 0; row < 3; ++row) {
        for (Eigen::Index column = 0; column < 3; ++column) {
            hash.real(value(row, column));
        }
    }
}

template <std::size_t Size>
void hash_array(Hash64& hash, const std::array<double, Size>& values) {
    for (const double value : values) {
        hash.real(value);
    }
}

void hash_sensor(Hash64& hash, const protocol::SensorEnvelope& sensor) {
    hash.integer(sensor.sequence);
    hash.integer(sensor.sample_time_ns);
    hash.integer(sensor.publish_time_ns);
    hash.integer(static_cast<std::uint8_t>(sensor.kind));
    for (std::size_t index = 0; index < protocol::sensor_dimension(sensor.kind); ++index) {
        hash.real(sensor.values[index]);
    }
}

void hash_navigation(Hash64& hash, const protocol::NavigationTelemetry& navigation) {
    hash.integer(navigation.sequence);
    hash.integer(navigation.time_ns);
    hash.boolean(navigation.valid);
    hash.integer(static_cast<std::uint8_t>(navigation.mode));
    hash_array(hash, navigation.position);
    hash_array(hash, navigation.velocity);
    hash_array(hash, navigation.attitude_nb);
    hash_array(hash, navigation.accel_bias);
    hash_array(hash, navigation.gyro_bias);
    hash_array(hash, navigation.covariance);
    for (const auto& diagnostic : navigation.diagnostics) {
        hash.integer(static_cast<std::uint8_t>(diagnostic.kind));
        hash.integer(static_cast<std::uint8_t>(diagnostic.health));
        hash.integer(diagnostic.data_age_ns);
        hash.real(diagnostic.nis);
        hash.integer(diagnostic.innovation_size);
        hash_array(hash, diagnostic.innovation);
        hash.integer(diagnostic.accepted_count);
        hash.integer(diagnostic.rejected_count);
    }
}

void hash_flight(Hash64& hash, const protocol::FlightTelemetry& flight) {
    hash.integer(flight.sequence);
    hash.integer(flight.time_ns);
    hash.integer(static_cast<std::uint8_t>(flight.mode));
    hash.integer(static_cast<std::uint8_t>(flight.guidance_status));
    hash.integer(static_cast<std::uint8_t>(flight.guidance_solve_status));
    hash.integer(flight.faults);
    hash_array(hash, flight.desired_thrust_n);
    hash_array(hash, flight.target_attitude_nb);
    hash_array(hash, flight.constraint_margin);
    hash.real(flight.objective);
    hash.integer(flight.iterations);
    hash.integer(flight.guidance_updates);
    hash.boolean(flight.control_saturated);
    hash.real(flight.thrust_residual);
}

void require(herr_t status, const std::string& message) {
    if (status < 0) {
        throw std::runtime_error(message);
    }
}

void dataset(hid_t file, const std::string& name, hid_t type, const std::vector<hsize_t>& dimensions,
             const void* data) {
    const hid_t space = H5Screate_simple(static_cast<int>(dimensions.size()), dimensions.data(), nullptr);
    if (space < 0) {
        throw std::runtime_error("cannot create HDF5 dataspace");
    }
    const hid_t value = H5Dcreate2(file, name.c_str(), type, space, H5P_DEFAULT, H5P_DEFAULT, H5P_DEFAULT);
    if (value < 0) {
        H5Sclose(space);
        throw std::runtime_error("cannot create HDF5 dataset");
    }
    if (!dimensions.empty() && dimensions[0] > 0) {
        require(H5Dwrite(value, type, H5S_ALL, H5S_ALL, H5P_DEFAULT, data), "cannot write HDF5 dataset");
    }
    H5Dclose(value);
    H5Sclose(space);
}

void string_attribute(hid_t file, const std::string& name, const std::string& value) {
    const hid_t space = H5Screate(H5S_SCALAR);
    const hid_t type = H5Tcopy(H5T_C_S1);
    H5Tset_size(type, value.size() + 1);
    H5Tset_strpad(type, H5T_STR_NULLTERM);
    const hid_t attribute = H5Acreate2(file, name.c_str(), type, space, H5P_DEFAULT, H5P_DEFAULT);
    if (attribute < 0) {
        H5Tclose(type);
        H5Sclose(space);
        throw std::runtime_error("cannot create HDF5 attribute");
    }
    require(H5Awrite(attribute, type, value.c_str()), "cannot write HDF5 attribute");
    H5Aclose(attribute);
    H5Tclose(type);
    H5Sclose(space);
}

template <typename T>
void numeric_attribute(hid_t file, const std::string& name, hid_t type, const T& value) {
    const hid_t space = H5Screate(H5S_SCALAR);
    const hid_t attribute = H5Acreate2(file, name.c_str(), type, space, H5P_DEFAULT, H5P_DEFAULT);
    if (attribute < 0) {
        H5Sclose(space);
        throw std::runtime_error("cannot create HDF5 attribute");
    }
    require(H5Awrite(attribute, type, &value), "cannot write HDF5 attribute");
    H5Aclose(attribute);
    H5Sclose(space);
}

std::string joined(const std::vector<std::string>& values) {
    std::ostringstream stream;
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (index > 0) {
            stream << ',';
        }
        stream << values[index];
    }
    return stream.str();
}

}

std::string canonical_hash(const Scenario& scenario, const std::vector<TelemetrySample>& samples,
                           const TerminalReport& terminal) {
    Hash64 hash;
    hash.integer(scenario.schema_version);
    hash.text(scenario.name);
    hash.integer(scenario.seed);
    hash.integer(scenario.step_ns);
    hash.integer<std::uint64_t>(samples.size());
    for (const auto& sample : samples) {
        hash.integer(sample.state.time_ns);
        hash_vector(hash, sample.state.position);
        hash_vector(hash, sample.state.velocity);
        hash_quaternion(hash, sample.state.attitude);
        hash_vector(hash, sample.state.angular_velocity);
        hash.real(sample.state.propellant_mass);
        hash.real(sample.mass.mass);
        hash_vector(hash, sample.mass.center_of_mass);
        hash_matrix(hash, sample.mass.inertia);
        hash_matrix(hash, sample.mass.inertia_rate);
        hash.real(sample.environment.density);
        hash_vector(hash, sample.environment.wind);
        hash_vector(hash, sample.engine_wrench.force);
        hash_vector(hash, sample.engine_wrench.moment);
        hash_vector(hash, sample.aerodynamic_wrench.force);
        hash_vector(hash, sample.aerodynamic_wrench.moment);
        hash.integer(sample.command.sequence);
        hash.integer(sample.command.command_time_ns);
        hash.integer(sample.command.valid_until_ns);
        hash.integer<std::uint64_t>(sample.command.engines.size());
        for (const auto& engine : sample.command.engines) {
            hash.integer(engine.engine_id);
            hash.boolean(engine.ignite);
            hash.real(engine.throttle);
            hash.real(engine.gimbal_x_rad);
            hash.real(engine.gimbal_y_rad);
        }
        hash.integer(sample.acknowledgement.sequence);
        hash.integer(sample.acknowledgement.time_ns);
        hash.integer<std::uint64_t>(sample.acknowledgement.engines.size());
        for (const auto& engine : sample.acknowledgement.engines) {
            hash.integer(engine.engine_id);
            hash.boolean(engine.ignited);
            hash.real(engine.throttle);
            hash.real(engine.gimbal_x_rad);
            hash.real(engine.gimbal_y_rad);
            hash.boolean(engine.saturated);
            hash.boolean(engine.faulted);
        }
        hash.integer<std::uint64_t>(sample.sensors.size());
        for (const auto& sensor : sample.sensors) {
            hash_sensor(hash, sensor);
        }
        hash_navigation(hash, sample.navigation);
        if (scenario.flight_control_enabled) {
            hash.boolean(sample.flight.has_value());
            if (sample.flight) {
                hash_flight(hash, *sample.flight);
            }
        }
        if (sample.injected_fault_mask != 0U) {
            hash.integer(sample.injected_fault_mask);
        }
    }
    hash.boolean(terminal.touchdown);
    hash.integer(terminal.time_ns);
    hash_vector(hash, terminal.position);
    hash_vector(hash, terminal.velocity);
    hash.real(terminal.tilt);
    hash.real(terminal.body_rate);
    hash.real(terminal.fuel_reserve);
    hash.boolean(terminal.constraints_satisfied);
    hash.integer<std::uint64_t>(terminal.violations.size());
    for (const auto& violation : terminal.violations) {
        hash.text(violation);
    }
    return hash.hex();
}

void write_hdf5(const std::filesystem::path& path, const Scenario& scenario,
                const std::vector<TelemetrySample>& samples, const TerminalReport& terminal,
                const std::string& hash) {
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }
    const hid_t file = H5Fcreate(path.string().c_str(), H5F_ACC_TRUNC, H5P_DEFAULT, H5P_DEFAULT);
    if (file < 0) {
        throw std::runtime_error("cannot create HDF5 file");
    }

    try {
        const hsize_t count = samples.size();
        std::vector<long long> time;
        std::vector<double> position;
        std::vector<double> velocity;
        std::vector<double> attitude;
        std::vector<double> angular_rate;
        std::vector<double> propellant;
        std::vector<double> mass;
        std::vector<double> center_of_mass;
        std::vector<double> inertia;
        std::vector<double> wind;
        std::vector<double> density;
        std::vector<double> engine_force;
        std::vector<double> engine_moment;
        std::vector<double> aerodynamic_force;
        std::vector<double> aerodynamic_moment;
        std::vector<double> command;
        std::vector<double> engine_state;
        std::vector<long long> navigation_time;
        std::vector<int> navigation_valid;
        std::vector<unsigned char> navigation_mode;
        std::vector<double> navigation_position;
        std::vector<double> navigation_velocity;
        std::vector<double> navigation_attitude;
        std::vector<double> accelerometer_bias;
        std::vector<double> gyroscope_bias;
        std::vector<double> navigation_covariance;
        std::vector<unsigned char> sensor_health;
        std::vector<long long> sensor_data_age;
        std::vector<double> sensor_nis;
        std::vector<unsigned char> innovation_size;
        std::vector<double> sensor_innovation;
        std::vector<unsigned long long> sensor_accepted;
        std::vector<unsigned long long> sensor_rejected;
        std::vector<unsigned long long> sensor_sequence;
        std::vector<long long> sensor_sample_time;
        std::vector<long long> sensor_publish_time;
        std::vector<unsigned char> sensor_kind;
        std::vector<double> sensor_values;
        std::vector<int> flight_present;
        std::vector<unsigned char> flight_mode;
        std::vector<unsigned char> guidance_status;
        std::vector<unsigned char> guidance_solve_status;
        std::vector<unsigned int> flight_faults;
        std::vector<unsigned int> injected_faults;
        std::vector<double> desired_thrust;
        std::vector<double> target_attitude;
        std::vector<double> constraint_margin;
        std::vector<double> guidance_objective;
        std::vector<unsigned int> guidance_iterations;
        std::vector<unsigned long long> guidance_updates;
        std::vector<int> control_saturated;
        std::vector<double> thrust_residual;

        time.reserve(samples.size());
        position.reserve(samples.size() * 3);
        velocity.reserve(samples.size() * 3);
        attitude.reserve(samples.size() * 4);
        angular_rate.reserve(samples.size() * 3);
        propellant.reserve(samples.size());
        mass.reserve(samples.size());
        center_of_mass.reserve(samples.size() * 3);
        inertia.reserve(samples.size() * 9);
        wind.reserve(samples.size() * 3);
        density.reserve(samples.size());
        engine_force.reserve(samples.size() * 3);
        engine_moment.reserve(samples.size() * 3);
        aerodynamic_force.reserve(samples.size() * 3);
        aerodynamic_moment.reserve(samples.size() * 3);
        command.reserve(samples.size() * scenario.engine_count * 4);
        engine_state.reserve(samples.size() * scenario.engine_count * 6);
        navigation_time.reserve(samples.size());
        navigation_valid.reserve(samples.size());
        navigation_mode.reserve(samples.size());
        navigation_position.reserve(samples.size() * 3);
        navigation_velocity.reserve(samples.size() * 3);
        navigation_attitude.reserve(samples.size() * 4);
        accelerometer_bias.reserve(samples.size() * 3);
        gyroscope_bias.reserve(samples.size() * 3);
        navigation_covariance.reserve(samples.size() * 225);
        sensor_health.reserve(samples.size() * 4);
        sensor_data_age.reserve(samples.size() * 4);
        sensor_nis.reserve(samples.size() * 4);
        innovation_size.reserve(samples.size() * 4);
        sensor_innovation.reserve(samples.size() * 24);
        sensor_accepted.reserve(samples.size() * 4);
        sensor_rejected.reserve(samples.size() * 4);
        flight_present.reserve(samples.size());
        flight_mode.reserve(samples.size());
        guidance_status.reserve(samples.size());
        guidance_solve_status.reserve(samples.size());
        flight_faults.reserve(samples.size());
        injected_faults.reserve(samples.size());
        desired_thrust.reserve(samples.size() * 3);
        target_attitude.reserve(samples.size() * 4);
        constraint_margin.reserve(samples.size() * 8);
        guidance_objective.reserve(samples.size());
        guidance_iterations.reserve(samples.size());
        guidance_updates.reserve(samples.size());
        control_saturated.reserve(samples.size());
        thrust_residual.reserve(samples.size());

        const auto append_vector = [](std::vector<double>& target, const Vector3& value) {
            target.push_back(value.x());
            target.push_back(value.y());
            target.push_back(value.z());
        };

        for (const auto& sample : samples) {
            time.push_back(static_cast<long long>(sample.state.time_ns));
            append_vector(position, sample.state.position);
            append_vector(velocity, sample.state.velocity);
            attitude.insert(attitude.end(), {sample.state.attitude.w(), sample.state.attitude.x(),
                                             sample.state.attitude.y(), sample.state.attitude.z()});
            append_vector(angular_rate, sample.state.angular_velocity);
            propellant.push_back(sample.state.propellant_mass);
            mass.push_back(sample.mass.mass);
            append_vector(center_of_mass, sample.mass.center_of_mass);
            for (Eigen::Index row = 0; row < 3; ++row) {
                for (Eigen::Index column = 0; column < 3; ++column) {
                    inertia.push_back(sample.mass.inertia(row, column));
                }
            }
            append_vector(wind, sample.environment.wind);
            density.push_back(sample.environment.density);
            append_vector(engine_force, sample.engine_wrench.force);
            append_vector(engine_moment, sample.engine_wrench.moment);
            append_vector(aerodynamic_force, sample.aerodynamic_wrench.force);
            append_vector(aerodynamic_moment, sample.aerodynamic_wrench.moment);
            for (const auto& engine : sample.command.engines) {
                command.insert(command.end(), {engine.ignite ? 1.0 : 0.0, engine.throttle,
                                               engine.gimbal_x_rad, engine.gimbal_y_rad});
            }
            for (const auto& engine : sample.acknowledgement.engines) {
                engine_state.insert(engine_state.end(), {engine.ignited ? 1.0 : 0.0, engine.throttle,
                                                         engine.gimbal_x_rad, engine.gimbal_y_rad,
                                                         engine.saturated ? 1.0 : 0.0,
                                                         engine.faulted ? 1.0 : 0.0});
            }
            navigation_time.push_back(static_cast<long long>(sample.navigation.time_ns));
            navigation_valid.push_back(sample.navigation.valid ? 1 : 0);
            navigation_mode.push_back(static_cast<unsigned char>(sample.navigation.mode));
            navigation_position.insert(navigation_position.end(), sample.navigation.position.begin(),
                                       sample.navigation.position.end());
            navigation_velocity.insert(navigation_velocity.end(), sample.navigation.velocity.begin(),
                                       sample.navigation.velocity.end());
            navigation_attitude.insert(navigation_attitude.end(), sample.navigation.attitude_nb.begin(),
                                       sample.navigation.attitude_nb.end());
            accelerometer_bias.insert(accelerometer_bias.end(), sample.navigation.accel_bias.begin(),
                                      sample.navigation.accel_bias.end());
            gyroscope_bias.insert(gyroscope_bias.end(), sample.navigation.gyro_bias.begin(),
                                  sample.navigation.gyro_bias.end());
            navigation_covariance.insert(navigation_covariance.end(), sample.navigation.covariance.begin(),
                                         sample.navigation.covariance.end());
            for (const auto& diagnostic : sample.navigation.diagnostics) {
                sensor_health.push_back(static_cast<unsigned char>(diagnostic.health));
                sensor_data_age.push_back(static_cast<long long>(diagnostic.data_age_ns));
                sensor_nis.push_back(diagnostic.nis);
                innovation_size.push_back(diagnostic.innovation_size);
                sensor_innovation.insert(sensor_innovation.end(), diagnostic.innovation.begin(),
                                         diagnostic.innovation.end());
                sensor_accepted.push_back(diagnostic.accepted_count);
                sensor_rejected.push_back(diagnostic.rejected_count);
            }
            for (const auto& sensor : sample.sensors) {
                sensor_sequence.push_back(sensor.sequence);
                sensor_sample_time.push_back(static_cast<long long>(sensor.sample_time_ns));
                sensor_publish_time.push_back(static_cast<long long>(sensor.publish_time_ns));
                sensor_kind.push_back(static_cast<unsigned char>(sensor.kind));
                sensor_values.insert(sensor_values.end(), sensor.values.begin(), sensor.values.end());
            }
            const protocol::FlightTelemetry flight = sample.flight.value_or(protocol::FlightTelemetry{});
            flight_present.push_back(sample.flight ? 1 : 0);
            flight_mode.push_back(static_cast<unsigned char>(flight.mode));
            guidance_status.push_back(static_cast<unsigned char>(flight.guidance_status));
            guidance_solve_status.push_back(static_cast<unsigned char>(flight.guidance_solve_status));
            flight_faults.push_back(flight.faults);
            injected_faults.push_back(sample.injected_fault_mask);
            desired_thrust.insert(desired_thrust.end(), flight.desired_thrust_n.begin(),
                                  flight.desired_thrust_n.end());
            target_attitude.insert(target_attitude.end(), flight.target_attitude_nb.begin(),
                                   flight.target_attitude_nb.end());
            constraint_margin.insert(constraint_margin.end(), flight.constraint_margin.begin(),
                                     flight.constraint_margin.end());
            guidance_objective.push_back(flight.objective);
            guidance_iterations.push_back(flight.iterations);
            guidance_updates.push_back(flight.guidance_updates);
            control_saturated.push_back(flight.control_saturated ? 1 : 0);
            thrust_residual.push_back(flight.thrust_residual);
        }

        dataset(file, "time_ns", H5T_NATIVE_LLONG, {count}, time.data());
        dataset(file, "position_n_m", H5T_NATIVE_DOUBLE, {count, 3}, position.data());
        dataset(file, "velocity_n_mps", H5T_NATIVE_DOUBLE, {count, 3}, velocity.data());
        dataset(file, "attitude_nb", H5T_NATIVE_DOUBLE, {count, 4}, attitude.data());
        dataset(file, "angular_rate_b_radps", H5T_NATIVE_DOUBLE, {count, 3}, angular_rate.data());
        dataset(file, "propellant_mass_kg", H5T_NATIVE_DOUBLE, {count}, propellant.data());
        dataset(file, "vehicle_mass_kg", H5T_NATIVE_DOUBLE, {count}, mass.data());
        dataset(file, "center_of_mass_b_m", H5T_NATIVE_DOUBLE, {count, 3}, center_of_mass.data());
        dataset(file, "inertia_b_kgm2", H5T_NATIVE_DOUBLE, {count, 3, 3}, inertia.data());
        dataset(file, "wind_n_mps", H5T_NATIVE_DOUBLE, {count, 3}, wind.data());
        dataset(file, "air_density_kgpm3", H5T_NATIVE_DOUBLE, {count}, density.data());
        dataset(file, "engine_force_b_n", H5T_NATIVE_DOUBLE, {count, 3}, engine_force.data());
        dataset(file, "engine_moment_b_nm", H5T_NATIVE_DOUBLE, {count, 3}, engine_moment.data());
        dataset(file, "aerodynamic_force_b_n", H5T_NATIVE_DOUBLE, {count, 3}, aerodynamic_force.data());
        dataset(file, "aerodynamic_moment_b_nm", H5T_NATIVE_DOUBLE, {count, 3}, aerodynamic_moment.data());
        dataset(file, "engine_command", H5T_NATIVE_DOUBLE, {count, scenario.engine_count, 4}, command.data());
        dataset(file, "engine_state", H5T_NATIVE_DOUBLE, {count, scenario.engine_count, 6}, engine_state.data());
        dataset(file, "navigation_time_ns", H5T_NATIVE_LLONG, {count}, navigation_time.data());
        dataset(file, "navigation_valid", H5T_NATIVE_INT, {count}, navigation_valid.data());
        dataset(file, "navigation_mode", H5T_NATIVE_UCHAR, {count}, navigation_mode.data());
        dataset(file, "navigation_position_n_m", H5T_NATIVE_DOUBLE, {count, 3}, navigation_position.data());
        dataset(file, "navigation_velocity_n_mps", H5T_NATIVE_DOUBLE, {count, 3}, navigation_velocity.data());
        dataset(file, "navigation_attitude_nb", H5T_NATIVE_DOUBLE, {count, 4}, navigation_attitude.data());
        dataset(file, "navigation_accelerometer_bias", H5T_NATIVE_DOUBLE, {count, 3}, accelerometer_bias.data());
        dataset(file, "navigation_gyroscope_bias", H5T_NATIVE_DOUBLE, {count, 3}, gyroscope_bias.data());
        dataset(file, "navigation_covariance", H5T_NATIVE_DOUBLE, {count, 15, 15}, navigation_covariance.data());
        dataset(file, "navigation_sensor_health", H5T_NATIVE_UCHAR, {count, 4}, sensor_health.data());
        dataset(file, "navigation_sensor_data_age_ns", H5T_NATIVE_LLONG, {count, 4}, sensor_data_age.data());
        dataset(file, "navigation_sensor_nis", H5T_NATIVE_DOUBLE, {count, 4}, sensor_nis.data());
        dataset(file, "navigation_innovation_size", H5T_NATIVE_UCHAR, {count, 4}, innovation_size.data());
        dataset(file, "navigation_innovation", H5T_NATIVE_DOUBLE, {count, 4, 6}, sensor_innovation.data());
        dataset(file, "navigation_sensor_accepted", H5T_NATIVE_ULLONG, {count, 4}, sensor_accepted.data());
        dataset(file, "navigation_sensor_rejected", H5T_NATIVE_ULLONG, {count, 4}, sensor_rejected.data());
        const hsize_t sensor_count = sensor_sequence.size();
        dataset(file, "sensor_sequence", H5T_NATIVE_ULLONG, {sensor_count}, sensor_sequence.data());
        dataset(file, "sensor_sample_time_ns", H5T_NATIVE_LLONG, {sensor_count}, sensor_sample_time.data());
        dataset(file, "sensor_publish_time_ns", H5T_NATIVE_LLONG, {sensor_count}, sensor_publish_time.data());
        dataset(file, "sensor_kind", H5T_NATIVE_UCHAR, {sensor_count}, sensor_kind.data());
        dataset(file, "sensor_values", H5T_NATIVE_DOUBLE, {sensor_count, 6}, sensor_values.data());
        dataset(file, "flight_present", H5T_NATIVE_INT, {count}, flight_present.data());
        dataset(file, "flight_mode", H5T_NATIVE_UCHAR, {count}, flight_mode.data());
        dataset(file, "guidance_status", H5T_NATIVE_UCHAR, {count}, guidance_status.data());
        dataset(file, "guidance_solve_status", H5T_NATIVE_UCHAR, {count}, guidance_solve_status.data());
        dataset(file, "flight_faults", H5T_NATIVE_UINT, {count}, flight_faults.data());
        dataset(file, "injected_fault_mask", H5T_NATIVE_UINT, {count}, injected_faults.data());
        dataset(file, "guidance_desired_thrust_n", H5T_NATIVE_DOUBLE, {count, 3}, desired_thrust.data());
        dataset(file, "control_target_attitude_nb", H5T_NATIVE_DOUBLE, {count, 4}, target_attitude.data());
        dataset(file, "guidance_constraint_margin", H5T_NATIVE_DOUBLE, {count, 8}, constraint_margin.data());
        dataset(file, "guidance_objective", H5T_NATIVE_DOUBLE, {count}, guidance_objective.data());
        dataset(file, "guidance_iterations", H5T_NATIVE_UINT, {count}, guidance_iterations.data());
        dataset(file, "guidance_updates", H5T_NATIVE_ULLONG, {count}, guidance_updates.data());
        dataset(file, "control_saturated", H5T_NATIVE_INT, {count}, control_saturated.data());
        dataset(file, "thrust_residual", H5T_NATIVE_DOUBLE, {count}, thrust_residual.data());

        const double terminal_position[] = {terminal.position.x(), terminal.position.y(), terminal.position.z()};
        const double terminal_velocity[] = {terminal.velocity.x(), terminal.velocity.y(), terminal.velocity.z()};
        dataset(file, "terminal_position_n_m", H5T_NATIVE_DOUBLE, {3}, terminal_position);
        dataset(file, "terminal_velocity_n_mps", H5T_NATIVE_DOUBLE, {3}, terminal_velocity);

        string_attribute(file, "scenario_name", scenario.name);
        string_attribute(file, "telemetry_hash", hash);
        string_attribute(file, "terminal_violations", joined(terminal.violations));
        string_attribute(file, "sensor_order", "IMU,GNSS,Barometer,Radar altimeter");
        string_attribute(file, "guidance_constraint_order", "Thrust,Gimbal,Tilt,Throttle slew,Lateral acceleration,Glide slope,Terminal state,Fuel reserve");
        string_attribute(file, "flight_mode_labels", "Initialization,Navigation convergence,Ignition,Powered descent,Terminal descent,Touchdown,Failure declaration");
        string_attribute(file, "flight_fault_labels", "Sensor timeout,Excessive innovation,Thrust residual,Actuator saturation,Guidance infeasible");
        string_attribute(file, "injected_fault_labels", "severe wind,GNSS dropout,GNSS bias step,radar-altimeter freeze,IMU bias step,partial thrust loss,disabled engine,gimbal degradation,guidance timeout");
        numeric_attribute(file, "scenario_schema_version", H5T_NATIVE_UINT32, scenario.schema_version);
        numeric_attribute(file, "scenario_seed", H5T_NATIVE_UINT64, scenario.seed);
        numeric_attribute(file, "step_ns", H5T_NATIVE_INT64, scenario.step_ns);
        const int touchdown = terminal.touchdown ? 1 : 0;
        const int constraints = terminal.constraints_satisfied ? 1 : 0;
        numeric_attribute(file, "terminal_touchdown", H5T_NATIVE_INT, touchdown);
        numeric_attribute(file, "terminal_constraints_satisfied", H5T_NATIVE_INT, constraints);
        numeric_attribute(file, "terminal_time_ns", H5T_NATIVE_INT64, terminal.time_ns);
        numeric_attribute(file, "terminal_tilt_rad", H5T_NATIVE_DOUBLE, terminal.tilt);
        numeric_attribute(file, "terminal_body_rate_radps", H5T_NATIVE_DOUBLE, terminal.body_rate);
        numeric_attribute(file, "terminal_fuel_reserve", H5T_NATIVE_DOUBLE, terminal.fuel_reserve);
        H5Fclose(file);
    } catch (...) {
        H5Fclose(file);
        throw;
    }
}

void write_summary(const std::filesystem::path& path, const Scenario& scenario, const SimulationResult& result) {
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("cannot create summary file");
    }
    output << std::setprecision(17);
    output << "{\n";
    output << "  \"scenario\": \"" << scenario.name << "\",\n";
    output << "  \"seed\": " << scenario.seed << ",\n";
    output << "  \"telemetry_hash\": \"" << result.telemetry_hash << "\",\n";
    output << "  \"sample_count\": " << result.sample_count << ",\n";
    output << "  \"navigation_sample_count\": " << result.navigation_sample_count << ",\n";
    output << "  \"position_rmse_m\": " << result.position_rmse_m << ",\n";
    output << "  \"attitude_rmse_deg\": " << result.attitude_rmse_deg << ",\n";
    output << "  \"flight_sample_count\": " << result.flight_sample_count << ",\n";
    output << "  \"guidance_fallback_count\": " << result.guidance_fallback_count << ",\n";
    output << "  \"failure_sample_count\": " << result.failure_sample_count << ",\n";
    output << "  \"flight_mode_mask\": " << result.flight_mode_mask << ",\n";
    output << "  \"flight_fault_mask\": " << result.flight_fault_mask << ",\n";
    output << "  \"navigation_mode_mask\": " << result.navigation_mode_mask << ",\n";
    output << "  \"injected_fault_mask\": " << result.injected_fault_mask << ",\n";
    output << "  \"maximum_gimbal_tracking_error_rad\": " << result.maximum_gimbal_tracking_error_rad << ",\n";
    output << "  \"guidance_constraint_violation_count\": " << result.guidance_constraint_violation_count << ",\n";
    output << "  \"minimum_guidance_constraint_margin\": [";
    for (std::size_t index = 0; index < result.minimum_guidance_constraint_margin.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        output << result.minimum_guidance_constraint_margin[index];
    }
    output << "],\n";
    output << "  \"touchdown\": " << (result.terminal.touchdown ? "true" : "false") << ",\n";
    output << "  \"time_ns\": " << result.terminal.time_ns << ",\n";
    output << "  \"position_m\": [" << result.terminal.position.x() << ", " << result.terminal.position.y()
           << ", " << result.terminal.position.z() << "],\n";
    output << "  \"velocity_mps\": [" << result.terminal.velocity.x() << ", " << result.terminal.velocity.y()
           << ", " << result.terminal.velocity.z() << "],\n";
    output << "  \"tilt_rad\": " << result.terminal.tilt << ",\n";
    output << "  \"body_rate_radps\": " << result.terminal.body_rate << ",\n";
    output << "  \"fuel_reserve\": " << result.terminal.fuel_reserve << ",\n";
    output << "  \"constraints_satisfied\": " << (result.terminal.constraints_satisfied ? "true" : "false")
           << ",\n";
    output << "  \"violations\": [";
    for (std::size_t index = 0; index < result.terminal.violations.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        output << '\"' << result.terminal.violations[index] << '\"';
    }
    output << "]\n";
    output << "}\n";
}

}
