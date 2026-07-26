#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROMETHEUS_RUST_CORE_ABI_VERSION 1U
#define PROMETHEUS_RUST_CORE_SENSOR_COUNT 4U
#define PROMETHEUS_RUST_CORE_MAX_ENGINES 8U

#define PROMETHEUS_RUST_CORE_OK 0U
#define PROMETHEUS_RUST_CORE_NULL 1U
#define PROMETHEUS_RUST_CORE_ABI 2U
#define PROMETHEUS_RUST_CORE_CONFIG 3U
#define PROMETHEUS_RUST_CORE_INPUT 4U
#define PROMETHEUS_RUST_CORE_STATE 5U

typedef union {
    uint64_t words[64];
    double alignment;
} PrometheusRustCoreStorage;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    int64_t control_period_ns;
    int64_t navigation_convergence_ns;
    double terminal_descent_altitude_m;
    double touchdown_altitude_m;
    double touchdown_tolerance_m;
    double terminal_vertical_speed_mps;
    uint32_t fault_debounce_ticks;
    uint32_t engine_count;
    double thrust_residual_limit;
    double maximum_throttle;
    double maximum_gimbal_rad;
    double throttle_slew_per_s;
    double gimbal_slew_radps;
    double control_step_s;
} PrometheusRustCoreConfig;

typedef struct {
    uint32_t ignited;
    uint32_t faulted;
} PrometheusRustCoreEngineFeedback;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    int64_t time_ns;
    double altitude_m;
    double vertical_speed_mps;
    int64_t imu_data_age_ns;
    uint32_t imu_health;
    uint32_t navigation_valid;
    uint32_t engine_count;
    uint32_t reserved;
    PrometheusRustCoreEngineFeedback engines[PROMETHEUS_RUST_CORE_MAX_ENGINES];
} PrometheusRustCorePreStepInput;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t mode;
    uint32_t guidance_active;
    uint32_t ignite;
    uint32_t reserved;
} PrometheusRustCorePreStepOutput;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t guidance_status;
    uint32_t desired_thrust_available;
} PrometheusRustCoreGuidanceInput;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t fallback;
    uint32_t use_hover;
} PrometheusRustCoreGuidanceOutput;

typedef struct {
    int64_t data_age_ns;
    uint64_t accepted_count;
    uint64_t rejected_count;
    uint32_t health;
    uint32_t reserved;
} PrometheusRustCoreDiagnostic;

typedef struct {
    uint32_t engine_id;
    uint32_t ignite;
    double throttle;
    double gimbal_x_rad;
    double gimbal_y_rad;
} PrometheusRustCoreActuatorRequest;

typedef struct {
    uint32_t engine_id;
    uint32_t ignite;
    double throttle;
    double gimbal_x_rad;
    double gimbal_y_rad;
} PrometheusRustCoreActuatorCommand;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    PrometheusRustCoreDiagnostic diagnostics[PROMETHEUS_RUST_CORE_SENSOR_COUNT];
    double thrust_residual;
    uint32_t guidance_status;
    uint32_t control_saturated;
    uint32_t engine_count;
    uint32_t reserved;
    PrometheusRustCoreActuatorRequest engines[PROMETHEUS_RUST_CORE_MAX_ENGINES];
} PrometheusRustCorePostStepInput;

typedef struct {
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t faults;
    uint32_t fallback;
    uint32_t safety_limited;
    uint32_t engine_count;
    PrometheusRustCoreActuatorCommand engines[PROMETHEUS_RUST_CORE_MAX_ENGINES];
} PrometheusRustCorePostStepOutput;

uint32_t prometheus_rust_core_abi_version(void);
uint32_t prometheus_rust_core_init(PrometheusRustCoreStorage* storage,
                                   const PrometheusRustCoreConfig* config);
uint32_t prometheus_rust_core_pre_step(PrometheusRustCoreStorage* storage,
                                       const PrometheusRustCorePreStepInput* input,
                                       PrometheusRustCorePreStepOutput* output);
uint32_t prometheus_rust_core_guidance(PrometheusRustCoreStorage* storage,
                                       const PrometheusRustCoreGuidanceInput* input,
                                       PrometheusRustCoreGuidanceOutput* output);
uint32_t prometheus_rust_core_post_step(PrometheusRustCoreStorage* storage,
                                        const PrometheusRustCorePostStepInput* input,
                                        PrometheusRustCorePostStepOutput* output);

#ifdef __cplusplus
}
#endif
