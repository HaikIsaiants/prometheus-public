#![cfg_attr(not(test), no_std)]

use core::mem::size_of;
use core::ptr;

#[cfg(not(test))]
use core::panic::PanicInfo;

#[cfg(not(test))]
extern "C" {
    fn abort() -> !;
}

const ABI_VERSION: u32 = 1;
const SENSOR_COUNT: usize = 4;
const MAX_ENGINES: usize = 8;
const STORAGE_WORDS: usize = 64;
const MAGIC: u64 = 0x5052_4f4d_5255_5354;

const OK: u32 = 0;
const NULL: u32 = 1;
const ABI: u32 = 2;
const CONFIG: u32 = 3;
const INPUT: u32 = 4;
const STATE: u32 = 5;

const MODE_INITIALIZATION: u32 = 0;
const MODE_NAVIGATION_CONVERGENCE: u32 = 1;
const MODE_IGNITION: u32 = 2;
const MODE_POWERED_DESCENT: u32 = 3;
const MODE_TERMINAL_DESCENT: u32 = 4;
const MODE_TOUCHDOWN: u32 = 5;
const MODE_FAILURE_DECLARATION: u32 = 6;

const HEALTH_DEGRADED: u32 = 2;
const HEALTH_FAILED: u32 = 3;

const GUIDANCE_SHIFTED: u32 = 2;
const GUIDANCE_BRAKING: u32 = 3;
const GUIDANCE_INFEASIBLE: u32 = 4;
const GUIDANCE_TIMEOUT: u32 = 5;

const FALLBACK_NONE: u32 = 0;
const FALLBACK_SHIFTED: u32 = 1;
const FALLBACK_BRAKING: u32 = 2;

const FAULT_SENSOR_TIMEOUT: u32 = 1 << 0;
const FAULT_EXCESSIVE_INNOVATION: u32 = 1 << 1;
const FAULT_THRUST_RESIDUAL: u32 = 1 << 2;
const FAULT_ACTUATOR_SATURATION: u32 = 1 << 3;
const FAULT_GUIDANCE_INFEASIBLE: u32 = 1 << 4;

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    unsafe { abort() }
}

#[cfg(not(test))]
#[no_mangle]
pub extern "C" fn rust_eh_personality() {}

#[repr(C)]
pub union PrometheusRustCoreStorage {
    pub words: [u64; STORAGE_WORDS],
    pub alignment: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreConfig {
    pub abi_version: u32,
    pub struct_size: u32,
    pub control_period_ns: i64,
    pub navigation_convergence_ns: i64,
    pub terminal_descent_altitude_m: f64,
    pub touchdown_altitude_m: f64,
    pub touchdown_tolerance_m: f64,
    pub terminal_vertical_speed_mps: f64,
    pub fault_debounce_ticks: u32,
    pub engine_count: u32,
    pub thrust_residual_limit: f64,
    pub maximum_throttle: f64,
    pub maximum_gimbal_rad: f64,
    pub throttle_slew_per_s: f64,
    pub gimbal_slew_radps: f64,
    pub control_step_s: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreEngineFeedback {
    pub ignited: u32,
    pub faulted: u32,
}

#[cfg(test)]
impl PrometheusRustCoreEngineFeedback {
    const EMPTY: Self = Self {
        ignited: 0,
        faulted: 0,
    };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCorePreStepInput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub time_ns: i64,
    pub altitude_m: f64,
    pub vertical_speed_mps: f64,
    pub imu_data_age_ns: i64,
    pub imu_health: u32,
    pub navigation_valid: u32,
    pub engine_count: u32,
    pub reserved: u32,
    pub engines: [PrometheusRustCoreEngineFeedback; MAX_ENGINES],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCorePreStepOutput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub mode: u32,
    pub guidance_active: u32,
    pub ignite: u32,
    pub reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreGuidanceInput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub guidance_status: u32,
    pub desired_thrust_available: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreGuidanceOutput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub fallback: u32,
    pub use_hover: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreDiagnostic {
    pub data_age_ns: i64,
    pub accepted_count: u64,
    pub rejected_count: u64,
    pub health: u32,
    pub reserved: u32,
}

#[cfg(test)]
impl PrometheusRustCoreDiagnostic {
    const EMPTY: Self = Self {
        data_age_ns: 0,
        accepted_count: 0,
        rejected_count: 0,
        health: 0,
        reserved: 0,
    };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreActuatorRequest {
    pub engine_id: u32,
    pub ignite: u32,
    pub throttle: f64,
    pub gimbal_x_rad: f64,
    pub gimbal_y_rad: f64,
}

#[cfg(test)]
impl PrometheusRustCoreActuatorRequest {
    const EMPTY: Self = Self {
        engine_id: 0,
        ignite: 0,
        throttle: 0.0,
        gimbal_x_rad: 0.0,
        gimbal_y_rad: 0.0,
    };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCoreActuatorCommand {
    pub engine_id: u32,
    pub ignite: u32,
    pub throttle: f64,
    pub gimbal_x_rad: f64,
    pub gimbal_y_rad: f64,
}

impl PrometheusRustCoreActuatorCommand {
    const EMPTY: Self = Self {
        engine_id: 0,
        ignite: 0,
        throttle: 0.0,
        gimbal_x_rad: 0.0,
        gimbal_y_rad: 0.0,
    };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCorePostStepInput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub diagnostics: [PrometheusRustCoreDiagnostic; SENSOR_COUNT],
    pub thrust_residual: f64,
    pub guidance_status: u32,
    pub control_saturated: u32,
    pub engine_count: u32,
    pub reserved: u32,
    pub engines: [PrometheusRustCoreActuatorRequest; MAX_ENGINES],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PrometheusRustCorePostStepOutput {
    pub abi_version: u32,
    pub struct_size: u32,
    pub faults: u32,
    pub fallback: u32,
    pub safety_limited: u32,
    pub engine_count: u32,
    pub engines: [PrometheusRustCoreActuatorCommand; MAX_ENGINES],
}

#[derive(Clone, Copy)]
struct ActuatorState {
    throttle: f64,
    gimbal_x_rad: f64,
    gimbal_y_rad: f64,
}

impl ActuatorState {
    const ZERO: Self = Self {
        throttle: 0.0,
        gimbal_x_rad: 0.0,
        gimbal_y_rad: 0.0,
    };
}

#[derive(Clone, Copy)]
struct CoreState {
    magic: u64,
    config: PrometheusRustCoreConfig,
    mode: u32,
    navigation_valid_since_ns: i64,
    control_count: u64,
    accepted_counts: [u64; SENSOR_COUNT],
    rejected_counts: [u64; SENSOR_COUNT],
    innovation_counts: [u64; SENSOR_COUNT],
    fault_counts: [u64; 5],
    faults: u32,
    fallback: u32,
    actuators: [ActuatorState; MAX_ENGINES],
}

impl CoreState {
    fn new(config: PrometheusRustCoreConfig) -> Self {
        Self {
            magic: MAGIC,
            config,
            mode: MODE_INITIALIZATION,
            navigation_valid_since_ns: -1,
            control_count: 0,
            accepted_counts: [0; SENSOR_COUNT],
            rejected_counts: [0; SENSOR_COUNT],
            innovation_counts: [0; SENSOR_COUNT],
            fault_counts: [0; 5],
            faults: 0,
            fallback: FALLBACK_NONE,
            actuators: [ActuatorState::ZERO; MAX_ENGINES],
        }
    }
}

const _: () = assert!(size_of::<CoreState>() <= size_of::<PrometheusRustCoreStorage>());
const _: () = assert!(
    core::mem::align_of::<CoreState>() <= core::mem::align_of::<PrometheusRustCoreStorage>()
);

fn header<T>(abi_version: u32, struct_size: u32) -> bool {
    abi_version == ABI_VERSION && struct_size == size_of::<T>() as u32
}

fn flag(value: u32) -> bool {
    value <= 1
}

fn finite(value: f64) -> bool {
    value.is_finite()
}

fn terminal(mode: u32) -> bool {
    mode == MODE_TOUCHDOWN || mode == MODE_FAILURE_DECLARATION
}

fn guidance_active(mode: u32) -> bool {
    mode == MODE_POWERED_DESCENT || mode == MODE_TERMINAL_DESCENT
}

fn ignition_active(mode: u32) -> bool {
    mode == MODE_IGNITION || guidance_active(mode)
}

fn fallback_for(status: u32) -> u32 {
    match status {
        GUIDANCE_SHIFTED => FALLBACK_SHIFTED,
        GUIDANCE_BRAKING | GUIDANCE_INFEASIBLE | GUIDANCE_TIMEOUT => FALLBACK_BRAKING,
        _ => FALLBACK_NONE,
    }
}

fn clamp(value: f64, minimum: f64, maximum: f64) -> f64 {
    if value < minimum {
        minimum
    } else if value > maximum {
        maximum
    } else {
        value
    }
}

fn limited(current: f64, target: f64, rate: f64, dt: f64) -> f64 {
    clamp(target, current - rate * dt, current + rate * dt)
}

fn config_valid(config: &PrometheusRustCoreConfig) -> bool {
    header::<PrometheusRustCoreConfig>(config.abi_version, config.struct_size)
        && config.control_period_ns > 0
        && config.navigation_convergence_ns >= 0
        && finite(config.terminal_descent_altitude_m)
        && finite(config.touchdown_altitude_m)
        && config.terminal_descent_altitude_m > config.touchdown_altitude_m
        && finite(config.touchdown_tolerance_m)
        && config.touchdown_tolerance_m >= 0.0
        && finite(config.terminal_vertical_speed_mps)
        && config.terminal_vertical_speed_mps > 0.0
        && config.fault_debounce_ticks > 0
        && config.engine_count > 0
        && config.engine_count as usize <= MAX_ENGINES
        && finite(config.thrust_residual_limit)
        && config.thrust_residual_limit > 0.0
        && finite(config.maximum_throttle)
        && config.maximum_throttle >= 0.0
        && config.maximum_throttle <= 1.0
        && finite(config.maximum_gimbal_rad)
        && config.maximum_gimbal_rad >= 0.0
        && finite(config.throttle_slew_per_s)
        && config.throttle_slew_per_s > 0.0
        && finite(config.gimbal_slew_radps)
        && config.gimbal_slew_radps > 0.0
        && finite(config.control_step_s)
        && config.control_step_s > 0.0
        && (config.control_step_s - config.control_period_ns as f64 * 1e-9).abs() <= 1e-12
}

unsafe fn state_mut<'a>(storage: *mut PrometheusRustCoreStorage) -> Result<&'a mut CoreState, u32> {
    if storage.is_null() {
        return Err(NULL);
    }
    let state = &mut *(storage.cast::<CoreState>());
    if state.magic != MAGIC {
        return Err(STATE);
    }
    Ok(state)
}

fn update_mode(state: &mut CoreState, input: &PrometheusRustCorePreStepInput) {
    if terminal(state.mode) {
        return;
    }
    if input.navigation_valid != 0 {
        if state.navigation_valid_since_ns < 0 {
            state.navigation_valid_since_ns = input.time_ns;
        }
    } else {
        state.navigation_valid_since_ns = -1;
    }
    let engine_count = input.engine_count as usize;
    let propulsion_lost = engine_count != 0
        && input.engines[..engine_count]
            .iter()
            .all(|engine| engine.faulted != 0);
    let imu_failed = input.imu_health == HEALTH_FAILED
        && input.imu_data_age_ns >= state.config.control_period_ns;
    if propulsion_lost
        || (imu_failed
            && state.mode != MODE_INITIALIZATION
            && state.mode != MODE_NAVIGATION_CONVERGENCE)
    {
        state.mode = MODE_FAILURE_DECLARATION;
        return;
    }
    match state.mode {
        MODE_INITIALIZATION if state.control_count > 0 => {
            state.mode = MODE_NAVIGATION_CONVERGENCE;
        }
        MODE_NAVIGATION_CONVERGENCE
            if state.navigation_valid_since_ns >= 0
                && input.time_ns - state.navigation_valid_since_ns
                    >= state.config.navigation_convergence_ns =>
        {
            state.mode = MODE_IGNITION;
        }
        MODE_IGNITION
            if input.engines[..engine_count]
                .iter()
                .any(|engine| engine.ignited != 0 && engine.faulted == 0) =>
        {
            state.mode = if input.altitude_m <= state.config.terminal_descent_altitude_m {
                MODE_TERMINAL_DESCENT
            } else {
                MODE_POWERED_DESCENT
            };
        }
        MODE_POWERED_DESCENT if input.altitude_m <= state.config.terminal_descent_altitude_m => {
            state.mode = MODE_TERMINAL_DESCENT;
        }
        MODE_TERMINAL_DESCENT
            if input.altitude_m
                <= state.config.touchdown_altitude_m + state.config.touchdown_tolerance_m
                && input.vertical_speed_mps >= -state.config.terminal_vertical_speed_mps
                && input.vertical_speed_mps <= 0.0 =>
        {
            state.mode = MODE_TOUCHDOWN;
        }
        _ => {}
    }
}

fn update_faults(state: &mut CoreState, input: &PrometheusRustCorePostStepInput) {
    let mut sensor_timeout = false;
    let mut excessive_innovation = false;
    // TODO: expose the individual counters when the diagnostics ABI has somewhere to put them
    for index in 0..SENSOR_COUNT {
        let diagnostic = input.diagnostics[index];
        sensor_timeout |= diagnostic.health == HEALTH_FAILED;
        if diagnostic.health == HEALTH_DEGRADED
            && diagnostic.rejected_count > state.rejected_counts[index]
        {
            state.innovation_counts[index] = state.innovation_counts[index]
                .wrapping_add(diagnostic.rejected_count - state.rejected_counts[index]);
        } else if diagnostic.accepted_count > state.accepted_counts[index] {
            state.innovation_counts[index] = 0;
        }
        excessive_innovation |=
            state.innovation_counts[index] >= state.config.fault_debounce_ticks as u64;
        state.accepted_counts[index] = diagnostic.accepted_count;
        state.rejected_counts[index] = diagnostic.rejected_count;
    }
    // debug_assert!(state.innovation_counts.iter().all(|count| *count < 1_000_000));
    if excessive_innovation {
        state.faults |= FAULT_EXCESSIVE_INNOVATION;
    }
    let guidance_failure = matches!(
        input.guidance_status,
        GUIDANCE_SHIFTED | GUIDANCE_BRAKING | GUIDANCE_INFEASIBLE | GUIDANCE_TIMEOUT
    );
    let conditions = [
        sensor_timeout,
        input.thrust_residual > state.config.thrust_residual_limit,
        input.control_saturated != 0,
        guidance_failure,
    ];
    let bits = [
        FAULT_SENSOR_TIMEOUT,
        FAULT_THRUST_RESIDUAL,
        FAULT_ACTUATOR_SATURATION,
        FAULT_GUIDANCE_INFEASIBLE,
    ];
    let indices = [0, 2, 3, 4];
    for index in 0..conditions.len() {
        let count = &mut state.fault_counts[indices[index]];
        *count = if conditions[index] {
            count.wrapping_add(1)
        } else {
            0
        };
        if *count >= state.config.fault_debounce_ticks as u64 {
            state.faults |= bits[index];
        }
    }
}

fn pre_input_valid(state: &CoreState, input: &PrometheusRustCorePreStepInput) -> bool {
    header::<PrometheusRustCorePreStepInput>(input.abi_version, input.struct_size)
        && input.time_ns >= 0
        && finite(input.altitude_m)
        && finite(input.vertical_speed_mps)
        && input.imu_health <= HEALTH_FAILED
        && flag(input.navigation_valid)
        && input.engine_count <= state.config.engine_count
        && input.engines[..input.engine_count as usize]
            .iter()
            .all(|engine| flag(engine.ignited) && flag(engine.faulted))
}

fn post_input_valid(state: &CoreState, input: &PrometheusRustCorePostStepInput) -> bool {
    header::<PrometheusRustCorePostStepInput>(input.abi_version, input.struct_size)
        && finite(input.thrust_residual)
        && input.thrust_residual >= 0.0
        && input.guidance_status <= GUIDANCE_TIMEOUT
        && flag(input.control_saturated)
        && input.engine_count == state.config.engine_count
        && input
            .diagnostics
            .iter()
            .all(|diagnostic| diagnostic.health <= HEALTH_FAILED)
        && input.engines[..input.engine_count as usize]
            .iter()
            .enumerate()
            .all(|(index, engine)| {
                engine.engine_id == index as u32
                    && flag(engine.ignite)
                    && finite(engine.throttle)
                    && finite(engine.gimbal_x_rad)
                    && finite(engine.gimbal_y_rad)
            })
}

#[no_mangle]
pub extern "C" fn prometheus_rust_core_abi_version() -> u32 {
    ABI_VERSION
}

#[no_mangle]
/// # Safety
/// The pointers must reference writable storage and a readable configuration.
pub unsafe extern "C" fn prometheus_rust_core_init(
    storage: *mut PrometheusRustCoreStorage,
    config: *const PrometheusRustCoreConfig,
) -> u32 {
    if storage.is_null() || config.is_null() {
        return NULL;
    }
    let config = &*config;
    if config.abi_version != ABI_VERSION
        || config.struct_size != size_of::<PrometheusRustCoreConfig>() as u32
    {
        return ABI;
    }
    if !config_valid(config) {
        return CONFIG;
    }
    ptr::write(storage.cast::<CoreState>(), CoreState::new(*config));
    OK
}

#[no_mangle]
/// # Safety
/// The pointers must reference initialized storage and valid input and output records.
pub unsafe extern "C" fn prometheus_rust_core_pre_step(
    storage: *mut PrometheusRustCoreStorage,
    input: *const PrometheusRustCorePreStepInput,
    output: *mut PrometheusRustCorePreStepOutput,
) -> u32 {
    if input.is_null() || output.is_null() {
        return NULL;
    }
    let state = match state_mut(storage) {
        Ok(value) => value,
        Err(error) => return error,
    };
    let input = &*input;
    if input.abi_version != ABI_VERSION
        || input.struct_size != size_of::<PrometheusRustCorePreStepInput>() as u32
    {
        return ABI;
    }
    if !pre_input_valid(state, input) {
        return INPUT;
    }
    let mut next = *state;
    update_mode(&mut next, input);
    let result = PrometheusRustCorePreStepOutput {
        abi_version: ABI_VERSION,
        struct_size: size_of::<PrometheusRustCorePreStepOutput>() as u32,
        mode: next.mode,
        guidance_active: guidance_active(next.mode) as u32,
        ignite: ignition_active(next.mode) as u32,
        reserved: 0,
    };
    *state = next;
    ptr::write(output, result);
    OK
}

#[no_mangle]
/// # Safety
/// The pointers must reference initialized storage and valid input and output records.
pub unsafe extern "C" fn prometheus_rust_core_guidance(
    storage: *mut PrometheusRustCoreStorage,
    input: *const PrometheusRustCoreGuidanceInput,
    output: *mut PrometheusRustCoreGuidanceOutput,
) -> u32 {
    if input.is_null() || output.is_null() {
        return NULL;
    }
    let state = match state_mut(storage) {
        Ok(value) => value,
        Err(error) => return error,
    };
    let input = &*input;
    if !header::<PrometheusRustCoreGuidanceInput>(input.abi_version, input.struct_size) {
        return ABI;
    }
    if input.guidance_status > GUIDANCE_TIMEOUT || !flag(input.desired_thrust_available) {
        return INPUT;
    }
    state.fallback = fallback_for(input.guidance_status);
    ptr::write(
        output,
        PrometheusRustCoreGuidanceOutput {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCoreGuidanceOutput>() as u32,
            fallback: state.fallback,
            use_hover: (input.desired_thrust_available == 0) as u32,
        },
    );
    OK
}

#[no_mangle]
/// # Safety
/// The pointers must reference initialized storage and valid input and output records.
pub unsafe extern "C" fn prometheus_rust_core_post_step(
    storage: *mut PrometheusRustCoreStorage,
    input: *const PrometheusRustCorePostStepInput,
    output: *mut PrometheusRustCorePostStepOutput,
) -> u32 {
    if input.is_null() || output.is_null() {
        return NULL;
    }
    let state = match state_mut(storage) {
        Ok(value) => value,
        Err(error) => return error,
    };
    let input = &*input;
    if input.abi_version != ABI_VERSION
        || input.struct_size != size_of::<PrometheusRustCorePostStepInput>() as u32
    {
        return ABI;
    }
    if !post_input_valid(state, input) {
        return INPUT;
    }
    let mut next = *state;
    next.fallback = fallback_for(input.guidance_status);
    let mut engines = [PrometheusRustCoreActuatorCommand::EMPTY; MAX_ENGINES];
    let mut safety_limited = false;
    for (index, command) in engines
        .iter_mut()
        .enumerate()
        .take(input.engine_count as usize)
    {
        let request = input.engines[index];
        let bounded_throttle = clamp(request.throttle, 0.0, next.config.maximum_throttle);
        let bounded_gimbal_x = clamp(
            request.gimbal_x_rad,
            -next.config.maximum_gimbal_rad,
            next.config.maximum_gimbal_rad,
        );
        let bounded_gimbal_y = clamp(
            request.gimbal_y_rad,
            -next.config.maximum_gimbal_rad,
            next.config.maximum_gimbal_rad,
        );
        let previous = next.actuators[index];
        let throttle = limited(
            previous.throttle,
            bounded_throttle,
            next.config.throttle_slew_per_s,
            next.config.control_step_s,
        );
        let gimbal_x_rad = limited(
            previous.gimbal_x_rad,
            bounded_gimbal_x,
            next.config.gimbal_slew_radps,
            next.config.control_step_s,
        );
        let gimbal_y_rad = limited(
            previous.gimbal_y_rad,
            bounded_gimbal_y,
            next.config.gimbal_slew_radps,
            next.config.control_step_s,
        );
        let ignite = request.ignite != 0 && ignition_active(next.mode);
        safety_limited |= throttle != request.throttle
            || gimbal_x_rad != request.gimbal_x_rad
            || gimbal_y_rad != request.gimbal_y_rad
            || ignite != (request.ignite != 0);
        next.actuators[index] = ActuatorState {
            throttle,
            gimbal_x_rad,
            gimbal_y_rad,
        };
        *command = PrometheusRustCoreActuatorCommand {
            engine_id: request.engine_id,
            ignite: ignite as u32,
            throttle,
            gimbal_x_rad,
            gimbal_y_rad,
        };
    }
    let mut fault_input = *input;
    fault_input.control_saturated = (input.control_saturated != 0 || safety_limited) as u32;
    update_faults(&mut next, &fault_input);
    next.control_count = next.control_count.wrapping_add(1);
    let result = PrometheusRustCorePostStepOutput {
        abi_version: ABI_VERSION,
        struct_size: size_of::<PrometheusRustCorePostStepOutput>() as u32,
        faults: next.faults,
        fallback: next.fallback,
        safety_limited: safety_limited as u32,
        engine_count: input.engine_count,
        engines,
    };
    *state = next;
    ptr::write(output, result);
    OK
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> PrometheusRustCoreConfig {
        PrometheusRustCoreConfig {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCoreConfig>() as u32,
            control_period_ns: 5_000_000,
            navigation_convergence_ns: 10_000_000,
            terminal_descent_altitude_m: 20.0,
            touchdown_altitude_m: 0.0,
            touchdown_tolerance_m: 0.15,
            terminal_vertical_speed_mps: 2.0,
            fault_debounce_ticks: 3,
            engine_count: 1,
            thrust_residual_limit: 0.2,
            maximum_throttle: 1.0,
            maximum_gimbal_rad: 0.2,
            throttle_slew_per_s: 1.0,
            gimbal_slew_radps: 0.5,
            control_step_s: 0.005,
        }
    }

    fn storage(config: PrometheusRustCoreConfig) -> PrometheusRustCoreStorage {
        let mut result = PrometheusRustCoreStorage {
            words: [0; STORAGE_WORDS],
        };
        assert_eq!(
            unsafe { prometheus_rust_core_init(&mut result, &config) },
            OK
        );
        result
    }

    fn pre(
        storage: &mut PrometheusRustCoreStorage,
        time_ns: i64,
        valid: bool,
        altitude: f64,
        vertical_speed: f64,
        ignited: bool,
        faulted: bool,
    ) -> PrometheusRustCorePreStepOutput {
        let mut engines = [PrometheusRustCoreEngineFeedback::EMPTY; MAX_ENGINES];
        engines[0] = PrometheusRustCoreEngineFeedback {
            ignited: ignited as u32,
            faulted: faulted as u32,
        };
        let input = PrometheusRustCorePreStepInput {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCorePreStepInput>() as u32,
            time_ns,
            altitude_m: altitude,
            vertical_speed_mps: vertical_speed,
            imu_data_age_ns: 0,
            imu_health: 1,
            navigation_valid: valid as u32,
            engine_count: 1,
            reserved: 0,
            engines,
        };
        let mut output = PrometheusRustCorePreStepOutput {
            abi_version: 0,
            struct_size: 0,
            mode: 0,
            guidance_active: 0,
            ignite: 0,
            reserved: 0,
        };
        assert_eq!(
            unsafe { prometheus_rust_core_pre_step(storage, &input, &mut output) },
            OK
        );
        output
    }

    fn post(
        storage: &mut PrometheusRustCoreStorage,
        diagnostics: [PrometheusRustCoreDiagnostic; SENSOR_COUNT],
        residual: f64,
        status: u32,
        saturated: bool,
        throttle: f64,
        gimbal: f64,
    ) -> PrometheusRustCorePostStepOutput {
        let mut engines = [PrometheusRustCoreActuatorRequest::EMPTY; MAX_ENGINES];
        engines[0] = PrometheusRustCoreActuatorRequest {
            engine_id: 0,
            ignite: 1,
            throttle,
            gimbal_x_rad: gimbal,
            gimbal_y_rad: -gimbal,
        };
        let input = PrometheusRustCorePostStepInput {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCorePostStepInput>() as u32,
            diagnostics,
            thrust_residual: residual,
            guidance_status: status,
            control_saturated: saturated as u32,
            engine_count: 1,
            reserved: 0,
            engines,
        };
        let mut output = PrometheusRustCorePostStepOutput {
            abi_version: 0,
            struct_size: 0,
            faults: 0,
            fallback: 0,
            safety_limited: 0,
            engine_count: 0,
            engines: [PrometheusRustCoreActuatorCommand::EMPTY; MAX_ENGINES],
        };
        assert_eq!(
            unsafe { prometheus_rust_core_post_step(storage, &input, &mut output) },
            OK
        );
        output
    }

    fn tick(storage: &mut PrometheusRustCoreStorage, time_ns: i64, valid: bool) -> u32 {
        let mode = pre(storage, time_ns, valid, 100.0, -0.5, false, false).mode;
        post(
            storage,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            0.0,
            0.0,
        );
        mode
    }

    #[test]
    fn traverses_and_latches_modes() {
        let mut value = config();
        value.navigation_convergence_ns = 0;
        let mut core = storage(value);
        assert_eq!(tick(&mut core, 0, true), MODE_INITIALIZATION);
        assert_eq!(
            tick(&mut core, 5_000_000, true),
            MODE_NAVIGATION_CONVERGENCE
        );
        assert_eq!(tick(&mut core, 10_000_000, true), MODE_IGNITION);
        assert_eq!(
            pre(&mut core, 15_000_000, true, 100.0, -0.5, true, false).mode,
            MODE_POWERED_DESCENT
        );
        post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            0.0,
            0.0,
        );
        assert_eq!(
            pre(&mut core, 20_000_000, true, 20.0, -0.5, true, false).mode,
            MODE_TERMINAL_DESCENT
        );
        post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            0.0,
            0.0,
        );
        assert_eq!(
            pre(&mut core, 25_000_000, true, 0.15, -2.0, true, false).mode,
            MODE_TOUCHDOWN
        );
        assert_eq!(
            pre(&mut core, 30_000_000, true, 100.0, -0.5, false, true).mode,
            MODE_TOUCHDOWN
        );
    }

    #[test]
    fn resets_navigation_convergence() {
        let mut core = storage(config());
        assert_eq!(tick(&mut core, 0, true), MODE_INITIALIZATION);
        assert_eq!(
            tick(&mut core, 5_000_000, false),
            MODE_NAVIGATION_CONVERGENCE
        );
        assert_eq!(
            tick(&mut core, 10_000_000, true),
            MODE_NAVIGATION_CONVERGENCE
        );
        assert_eq!(
            tick(&mut core, 15_000_000, true),
            MODE_NAVIGATION_CONVERGENCE
        );
        assert_eq!(tick(&mut core, 20_000_000, true), MODE_IGNITION);
    }

    #[test]
    fn latches_propulsion_and_imu_failures() {
        let mut core = storage(config());
        assert_eq!(
            pre(&mut core, 0, true, 100.0, -0.5, false, true).mode,
            MODE_FAILURE_DECLARATION
        );
        assert_eq!(
            pre(&mut core, 5_000_000, true, 100.0, -0.5, false, false).mode,
            MODE_FAILURE_DECLARATION
        );

        let mut value = config();
        value.navigation_convergence_ns = 0;
        let mut imu = storage(value);
        tick(&mut imu, 0, true);
        tick(&mut imu, 5_000_000, true);
        tick(&mut imu, 10_000_000, true);
        let mut engines = [PrometheusRustCoreEngineFeedback::EMPTY; MAX_ENGINES];
        engines[0].ignited = 1;
        let input = PrometheusRustCorePreStepInput {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCorePreStepInput>() as u32,
            time_ns: 15_000_000,
            altitude_m: 100.0,
            vertical_speed_mps: -0.5,
            imu_data_age_ns: 5_000_000,
            imu_health: HEALTH_FAILED,
            navigation_valid: 1,
            engine_count: 1,
            reserved: 0,
            engines,
        };
        let mut output = PrometheusRustCorePreStepOutput {
            abi_version: 0,
            struct_size: 0,
            mode: 0,
            guidance_active: 0,
            ignite: 0,
            reserved: 0,
        };
        assert_eq!(
            unsafe { prometheus_rust_core_pre_step(&mut imu, &input, &mut output) },
            OK
        );
        assert_eq!(output.mode, MODE_FAILURE_DECLARATION);
    }

    #[test]
    fn debounces_and_latches_faults() {
        let mut core = storage(config());
        let mut diagnostics = [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT];
        diagnostics[1].health = HEALTH_FAILED;
        for index in 0..2 {
            let output = post(
                &mut core,
                diagnostics,
                1.0,
                GUIDANCE_TIMEOUT,
                true,
                0.0,
                0.0,
            );
            assert_eq!(output.faults, 0, "tick {index}");
        }
        let output = post(
            &mut core,
            diagnostics,
            1.0,
            GUIDANCE_TIMEOUT,
            true,
            0.0,
            0.0,
        );
        assert_eq!(
            output.faults,
            FAULT_SENSOR_TIMEOUT
                | FAULT_THRUST_RESIDUAL
                | FAULT_ACTUATOR_SATURATION
                | FAULT_GUIDANCE_INFEASIBLE
        );
        let output = post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            0.0,
            0.0,
        );
        assert_ne!(output.faults & FAULT_SENSOR_TIMEOUT, 0);
    }

    #[test]
    fn counts_innovation_events() {
        let mut core = storage(config());
        let mut diagnostics = [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT];
        diagnostics[2].health = HEALTH_DEGRADED;
        for rejected in 1..=2 {
            diagnostics[2].rejected_count = rejected;
            assert_eq!(
                post(&mut core, diagnostics, 0.0, 0, false, 0.0, 0.0).faults
                    & FAULT_EXCESSIVE_INNOVATION,
                0
            );
        }
        diagnostics[2].accepted_count = 1;
        post(&mut core, diagnostics, 0.0, 0, false, 0.0, 0.0);
        for rejected in 3..=5 {
            diagnostics[2].rejected_count = rejected;
        }
        let output = post(&mut core, diagnostics, 0.0, 0, false, 0.0, 0.0);
        assert_ne!(output.faults & FAULT_EXCESSIVE_INNOVATION, 0);
    }

    #[test]
    fn selects_guidance_fallbacks() {
        let mut core = storage(config());
        for (status, expected) in [
            (0, FALLBACK_NONE),
            (1, FALLBACK_NONE),
            (GUIDANCE_SHIFTED, FALLBACK_SHIFTED),
            (GUIDANCE_BRAKING, FALLBACK_BRAKING),
            (GUIDANCE_INFEASIBLE, FALLBACK_BRAKING),
            (GUIDANCE_TIMEOUT, FALLBACK_BRAKING),
        ] {
            let input = PrometheusRustCoreGuidanceInput {
                abi_version: ABI_VERSION,
                struct_size: size_of::<PrometheusRustCoreGuidanceInput>() as u32,
                guidance_status: status,
                desired_thrust_available: 1,
            };
            let mut output = PrometheusRustCoreGuidanceOutput {
                abi_version: 0,
                struct_size: 0,
                fallback: 0,
                use_hover: 0,
            };
            assert_eq!(
                unsafe { prometheus_rust_core_guidance(&mut core, &input, &mut output) },
                OK
            );
            assert_eq!(output.fallback, expected);
        }
    }

    #[test]
    fn bounds_and_slew_limits_actuators() {
        let mut core = storage(config());
        let output = post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            2.0,
            1.0,
        );
        assert_eq!(output.safety_limited, 1);
        assert_eq!(output.engines[0].ignite, 0);
        assert_eq!(output.engines[0].throttle, 0.005);
        assert_eq!(output.engines[0].gimbal_x_rad, 0.0025);
        assert_eq!(output.engines[0].gimbal_y_rad, -0.0025);
        post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            2.0,
            1.0,
        );
        let output = post(
            &mut core,
            [PrometheusRustCoreDiagnostic::EMPTY; SENSOR_COUNT],
            0.0,
            0,
            false,
            2.0,
            1.0,
        );
        assert_ne!(output.faults & FAULT_ACTUATOR_SATURATION, 0);
    }

    #[test]
    fn rejects_bad_abi_without_initializing() {
        let mut value = config();
        value.abi_version += 1;
        let mut core = PrometheusRustCoreStorage {
            words: [0; STORAGE_WORDS],
        };
        assert_eq!(unsafe { prometheus_rust_core_init(&mut core, &value) }, ABI);
        let input = PrometheusRustCorePreStepInput {
            abi_version: ABI_VERSION,
            struct_size: size_of::<PrometheusRustCorePreStepInput>() as u32,
            time_ns: 0,
            altitude_m: 1.0,
            vertical_speed_mps: 0.0,
            imu_data_age_ns: 0,
            imu_health: 0,
            navigation_valid: 0,
            engine_count: 0,
            reserved: 0,
            engines: [PrometheusRustCoreEngineFeedback::EMPTY; MAX_ENGINES],
        };
        let mut output = PrometheusRustCorePreStepOutput {
            abi_version: 0,
            struct_size: 0,
            mode: 0,
            guidance_active: 0,
            ignite: 0,
            reserved: 0,
        };
        assert_eq!(
            unsafe { prometheus_rust_core_pre_step(&mut core, &input, &mut output) },
            STATE
        );
    }
}
