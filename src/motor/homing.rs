//! Homing execution for stepper motors with physical switches.
//!
//! This module provides the homing executor that coordinates motor movement
//! with switch readings to find the home position.

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

use crate::config::units::Degrees;
use crate::config::{HomingConfig, HomingDirection, HomingPhase, HomingStrategy};
use crate::config::{MechanicalConstraints, SwitchConfig};
use crate::error::{HomingError, MotorError, Result};
use crate::motion::{Direction, MotionProfile};

/// Switch inputs for homing.
///
/// This struct holds references to the physical switch input pins
/// used during homing operations.
pub struct HomingSwitches<'a, HOME, MIN, MAX>
where
    HOME: InputPin,
    MIN: InputPin,
    MAX: InputPin,
{
    /// Home switch input pin.
    pub home: Option<&'a mut HOME>,
    /// Home switch configuration.
    pub home_config: Option<SwitchConfig>,
    /// Minimum limit switch input pin.
    pub limit_min: Option<&'a mut MIN>,
    /// Minimum limit switch configuration.
    pub limit_min_config: Option<SwitchConfig>,
    /// Maximum limit switch input pin.
    pub limit_max: Option<&'a mut MAX>,
    /// Maximum limit switch configuration.
    pub limit_max_config: Option<SwitchConfig>,
}

impl<'a, HOME, MIN, MAX> HomingSwitches<'a, HOME, MIN, MAX>
where
    HOME: InputPin,
    MIN: InputPin,
    MAX: InputPin,
{
    /// Create a new switch set with all switches explicitly specified.
    pub fn new(
        home: Option<&'a mut HOME>,
        home_config: Option<SwitchConfig>,
        limit_min: Option<&'a mut MIN>,
        limit_min_config: Option<SwitchConfig>,
        limit_max: Option<&'a mut MAX>,
        limit_max_config: Option<SwitchConfig>,
    ) -> Self {
        Self {
            home,
            home_config,
            limit_min,
            limit_min_config,
            limit_max,
            limit_max_config,
        }
    }

    /// Check if home switch is triggered.
    pub fn is_home_triggered(&mut self) -> core::result::Result<bool, MotorError> {
        match (&mut self.home, &self.home_config) {
            (Some(pin), Some(config)) => {
                let state = pin.is_high().map_err(|_| MotorError::SwitchReadError)?;
                Ok(config.is_active(state))
            }
            _ => Ok(false),
        }
    }

    /// Check if minimum limit switch is triggered.
    pub fn is_min_limit_triggered(&mut self) -> core::result::Result<bool, MotorError> {
        match (&mut self.limit_min, &self.limit_min_config) {
            (Some(pin), Some(config)) => {
                let state = pin.is_high().map_err(|_| MotorError::SwitchReadError)?;
                Ok(config.is_active(state))
            }
            _ => Ok(false),
        }
    }

    /// Check if maximum limit switch is triggered.
    pub fn is_max_limit_triggered(&mut self) -> core::result::Result<bool, MotorError> {
        match (&mut self.limit_max, &self.limit_max_config) {
            (Some(pin), Some(config)) => {
                let state = pin.is_high().map_err(|_| MotorError::SwitchReadError)?;
                Ok(config.is_active(state))
            }
            _ => Ok(false),
        }
    }

    /// Check if any limit switch in the direction of travel is triggered.
    pub fn is_limit_triggered_in_direction(
        &mut self,
        direction: HomingDirection,
    ) -> core::result::Result<bool, MotorError> {
        match direction {
            HomingDirection::ToMin => self.is_min_limit_triggered(),
            HomingDirection::ToMax => self.is_max_limit_triggered(),
        }
    }
}

/// Delay before the first step pulse of a new homing phase, in nanoseconds.
///
/// When a phase ends (switch trigger or planned end), step pulses stop and
/// the rotor brakes into the frozen stator field. This delay lets the
/// mechanical ringing die out before the next phase starts from rest, so
/// direction is never reversed while the rotor is still spinning.
pub const SETTLE_DELAY_NS: u32 = 10_000_000;

/// Homing executor state machine.
///
/// Manages the homing sequence through various phases:
/// 1. Fast approach towards switch
/// 2. Backoff after triggering
/// 3. Slow approach for precision
/// 4. Move to final offset position
///
/// Every phase follows a rest-to-rest trapezoidal velocity profile built
/// from the mechanical constraints' acceleration limit. Direction reversals
/// never happen at speed: when the home switch triggers, step pulses are cut
/// immediately and the pulse loop waits [`SETTLE_DELAY_NS`] before starting
/// the reversed phase from rest. This prevents the rotor from losing steps
/// on instantaneous reversals, which would leave the flag on the sensor and
/// fail the slow re-approach.
pub struct HomingExecutor {
    /// Homing configuration.
    config: HomingConfig,
    /// Current homing phase.
    phase: HomingPhase,
    /// Current step count within current phase.
    steps_in_phase: i64,
    /// Maximum steps for current phase.
    max_steps_in_phase: i64,
    /// Total steps taken during homing.
    total_steps: i64,
    /// Steps per degree for conversions.
    steps_per_degree: f32,
    /// Rest-to-rest velocity profile for the current phase.
    profile: MotionProfile,
    /// Acceleration used to build phase profiles (steps/sec²).
    accel_steps_per_sec2: f32,
    /// Fast-phase cruise velocity (steps/sec).
    fast_velocity_steps_per_sec: f32,
    /// Slow-phase cruise velocity (steps/sec).
    slow_velocity_steps_per_sec: f32,
    /// Current direction.
    direction: Direction,
    /// A phase transition cut pulses or reversed direction; the pulse loop
    /// must let the rotor settle before the first pulse of the new phase.
    settle_pending: bool,
}

impl HomingExecutor {
    /// Create a new homing executor.
    pub fn new(config: HomingConfig, constraints: &MechanicalConstraints) -> Self {
        let steps_per_degree = constraints.steps_per_degree;

        // Cruise velocities in steps/sec, with fallbacks for invalid config.
        let fast_velocity_steps_per_sec = {
            let v = config.fast_velocity.0 * steps_per_degree;
            if v > 0.0 {
                v
            } else {
                10_000.0
            }
        };
        let slow_velocity_steps_per_sec = {
            let v = config.slow_velocity.0 * steps_per_degree;
            if v > 0.0 {
                v
            } else {
                1_000.0
            }
        };

        // Ramp every phase with the configured mechanical acceleration. If
        // the constraint is unusable, fall back to a quarter-second ramp to
        // the fast velocity so homing still starts from rest.
        let accel_steps_per_sec2 = {
            let a = constraints.max_acceleration_steps_per_sec2;
            if a.is_finite() && a > 0.0 {
                a
            } else {
                (fast_velocity_steps_per_sec * 4.0).max(1.0)
            }
        };

        // Calculate max steps for fast approach
        let max_travel_steps = (config.max_travel.0 * steps_per_degree) as i64;

        // Initial direction based on config
        let direction = match config.direction {
            HomingDirection::ToMin => Direction::CounterClockwise,
            HomingDirection::ToMax => Direction::Clockwise,
        };

        let profile = MotionProfile::symmetric_trapezoidal(
            max_travel_steps,
            fast_velocity_steps_per_sec,
            accel_steps_per_sec2,
        );

        Self {
            config,
            phase: HomingPhase::FastApproach,
            steps_in_phase: 0,
            max_steps_in_phase: max_travel_steps,
            total_steps: 0,
            steps_per_degree,
            profile,
            accel_steps_per_sec2,
            fast_velocity_steps_per_sec,
            slow_velocity_steps_per_sec,
            direction,
            settle_pending: false,
        }
    }

    /// Get the current homing phase.
    #[inline]
    pub fn phase(&self) -> HomingPhase {
        self.phase
    }

    /// Check if homing is complete.
    #[inline]
    pub fn is_complete(&self) -> bool {
        matches!(self.phase, HomingPhase::Complete | HomingPhase::Failed)
    }

    /// Get current direction.
    #[inline]
    pub fn direction(&self) -> Direction {
        self.direction
    }

    /// Get current step interval in nanoseconds.
    ///
    /// Follows the current phase's velocity profile: long intervals at the
    /// start (from rest), shortening towards the cruise interval, then
    /// lengthening again while decelerating into a planned phase end.
    #[inline]
    pub fn current_interval_ns(&self) -> u32 {
        debug_assert!(self.steps_in_phase >= 0);
        debug_assert!((self.steps_in_phase as u32) < self.profile.total_steps);
        self.profile.interval_at(self.steps_in_phase as u32)
    }

    /// Take the pending settle delay after a phase transition, in nanoseconds.
    ///
    /// Returns [`SETTLE_DELAY_NS`] once after each transition that cuts step
    /// pulses or reverses direction, and `0` afterwards. The pulse loop must
    /// wait this long (without pulsing) before the first step of the new
    /// phase so the rotor can ring down after the previous phase.
    pub fn take_settle_delay_ns(&mut self) -> u32 {
        if self.settle_pending {
            self.settle_pending = false;
            SETTLE_DELAY_NS
        } else {
            0
        }
    }

    /// Get total steps taken during homing.
    #[inline]
    pub fn total_steps(&self) -> i64 {
        self.total_steps
    }

    /// Get the homing configuration.
    #[inline]
    pub fn config(&self) -> &HomingConfig {
        &self.config
    }

    /// Process a step and update state.
    ///
    /// Returns `true` if homing should continue stepping,
    /// `false` if the current phase is complete or homing failed.
    pub fn step(&mut self) -> bool {
        if self.is_complete() {
            return false;
        }

        self.steps_in_phase += 1;
        self.total_steps += self.direction.sign();

        // Check if we've exceeded max steps for this phase
        if self.steps_in_phase >= self.max_steps_in_phase {
            match self.phase {
                HomingPhase::FastApproach => {
                    // Switch not found - fail
                    self.phase = HomingPhase::Failed;
                    return false;
                }
                HomingPhase::Backoff => {
                    // Backoff complete, start slow approach
                    self.transition_to_slow_approach();
                }
                HomingPhase::SlowApproach => {
                    // Switch not found during slow approach - fail
                    self.phase = HomingPhase::Failed;
                    return false;
                }
                HomingPhase::MovingToOffset => {
                    // Offset move complete
                    self.phase = HomingPhase::Complete;
                    return false;
                }
                _ => {}
            }
        }

        true
    }

    /// Notify executor that home switch was triggered.
    ///
    /// Call this when the home switch state changes to active.
    pub fn on_home_switch_triggered(&mut self) {
        match self.phase {
            HomingPhase::FastApproach => {
                self.transition_to_backoff();
            }
            HomingPhase::SlowApproach => {
                // Found home position with precision
                self.transition_to_offset_move();
            }
            _ => {}
        }
    }

    /// Notify executor that home switch was released.
    ///
    /// Call this when the home switch state changes to inactive during backoff.
    pub fn on_home_switch_released(&mut self) {
        if self.phase == HomingPhase::Backoff {
            // Continue backing off to ensure we're fully clear
        }
    }

    /// Notify that an unexpected limit was hit.
    pub fn on_unexpected_limit(&mut self) {
        self.phase = HomingPhase::Failed;
    }

    fn transition_to_backoff(&mut self) {
        self.phase = HomingPhase::Backoff;
        self.steps_in_phase = 0;

        // Reverse direction for backoff
        self.direction = self.direction.opposite();

        // Calculate backoff steps
        self.max_steps_in_phase = (self.config.backoff_distance.0 * self.steps_per_degree) as i64;

        // Rest-to-rest profile: the rotor is at rest after the settle delay
        // and must be at rest again before the next reversal.
        self.profile = MotionProfile::symmetric_trapezoidal(
            self.max_steps_in_phase,
            self.fast_velocity_steps_per_sec,
            self.accel_steps_per_sec2,
        );
        self.settle_pending = true;
    }

    fn transition_to_slow_approach(&mut self) {
        self.phase = HomingPhase::SlowApproach;
        self.steps_in_phase = 0;

        // Reverse direction back towards switch
        self.direction = self.direction.opposite();

        // Max steps is backoff distance + margin
        self.max_steps_in_phase =
            ((self.config.backoff_distance.0 + 10.0) * self.steps_per_degree) as i64;

        // Rest-to-rest profile for precision approach.
        self.profile = MotionProfile::symmetric_trapezoidal(
            self.max_steps_in_phase,
            self.slow_velocity_steps_per_sec,
            self.accel_steps_per_sec2,
        );
        self.settle_pending = true;
    }

    fn transition_to_offset_move(&mut self) {
        if self.config.home_offset.0.abs() < 0.001 {
            // No offset needed, we're done
            self.phase = HomingPhase::Complete;
            return;
        }

        self.phase = HomingPhase::MovingToOffset;
        self.steps_in_phase = 0;

        // Direction based on offset sign
        self.direction = if self.config.home_offset.0 > 0.0 {
            Direction::Clockwise
        } else {
            Direction::CounterClockwise
        };

        // Calculate offset steps
        self.max_steps_in_phase = (self.config.home_offset.0.abs() * self.steps_per_degree) as i64;

        // Rest-to-rest profile for the offset move.
        self.profile = MotionProfile::symmetric_trapezoidal(
            self.max_steps_in_phase,
            self.slow_velocity_steps_per_sec,
            self.accel_steps_per_sec2,
        );
        self.settle_pending = true;
    }

    /// Get the home position to set after successful homing.
    pub fn home_position(&self) -> Degrees {
        self.config.home_position
    }
}

/// Perform blocking homing sequence.
///
/// This function executes a complete homing sequence synchronously,
/// blocking until homing is complete or fails.
///
/// Each phase ramps from rest towards its cruise velocity and decelerates
/// back to rest at planned phase ends. On a switch trigger, pulses are cut
/// and direction is only reversed after the rotor settles, so the motor
/// never reverses at speed.
///
/// # Type Parameters
///
/// - `STEP`: Step pin type
/// - `DIR`: Direction pin type
/// - `DELAY`: Delay provider type
/// - `HOME`: Home switch pin type
/// - `MIN`: Min limit switch pin type (can be same as HOME if not used)
/// - `MAX`: Max limit switch pin type (can be same as HOME if not used)
///
/// # Arguments
///
/// - `step_pin`: Mutable reference to step output pin
/// - `dir_pin`: Mutable reference to direction output pin
/// - `delay`: Mutable reference to delay provider
/// - `switches`: Switch inputs for homing
/// - `config`: Homing configuration
/// - `constraints`: Mechanical constraints
/// - `invert_direction`: Whether direction is inverted
///
/// # Returns
///
/// The number of steps taken during homing, or an error.
pub fn execute_homing_blocking<STEP, DIR, DELAY, HOME, MIN, MAX>(
    step_pin: &mut STEP,
    dir_pin: &mut DIR,
    delay: &mut DELAY,
    switches: &mut HomingSwitches<'_, HOME, MIN, MAX>,
    config: HomingConfig,
    constraints: &MechanicalConstraints,
    invert_direction: bool,
) -> Result<i64>
where
    STEP: OutputPin,
    DIR: OutputPin,
    DELAY: DelayNs,
    HOME: InputPin,
    MIN: InputPin,
    MAX: InputPin,
{
    // Verify we have a home switch for strategies that require it
    match config.strategy {
        HomingStrategy::HomeSwitch | HomingStrategy::HomeSwitchFast => {
            if switches.home.is_none() {
                return Err(HomingError::NoHomeSwitchConfigured.into());
            }
        }
        HomingStrategy::MinLimitOffset => {
            if switches.limit_min.is_none() && switches.home.is_none() {
                return Err(HomingError::NoHomeSwitchConfigured.into());
            }
        }
        HomingStrategy::MaxLimitOffset => {
            if switches.limit_max.is_none() && switches.home.is_none() {
                return Err(HomingError::NoHomeSwitchConfigured.into());
            }
        }
        _ => {}
    }

    let mut executor = HomingExecutor::new(config, constraints);

    // Set initial direction
    set_direction(dir_pin, executor.direction(), invert_direction)?;

    // Check if we're already on the switch
    let already_on_switch = switches.is_home_triggered()?;
    if already_on_switch {
        // Back off first
        executor.on_home_switch_triggered();
        // Immediately transition to backoff since we're starting on switch
        set_direction(dir_pin, executor.direction(), invert_direction)?;
    }

    let mut prev_switch_state = already_on_switch;

    while !executor.is_complete() {
        // Check switches
        let home_triggered = switches.is_home_triggered()?;

        // Detect switch transitions
        if home_triggered && !prev_switch_state {
            executor.on_home_switch_triggered();
            // Direction may have changed
            set_direction(dir_pin, executor.direction(), invert_direction)?;
        } else if !home_triggered && prev_switch_state {
            executor.on_home_switch_released();
        }

        prev_switch_state = home_triggered;

        // Check for unexpected limits
        let limit_triggered =
            switches.is_limit_triggered_in_direction(executor.config().direction)?;
        if limit_triggered && executor.phase() == HomingPhase::FastApproach {
            executor.on_unexpected_limit();
            return Err(HomingError::UnexpectedLimitTriggered.into());
        }

        if executor.is_complete() {
            break;
        }

        // Let the rotor ring down after a trigger/reversal before the first
        // pulse of the new phase; no pulses are emitted while settling.
        let settle_ns = executor.take_settle_delay_ns();
        if settle_ns > 0 {
            delay.delay_ns(settle_ns);
        }

        // Generate step pulse
        step_pin.set_high().map_err(|_| MotorError::PinError)?;
        delay.delay_us(2);
        step_pin.set_low().map_err(|_| MotorError::PinError)?;

        // Advance executor
        let direction_before = executor.direction();
        let keep_stepping = executor.step();

        // Direction can change while step() still returns true
        // (Backoff -> SlowApproach), so update DIR immediately.
        if executor.direction() != direction_before {
            set_direction(dir_pin, executor.direction(), invert_direction)?;
        }

        if !keep_stepping {
            if executor.phase() == HomingPhase::Failed {
                return Err(HomingError::SwitchNotFound {
                    distance_traveled: executor.total_steps() as f32 / constraints.steps_per_degree,
                    max_travel: executor.config().max_travel.0,
                }
                .into());
            }
            // Phase changed, update direction if needed
            set_direction(dir_pin, executor.direction(), invert_direction)?;
        }

        if executor.is_complete() {
            break;
        }

        // Delay until next step
        let delay_ns = executor.current_interval_ns().saturating_sub(2000);
        if delay_ns > 0 {
            delay.delay_ns(delay_ns);
        }
    }

    if executor.phase() == HomingPhase::Failed {
        return Err(HomingError::SwitchNotFound {
            distance_traveled: executor.total_steps() as f32 / constraints.steps_per_degree,
            max_travel: executor.config().max_travel.0,
        }
        .into());
    }

    Ok(executor.total_steps())
}

fn set_direction<DIR: OutputPin>(
    dir_pin: &mut DIR,
    direction: Direction,
    invert: bool,
) -> Result<()> {
    let pin_high = match direction {
        Direction::Clockwise => !invert,
        Direction::CounterClockwise => invert,
    };

    if pin_high {
        dir_pin.set_high().map_err(|_| MotorError::PinError)?;
    } else {
        dir_pin.set_low().map_err(|_| MotorError::PinError)?;
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::units::{Degrees, DegreesPerSec, DegreesPerSecSquared, Microsteps};
    use crate::config::MotorConfig;
    use crate::config::{HomingConfig, HomingDirection, SwitchConfig};
    use core::cell::RefCell;
    use core::convert::Infallible;
    use std::rc::Rc;

    struct SimStepPin {
        sim: Rc<RefCell<HomingSimulation>>,
        pin_high: bool,
    }

    impl SimStepPin {
        fn new(sim: Rc<RefCell<HomingSimulation>>) -> Self {
            Self {
                sim,
                pin_high: false,
            }
        }
    }

    impl embedded_hal::digital::ErrorType for SimStepPin {
        type Error = Infallible;
    }

    impl embedded_hal::digital::OutputPin for SimStepPin {
        fn set_low(&mut self) -> core::result::Result<(), Self::Error> {
            self.pin_high = false;
            Ok(())
        }

        fn set_high(&mut self) -> core::result::Result<(), Self::Error> {
            if !self.pin_high {
                self.pin_high = true;

                let mut sim = self.sim.borrow_mut();
                sim.step_count += 1;
                sim.position_steps += if sim.dir_pin_high { 1 } else { -1 };
                sim.events.push(SimEvent::Step);
            }
            Ok(())
        }
    }

    struct SimDirPin {
        sim: Rc<RefCell<HomingSimulation>>,
    }

    impl SimDirPin {
        fn new(sim: Rc<RefCell<HomingSimulation>>) -> Self {
            Self { sim }
        }

        fn set_level(&mut self, high: bool) {
            let mut sim = self.sim.borrow_mut();
            if sim.dir_pin_high != high {
                sim.dir_transitions += 1;
                sim.events.push(SimEvent::Dir(high));
            }
            sim.dir_pin_high = high;
        }
    }

    impl embedded_hal::digital::ErrorType for SimDirPin {
        type Error = Infallible;
    }

    impl embedded_hal::digital::OutputPin for SimDirPin {
        fn set_low(&mut self) -> core::result::Result<(), Self::Error> {
            self.set_level(false);
            Ok(())
        }

        fn set_high(&mut self) -> core::result::Result<(), Self::Error> {
            self.set_level(true);
            Ok(())
        }
    }

    struct SimHomePin {
        sim: Rc<RefCell<HomingSimulation>>,
    }

    impl SimHomePin {
        fn new(sim: Rc<RefCell<HomingSimulation>>) -> Self {
            Self { sim }
        }
    }

    impl embedded_hal::digital::ErrorType for SimHomePin {
        type Error = Infallible;
    }

    impl embedded_hal::digital::InputPin for SimHomePin {
        fn is_high(&mut self) -> core::result::Result<bool, Self::Error> {
            // NO switch behavior: high = not triggered, low = triggered.
            Ok(!self.sim.borrow().home_triggered())
        }

        fn is_low(&mut self) -> core::result::Result<bool, Self::Error> {
            Ok(self.sim.borrow().home_triggered())
        }
    }

    struct SimDelay {
        sim: Rc<RefCell<HomingSimulation>>,
    }

    impl SimDelay {
        fn new(sim: Rc<RefCell<HomingSimulation>>) -> Self {
            Self { sim }
        }
    }

    impl embedded_hal::delay::DelayNs for SimDelay {
        fn delay_ns(&mut self, ns: u32) {
            self.sim.borrow_mut().events.push(SimEvent::Delay(ns));
        }
    }

    /// Observable bus events, in emission order.
    #[derive(Clone, Copy, PartialEq, Eq, Debug)]
    enum SimEvent {
        Step,
        Dir(bool),
        Delay(u32),
    }

    #[derive(Default)]
    struct HomingSimulation {
        position_steps: i64,
        dir_pin_high: bool,
        dir_transitions: usize,
        step_count: usize,
        events: Vec<SimEvent>,
    }

    impl HomingSimulation {
        fn new(initial_position_steps: i64) -> Self {
            Self {
                // Start high so the first direction write is observable.
                dir_pin_high: true,
                position_steps: initial_position_steps,
                ..Self::default()
            }
        }

        fn home_triggered(&self) -> bool {
            self.position_steps <= 0
        }
    }

    fn make_test_constraints() -> MechanicalConstraints {
        let config = MotorConfig {
            name: heapless::String::try_from("test").unwrap(),
            steps_per_revolution: 200,
            microsteps: Microsteps::SIXTEENTH,
            gear_ratio: 1.0,
            max_velocity: DegreesPerSec(360.0),
            max_acceleration: DegreesPerSecSquared(720.0),
            invert_direction: false,
            limits: None,
            backlash_compensation: None,
            switches: None,
            homing: None,
        };
        MechanicalConstraints::from_config(&config)
    }

    fn make_regression_homing_config() -> HomingConfig {
        HomingConfig::home_switch(HomingDirection::ToMin)
            .with_backoff(Degrees(0.5))
            .with_max_travel(Degrees(20.0))
            .with_offset(Degrees(0.0))
    }

    #[test]
    fn test_homing_executor_creation() {
        let config = HomingConfig::default();
        let constraints = make_test_constraints();
        let executor = HomingExecutor::new(config, &constraints);

        assert_eq!(executor.phase(), HomingPhase::FastApproach);
        assert!(!executor.is_complete());
    }

    #[test]
    fn test_homing_executor_switch_trigger() {
        let config = HomingConfig::default();
        let constraints = make_test_constraints();
        let mut executor = HomingExecutor::new(config, &constraints);

        // Simulate stepping until switch triggered
        for _ in 0..100 {
            executor.step();
        }

        // Trigger switch
        executor.on_home_switch_triggered();
        assert_eq!(executor.phase(), HomingPhase::Backoff);
    }

    #[test]
    fn test_homing_executor_step_flips_direction_on_backoff_to_slow_approach() {
        let config = make_regression_homing_config();
        let constraints = make_test_constraints();
        let mut executor = HomingExecutor::new(config, &constraints);

        executor.on_home_switch_triggered();
        assert_eq!(executor.phase(), HomingPhase::Backoff);
        assert_eq!(executor.direction(), Direction::Clockwise);

        let mut transitioned = false;
        for _ in 0..16 {
            let direction_before = executor.direction();
            let keep_stepping = executor.step();

            if executor.phase() == HomingPhase::SlowApproach {
                transitioned = true;
                assert!(keep_stepping);
                assert_eq!(direction_before, Direction::Clockwise);
                assert_eq!(executor.direction(), Direction::CounterClockwise);
                break;
            }
        }

        assert!(transitioned, "executor never transitioned to slow approach");
    }

    #[test]
    fn test_execute_homing_blocking_reapproaches_home_after_backoff() {
        let constraints = make_test_constraints();
        let config = make_regression_homing_config();

        // Start off-switch so fast approach hits once, then require backoff+re-approach.
        let sim = Rc::new(RefCell::new(HomingSimulation::new(6)));

        let mut step_pin = SimStepPin::new(sim.clone());
        let mut dir_pin = SimDirPin::new(sim.clone());
        let mut home_pin = SimHomePin::new(sim.clone());
        let mut delay = SimDelay::new(sim.clone());

        let mut switches: HomingSwitches<'_, SimHomePin, SimHomePin, SimHomePin> =
            HomingSwitches::new(
                Some(&mut home_pin),
                Some(SwitchConfig::default()),
                None,
                None,
                None,
                None,
            );

        let result = execute_homing_blocking(
            &mut step_pin,
            &mut dir_pin,
            &mut delay,
            &mut switches,
            config,
            &constraints,
            false,
        );

        assert!(
            result.is_ok(),
            "homing should complete after slow re-approach, got {result:?}",
        );

        let sim = sim.borrow();
        assert!(sim.home_triggered(), "simulation should end on home switch");
        assert_eq!(sim.dir_transitions, 3);
        assert!(sim.step_count > 0);
    }

    #[test]
    fn test_homing_phases_ramp_from_rest_and_decelerate_to_rest() {
        let constraints = make_test_constraints();
        let config = make_regression_homing_config();
        let mut executor = HomingExecutor::new(config, &constraints);

        // Fast approach starts from rest: the first interval is far longer
        // than the cruise interval (90 deg/s -> 800 steps/s -> 1.25 ms).
        let cruise_ns = 1_250_000u32;
        let first = executor.current_interval_ns();
        assert!(
            first > cruise_ns * 4,
            "first interval {first} not a ramp start"
        );
        for _ in 0..60 {
            executor.step();
        }
        let cruised = executor.current_interval_ns();
        assert!(
            cruised <= cruise_ns && cruised >= cruise_ns - 10,
            "expected cruise interval, got {cruised}",
        );

        // Trigger: a settle delay is requested exactly once, and the backoff
        // phase restarts from rest.
        executor.on_home_switch_triggered();
        assert_eq!(executor.phase(), HomingPhase::Backoff);
        assert_eq!(executor.take_settle_delay_ns(), SETTLE_DELAY_NS);
        assert_eq!(executor.take_settle_delay_ns(), 0);

        // Backoff is a 4-step triangle (0.5 deg): slow first/last intervals,
        // faster in the middle, i.e. it decelerates back to rest.
        let i0 = executor.current_interval_ns();
        executor.step();
        let i1 = executor.current_interval_ns();
        executor.step();
        let i2 = executor.current_interval_ns();
        executor.step();
        let i3 = executor.current_interval_ns();
        assert!(i0 > i1, "backoff must ramp up: {i0} vs {i1}");
        assert!(i3 > i2, "backoff must ramp down to rest: {i3} vs {i2}");

        executor.step();
        assert_eq!(executor.phase(), HomingPhase::SlowApproach);
        assert_eq!(executor.take_settle_delay_ns(), SETTLE_DELAY_NS);
    }

    #[test]
    fn test_homing_settles_before_each_reversal() {
        let constraints = make_test_constraints();
        let config = make_regression_homing_config();

        // Same scenario as the re-approach regression test: 6 fast pulses,
        // trigger, 4 backoff pulses, 4 slow pulses.
        let sim = Rc::new(RefCell::new(HomingSimulation::new(6)));

        let mut step_pin = SimStepPin::new(sim.clone());
        let mut dir_pin = SimDirPin::new(sim.clone());
        let mut home_pin = SimHomePin::new(sim.clone());
        let mut delay = SimDelay::new(sim.clone());

        let mut switches: HomingSwitches<'_, SimHomePin, SimHomePin, SimHomePin> =
            HomingSwitches::new(
                Some(&mut home_pin),
                Some(SwitchConfig::default()),
                None,
                None,
                None,
                None,
            );

        let result = execute_homing_blocking(
            &mut step_pin,
            &mut dir_pin,
            &mut delay,
            &mut switches,
            config,
            &constraints,
            false,
        );
        assert!(result.is_ok(), "homing failed: {result:?}");

        let sim = sim.borrow();
        let settles: Vec<usize> = sim
            .events
            .iter()
            .enumerate()
            .filter(|(_, e)| **e == SimEvent::Delay(SETTLE_DELAY_NS))
            .map(|(i, _)| i)
            .collect();
        assert_eq!(
            settles.len(),
            2,
            "expected one settle after the trigger and one after backoff",
        );

        // Trigger reversal: DIR flips, then the settle delay, then the first
        // backoff pulse — no pulse straddles the reversal.
        assert_eq!(sim.events[settles[0] - 1], SimEvent::Dir(true));
        assert_eq!(sim.events[settles[0] + 1], SimEvent::Step);
        assert_eq!(sim.events[settles[1] + 1], SimEvent::Step);

        let count_steps =
            |events: &[SimEvent]| events.iter().filter(|e| **e == SimEvent::Step).count();
        assert_eq!(count_steps(&sim.events[..settles[0]]), 6);
        assert_eq!(count_steps(&sim.events[settles[0]..settles[1]]), 4);
        assert_eq!(count_steps(&sim.events[settles[1]..]), 4);
    }

    #[test]
    fn test_homing_starting_on_switch_backs_off_and_rehomes() {
        let constraints = make_test_constraints();
        let config = make_regression_homing_config();

        // Flag already on the sensor at start: back off first, then re-approach.
        let sim = Rc::new(RefCell::new(HomingSimulation::new(0)));

        let mut step_pin = SimStepPin::new(sim.clone());
        let mut dir_pin = SimDirPin::new(sim.clone());
        let mut home_pin = SimHomePin::new(sim.clone());
        let mut delay = SimDelay::new(sim.clone());

        let mut switches: HomingSwitches<'_, SimHomePin, SimHomePin, SimHomePin> =
            HomingSwitches::new(
                Some(&mut home_pin),
                Some(SwitchConfig::default()),
                None,
                None,
                None,
                None,
            );

        let result = execute_homing_blocking(
            &mut step_pin,
            &mut dir_pin,
            &mut delay,
            &mut switches,
            config,
            &constraints,
            false,
        );
        assert!(result.is_ok(), "homing failed: {result:?}");

        let sim = sim.borrow();
        assert!(sim.home_triggered(), "simulation should end on home switch");
        assert_eq!(sim.dir_transitions, 3);
        assert_eq!(sim.step_count, 8, "4 backoff steps + 4 slow approach steps");
        let settles = sim
            .events
            .iter()
            .filter(|e| **e == SimEvent::Delay(SETTLE_DELAY_NS))
            .count();
        assert_eq!(settles, 2);
    }
}
