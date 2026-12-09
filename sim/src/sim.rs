//! The simulation core: plant, actuators, environment, sensors and monitor,
//! advanced one physics tick at a time.
//!
//! A [`Simulation`] owns all of its state (no globals), so many can run side
//! by side in one process (stage-3 Monte Carlo).

use std::collections::VecDeque;

use hs_msgs::{ActuatorCommand, FlightMode, SensorFrame, TruthState};

use crate::config::VehicleConfig;
use crate::dispersion::Draw;
use crate::dynamics::{Inputs, Loads, Plant, State};
use crate::engine::Engine;
use crate::math::{Quat, Vec3};
use crate::monitor::{Monitor, Observation, PhysicsEnd};
use crate::scenario::Scenario;
use crate::sensors::Sensors;
use crate::wind::Wind;
use crate::{FSW_RATE_DIVIDER, PHYSICS_RATE_HZ};

/// Physics step [s].
pub const DT: f64 = 1.0 / PHYSICS_RATE_HZ as f64;

/// Ground truth at the current tick, for controllers, logs and `TruthState`.
#[derive(Debug, Clone, Copy)]
pub struct Truth {
    /// Tick.
    pub tick: u64,
    /// Rigid-body state.
    pub state: State,
    /// Actual thrust [N].
    pub thrust_n: f64,
    /// Actual throttle fraction [-].
    pub throttle: f64,
    /// Actual gimbal angles [rad].
    pub gimbal: [f64; 2],
    /// Held engine-on command.
    pub engine_on_cmd: bool,
    /// Held (clamped) throttle command.
    pub throttle_cmd: f64,
    /// Held (clamped) gimbal command [rad].
    pub gimbal_cmd: [f64; 2],
    /// Wind velocity, world [m/s].
    pub wind: Vec3,
    /// Legs touching the ground.
    pub legs_in_contact: u32,
    /// Base-center height above the pad [m].
    pub altitude_m: f64,
    /// Tilt from vertical [rad].
    pub tilt_rad: f64,
    /// Mode of the active command.
    pub mode: FlightMode,
}

impl Truth {
    /// Mission elapsed time [s].
    pub fn met_s(&self) -> f64 {
        self.tick as f64 * DT
    }

    /// `TruthState` packet payload.
    pub fn to_packet(&self) -> TruthState {
        TruthState {
            position_m: self.state.pos.to_array(),
            velocity_mps: self.state.vel.to_array(),
            attitude_q: self.state.q.to_array(),
            body_rate_radps: self.state.omega.to_array(),
            mass_kg: self.state.mass,
            thrust_n: self.thrust_n,
            gimbal_angle_rad: self.gimbal,
            ground_contact: self.legs_in_contact > 0,
        }
    }
}

/// One simulated run.
#[derive(Debug, Clone)]
pub struct Simulation {
    vehicle: VehicleConfig,
    plant: Plant,
    tick: u64,
    state: State,
    initial_mass: f64,
    engine: Engine,
    wind: Wind,
    sensors: Sensors,
    inputs: Inputs,
    loads: Loads,
    pending: VecDeque<(u64, ActuatorCommand)>,
    transport_delay: u64,
    mode: FlightMode,
    commands_applied: u64,
    monitor: Monitor,
    end: Option<PhysicsEnd>,
    dispersion: Option<Draw>,
}

impl Simulation {
    /// Sets up the run at tick 0.
    ///
    /// With `[dispersions] enabled`, the run flies the simulator's copy of
    /// the vehicle with the draw for `seed` applied ([`crate::dispersion`]);
    /// `vehicle` stays the nominal one the flight software also reads.
    pub fn new(nominal: &VehicleConfig, scenario: &Scenario, seed: u64) -> Self {
        let dispersion = Draw::new(&scenario.dispersions, seed);
        let dispersed;
        let vehicle = match &dispersion {
            Some(d) => {
                dispersed = d.apply_to_vehicle(nominal);
                &dispersed
            }
            None => nominal,
        };
        let mut plant = Plant::new(vehicle, &scenario.contact);
        if let Some(d) = &dispersion {
            plant.apply_dispersion(d);
        }
        let init = &scenario.initial;
        let propellant = if init.propellant_kg < 0.0 {
            vehicle.mass.propellant_kg
        } else {
            match &dispersion {
                Some(d) => {
                    (init.propellant_kg + d.propellant_kg).clamp(0.0, vehicle.mass.propellant_kg)
                }
                None => init.propellant_kg.min(vehicle.mass.propellant_kg),
            }
        };
        let mass = vehicle.mass.dry_kg + propellant;
        let mut pos = Vec3::from_array(init.position_m);
        if init.on_pad {
            pos.z = plant.resting_height(mass);
        }
        let state = State {
            pos,
            vel: Vec3::from_array(init.velocity_mps),
            q: Quat::from_rotation_vector(Vec3::from_array(init.attitude_rotvec_rad)),
            omega: Vec3::from_array(init.body_rate_radps),
            mass,
        };
        let frame_dt = f64::from(FSW_RATE_DIVIDER) * DT;
        let mut sim = Self {
            vehicle: vehicle.clone(),
            plant,
            tick: 0,
            state,
            initial_mass: mass,
            engine: Engine::new(vehicle),
            wind: Wind::new(&scenario.wind, seed, DT, state.pos.z),
            sensors: Sensors::new(
                vehicle,
                &scenario.sensors,
                &scenario.faults,
                seed,
                PHYSICS_RATE_HZ,
                frame_dt,
            ),
            inputs: Inputs::default(),
            loads: Loads::default(),
            pending: VecDeque::new(),
            transport_delay: u64::from(scenario.lockstep.transport_delay_ticks),
            mode: FlightMode::Boot,
            commands_applied: 0,
            monitor: Monitor::new(vehicle, scenario, PHYSICS_RATE_HZ),
            end: None,
            dispersion,
        };
        if let Some(d) = sim.dispersion {
            sim.engine.set_thrust_scale(1.0 + d.thrust_bias_fraction);
            sim.sensors.apply_dispersion(&d);
        }
        sim.inputs.wind = sim.wind.velocity();
        sim.loads = sim.plant.loads(&sim.state, &sim.inputs);
        let sf = sim.plant.specific_force_body(&sim.state, &sim.inputs);
        sim.sensors.prime_imu(sf, sim.state.omega);
        sim.observe_faults();
        if sim.sensors.is_gnss_epoch(0) {
            sim.sensors.measure_gnss(0, &sim.state);
        }
        sim
    }

    /// The run's sensor faults: their onsets and state (summary.json `faults`).
    pub fn faults(&self) -> &crate::faults::Faults {
        &self.sensors.faults
    }

    /// Lets the faults see the events of the current tick (mode, liftoff,
    /// base height), before any sensor samples it.
    fn observe_faults(&mut self) {
        let base = Plant::point_world(&self.state, self.plant.base_body);
        self.sensors.observe(
            self.tick,
            self.mode,
            self.monitor.stats.liftoff_met_s,
            base.z,
            self.state.vel.z,
        );
    }

    /// The dispersion draw of this run (`None` when dispersions are off).
    pub fn dispersion(&self) -> Option<&Draw> {
        self.dispersion.as_ref()
    }

    /// Replaces the engine model (tests: start with the engine running).
    pub fn set_engine(&mut self, engine: Engine) {
        self.engine = engine;
    }

    /// Current tick.
    pub fn tick(&self) -> u64 {
        self.tick
    }

    /// Rigid-body state.
    pub fn state(&self) -> &State {
        &self.state
    }

    /// Plant parameters.
    pub fn plant(&self) -> &Plant {
        &self.plant
    }

    /// Vehicle parameters.
    pub fn vehicle(&self) -> &VehicleConfig {
        &self.vehicle
    }

    /// Engine and gimbal state.
    pub fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Phase monitor and statistics.
    pub fn monitor(&self) -> &Monitor {
        &self.monitor
    }

    /// Propellant used so far [kg].
    pub fn propellant_used_kg(&self) -> f64 {
        self.initial_mass - self.state.mass
    }

    /// Propellant left [kg].
    pub fn propellant_kg(&self) -> f64 {
        self.state.mass - self.plant.dry_mass()
    }

    /// Commands that have taken effect.
    pub fn commands_applied(&self) -> u64 {
        self.commands_applied
    }

    /// End condition reached by the physics, if any.
    pub fn end(&self) -> Option<&PhysicsEnd> {
        self.end.as_ref()
    }

    /// Queues an actuator command answering the frame of the current tick.
    /// It takes effect `transport_delay_ticks` later (default: at once).
    pub fn command(&mut self, cmd: ActuatorCommand) {
        self.pending
            .push_back((self.tick + self.transport_delay, cmd));
    }

    /// Samples the sensors at the current tick.
    pub fn sensor_frame(&mut self) -> SensorFrame {
        let compression = self.plant.leg_compressions(&self.state);
        self.sensors.frame(
            self.tick,
            &self.state,
            self.engine.thrust_n(),
            self.engine.gimbal,
            &compression,
        )
    }

    /// Ground truth at the current tick.
    pub fn truth(&self) -> Truth {
        let base = Plant::point_world(&self.state, self.plant.base_body);
        Truth {
            tick: self.tick,
            state: self.state,
            thrust_n: self.engine.thrust_n(),
            throttle: self.engine.throttle,
            gimbal: self.engine.gimbal,
            engine_on_cmd: self.engine.commanded_on(),
            throttle_cmd: self.engine.throttle_cmd(),
            gimbal_cmd: self.engine.gimbal_cmd(),
            wind: self.inputs.wind,
            legs_in_contact: self.loads.legs_in_contact,
            altitude_m: base.z,
            tilt_rad: self.state.q.tilt(),
            mode: self.mode,
        }
    }

    /// Advances one physics tick and runs the monitor. Returns the end
    /// condition if the physics ended the run at the new tick.
    pub fn step(&mut self) -> Option<&PhysicsEnd> {
        while let Some(&(at, cmd)) = self.pending.front() {
            if at > self.tick {
                break;
            }
            self.pending.pop_front();
            self.engine.command(&cmd);
            self.mode = cmd.mode;
            self.commands_applied += 1;
        }
        self.engine.update(DT, self.propellant_kg());
        self.inputs = Inputs {
            thrust_n: self.engine.thrust_n(),
            gimbal: self.engine.gimbal,
            wind: self.wind.velocity(),
        };
        let (next, imu) = self.plant.rk4_step_imu(&self.state, &self.inputs, DT);
        self.state = next;
        self.tick += 1;

        // Post-step bookkeeping on the new state (inputs of the step held).
        self.loads = self.plant.loads(&self.state, &self.inputs);
        // The IMU sees the step's mean, not the end-of-step value, so a
        // frame's sample is the exact mean over its 10 ms (ICD §6.2).
        self.sensors.accumulate_imu(imu.specific_force, imu.rate);
        self.wind.step(self.state.pos.z, self.state.vel);

        if self.end.is_none() {
            let obs = self.observation();
            self.end = self.monitor.observe(&obs);
        }
        // The faults arm on this tick's events before the receivers measure
        // it (the measurement reads only the state and its own streams, so
        // its place in the step changes no value).
        self.observe_faults();
        if self.sensors.is_gnss_epoch(self.tick) {
            self.sensors.measure_gnss(self.tick, &self.state);
        }
        self.end.as_ref()
    }

    fn observation(&self) -> Observation {
        let s = &self.state;
        let base = Plant::point_world(s, self.plant.base_body);
        let nose = Plant::point_world(s, self.plant.nose_body);
        Observation {
            tick: self.tick,
            pos: s.pos,
            vel: s.vel,
            omega: s.omega,
            tilt: s.q.tilt(),
            altitude: base.z,
            base_xy: [base.x, base.y],
            nose_z: nose.z,
            loads: self.loads,
            throttle: self.engine.throttle,
            mode: self.mode,
            mass: s.mass,
            finite: s.pos.is_finite()
                && s.vel.is_finite()
                && s.q.is_finite()
                && s.omega.is_finite()
                && s.mass.is_finite(),
        }
    }
}
