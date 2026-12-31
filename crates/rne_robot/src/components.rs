//! Robot entity components.

use bevy_ecs::prelude::Component;
use rne_ecs::Entity;
use rne_math::{Quat, Vec3};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

/// Stable robot identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct RobotId(pub Uuid);

impl RobotId {
    /// Creates a new random robot id.
    pub fn new_v4() -> Self {
        Self(Uuid::new_v4())
    }
}

impl Default for RobotId {
    fn default() -> Self {
        Self::new_v4()
    }
}

/// Top-level robot entity marker.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Robot {
    /// Stable robot identifier.
    pub robot_id: RobotId,
    /// Human-readable model name.
    pub model_name: String,
    /// Base link entity.
    pub base_link: Entity,
}

/// Physical link on a robot.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Link {
    /// Owning robot entity.
    pub robot: Entity,
    /// Link name.
    pub name: String,
}

/// Joint type between two links.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum JointKind {
    /// Fixed joint with no degrees of freedom.
    Fixed,
    /// Revolute joint about one axis.
    Revolute,
    /// Continuous revolute joint without limits.
    Continuous,
    /// Prismatic joint sliding along one axis.
    Prismatic,
}

/// Joint limit specification.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointLimits {
    /// Lower position limit in radians or meters.
    pub lower: f64,
    /// Upper position limit in radians or meters.
    pub upper: f64,
    /// Maximum velocity in radians per second or meters per second.
    pub max_velocity: f64,
    /// Maximum effort in newton-meters or newtons.
    pub max_effort: f64,
}

impl Default for JointLimits {
    fn default() -> Self {
        Self {
            lower: -f64::INFINITY,
            upper: f64::INFINITY,
            max_velocity: f64::INFINITY,
            max_effort: f64::INFINITY,
        }
    }
}

/// Joint connecting parent and child links.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Joint {
    /// Owning robot entity.
    pub robot: Entity,
    /// Parent link entity.
    pub parent_link: Entity,
    /// Child link entity.
    pub child_link: Entity,
    /// Joint type.
    pub kind: JointKind,
    /// Joint limits.
    pub limits: JointLimits,
    /// Joint axis in parent frame.
    pub axis: Vec3,
    /// Current joint position in radians or meters.
    pub position: f64,
    /// Current joint velocity.
    pub velocity: f64,
}

/// Marker enabling a 6-DoF floating base on a robot's base link.
///
/// When present, the base pose is prepended to the kinematic model's
/// degree-of-freedom vector as `(x, y, z, roll, pitch, yaw)` using fixed-axis
/// roll-pitch-yaw (`Rz * Ry * Rx`), so a mobile manipulator can plan its base
/// and arm together.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct FloatingBase;

/// Constraint tying a joint's displacement to another joint.
///
/// A mimic joint is not an independent degree of freedom: its position is
/// `multiplier * source.position + offset`, matching the URDF `<mimic>` tag.
/// The kinematic model evaluates it from the source joint and excludes it from
/// [`crate::kinematics::KinematicModel::dof`].
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct MimicJoint {
    /// Joint entity whose position drives this joint.
    pub source: Entity,
    /// Scale applied to the source position.
    pub multiplier: f64,
    /// Constant offset added to the scaled source position.
    pub offset: f64,
}

impl MimicJoint {
    /// Creates a mimic constraint.
    pub fn new(source: Entity, multiplier: f64, offset: f64) -> Self {
        Self {
            source,
            multiplier,
            offset,
        }
    }
}

/// Marker for a joint that is present in the model but not actuated.
///
/// Passive joints still contribute a degree of freedom; the marker lets callers
/// exclude them from a planning group or controller without changing the model.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct PassiveJoint;

/// Actuator driving a joint or wheel.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Actuator {
    /// Owning robot entity.
    pub robot: Entity,
    /// Driven joint entity, if any.
    pub joint: Option<Entity>,
    /// Actuator name.
    pub name: String,
    /// Current control mode.
    pub mode: crate::actuator::ControlMode,
    /// Current command target.
    pub target: crate::actuator::ActuatorTarget,
    /// Safety and saturation limits.
    pub limits: crate::actuator::ActuatorLimits,
}

/// Category of a device attached to a link.
///
/// Mirrors the role-based split Choreonoid uses for its `Device` hierarchy
/// without depending on any concrete sensor, actuator, or renderer type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DeviceKind {
    /// A sensing device such as an IMU, lidar, camera, or encoder.
    Sensor,
    /// A driving device such as a motor or servo.
    Actuator,
    /// A controller or policy host bound to a link.
    Controller,
    /// Any other link-attached device.
    Other,
}

/// A device attached to a robot link.
///
/// The device is its own entity and points back at the host link. Prefer
/// [`crate::device::spawn_device`] and [`crate::device::attach_device`] so the
/// link's [`LinkDevices`] index stays consistent.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct Device {
    /// Host link entity.
    pub link: Entity,
    /// Device name.
    pub name: String,
    /// Device category.
    pub kind: DeviceKind,
}

/// Index of device entities attached to a link.
///
/// Maintained by [`crate::device`] helpers; treat the vector as append-only
/// from those helpers and read it with [`crate::device::devices_of_link`].
#[derive(Component, Clone, Debug, Default, PartialEq)]
pub struct LinkDevices(pub Vec<Entity>);

/// Failure applied to the backend-neutral steering-actuator response.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SteeringActuatorFailureMode {
    /// Normal command-following operation.
    #[default]
    Nominal,
    /// Hold the completed steering position regardless of new commands.
    Stuck,
}

/// First-order steering-actuator response before a joint-position request.
///
/// This model captures measured command-to-angle bandwidth, rate saturation,
/// travel limits, deadband, and an explicit stuck failure without exposing a
/// physics-backend servo type. It does not model motor current, backlash,
/// compliance, or steering-linkage torque; those require separate evidence and
/// a higher-fidelity actuator model.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SteeringActuatorSpec {
    /// Command-to-angle first-order time constant in seconds.
    pub time_constant_s: f64,
    /// Maximum absolute completed steering rate in radians per second.
    pub maximum_rate_rad_s: f64,
    /// Minimum completed steering position in radians.
    pub minimum_position_rad: f64,
    /// Maximum completed steering position in radians.
    pub maximum_position_rad: f64,
    /// Command-error magnitude ignored by the actuator, in radians.
    pub command_deadband_rad: f64,
    /// Explicit actuator failure behavior.
    pub failure_mode: SteeringActuatorFailureMode,
}

impl Default for SteeringActuatorSpec {
    fn default() -> Self {
        Self {
            time_constant_s: 0.08,
            maximum_rate_rad_s: 4.0,
            minimum_position_rad: -0.5,
            maximum_position_rad: 0.5,
            command_deadband_rad: 0.0,
            failure_mode: SteeringActuatorFailureMode::Nominal,
        }
    }
}

impl SteeringActuatorSpec {
    /// Returns whether all parameters are finite and physically valid.
    pub fn is_valid(&self) -> bool {
        [
            self.time_constant_s,
            self.maximum_rate_rad_s,
            self.minimum_position_rad,
            self.maximum_position_rad,
            self.command_deadband_rad,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.time_constant_s > 0.0
            && self.maximum_rate_rad_s > 0.0
            && self.minimum_position_rad < self.maximum_position_rad
            && self.command_deadband_rad >= 0.0
            && self.command_deadband_rad < self.maximum_position_rad - self.minimum_position_rad
    }
}

/// Completed state retained by the first-order steering actuator.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SteeringActuatorState {
    /// Completed steering position in radians.
    pub position_rad: f64,
}

/// Electrical failure applied to a DC motor model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum DcMotorFailureMode {
    /// Normal voltage-driven operation.
    #[default]
    Nominal,
    /// Disconnected terminals: no armature current or electromagnetic torque.
    OpenCircuit,
    /// Shorted terminals: command voltage is zero and back-EMF produces bounded braking current.
    ShortCircuit,
}

/// Identifiable brushed or brushless-DC equivalent-circuit parameters.
///
/// The default fidelity tier is quasi-static: set [`Self::inductance_h`] to `None` and
/// identify resistance, motor constants, losses, and current limits from a datasheet,
/// locked-rotor test, free-spin test, and coast-down trace. Supplying an inductance enables
/// explicit forward-Euler current dynamics and therefore requires a timestep small enough
/// for the electrical time constant. Thermal state, commutation ripple, saturation, and
/// cogging are outside this v1 model and must not be inferred from its output.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DcMotorSpec {
    /// Terminal-to-terminal armature resistance in ohms.
    pub resistance_ohm: f64,
    /// Torque constant in newton-meters per ampere.
    pub torque_constant_nm_a: f64,
    /// Back-EMF constant in volt-seconds per radian.
    pub back_emf_constant_v_s_rad: f64,
    /// Maximum absolute command voltage at the motor terminals in volts.
    pub supply_voltage_v: f64,
    /// Maximum absolute armature current in amperes.
    pub current_limit_a: f64,
    /// Rotor inertia about the shaft in kilogram square meters.
    pub rotor_inertia_kg_m2: f64,
    /// Viscous shaft-loss coefficient in newton-meter-seconds per radian.
    pub viscous_friction_nm_s_rad: f64,
    /// Coulomb shaft-loss magnitude in newton-meters.
    pub coulomb_friction_nm: f64,
    /// Optional armature inductance in henries; `None` selects the quasi-static tier.
    pub inductance_h: Option<f64>,
    /// Explicit electrical failure behavior.
    pub failure_mode: DcMotorFailureMode,
}

impl Default for DcMotorSpec {
    fn default() -> Self {
        Self {
            resistance_ohm: 0.5,
            torque_constant_nm_a: 0.08,
            back_emf_constant_v_s_rad: 0.08,
            supply_voltage_v: 24.0,
            current_limit_a: 20.0,
            rotor_inertia_kg_m2: 0.000_1,
            viscous_friction_nm_s_rad: 0.001,
            coulomb_friction_nm: 0.01,
            inductance_h: None,
            failure_mode: DcMotorFailureMode::Nominal,
        }
    }
}

impl DcMotorSpec {
    /// Returns whether all parameters are finite and physically valid for evaluation.
    pub fn is_valid(&self) -> bool {
        [
            self.resistance_ohm,
            self.torque_constant_nm_a,
            self.back_emf_constant_v_s_rad,
            self.supply_voltage_v,
            self.current_limit_a,
            self.rotor_inertia_kg_m2,
            self.viscous_friction_nm_s_rad,
            self.coulomb_friction_nm,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.resistance_ohm > 0.0
            && self.torque_constant_nm_a > 0.0
            && self.back_emf_constant_v_s_rad > 0.0
            && self.supply_voltage_v > 0.0
            && self.current_limit_a > 0.0
            && self.rotor_inertia_kg_m2 >= 0.0
            && self.viscous_friction_nm_s_rad >= 0.0
            && self.coulomb_friction_nm >= 0.0
            && self
                .inductance_h
                .is_none_or(|inductance_h| inductance_h.is_finite() && inductance_h > 0.0)
    }
}

/// Sign convention applied by an averaged PWM motor-command frontend.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum PwmMotorCommandPolarity {
    /// Positive command counts request positive motor-terminal voltage.
    #[default]
    Normal,
    /// Positive command counts request negative motor-terminal voltage.
    Inverted,
}

/// Backend-neutral mapping from signed PWM command counts to average terminal voltage.
///
/// This frontend deliberately ends at a voltage request. [`DcMotorSpec`] remains the
/// physical plant and applies its own terminal-voltage and current limits. The mapping is
/// a switching-cycle average, not a model of PWM ripple, decay mode, current regulation,
/// battery sag, dead time, or semiconductor temperature. Those effects require explicit
/// evidence and a higher-fidelity drive model rather than changes to motor constants.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PwmMotorCommandFrontendSpec {
    /// Absolute command count corresponding to 100 percent duty cycle.
    pub full_scale_command_count: f64,
    /// Total H-bridge on-state voltage loss at the declared operating point, in volts.
    pub bridge_on_state_voltage_drop_v: f64,
    /// Electrical sign convention between command and motor terminals.
    pub polarity: PwmMotorCommandPolarity,
}

impl Default for PwmMotorCommandFrontendSpec {
    fn default() -> Self {
        Self {
            full_scale_command_count: 255.0,
            bridge_on_state_voltage_drop_v: 0.0,
            polarity: PwmMotorCommandPolarity::Normal,
        }
    }
}

impl PwmMotorCommandFrontendSpec {
    /// Returns whether the scaling and on-state loss are finite and physically valid.
    pub fn is_valid(self) -> bool {
        self.full_scale_command_count.is_finite()
            && self.full_scale_command_count > 0.0
            && self.bridge_on_state_voltage_drop_v.is_finite()
            && self.bridge_on_state_voltage_drop_v >= 0.0
    }
}

/// Dynamic electrical state retained by a DC motor evaluator.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DcMotorState {
    /// Armature current at the end of the latest completed step in amperes.
    pub current_a: f64,
}

/// Completed motor electrical telemetry made available to measurement frontends.
///
/// This component contains realized plant outputs, never command targets. A motor
/// integration system may attach or replace it after each completed electrical
/// step. Winding temperature remains `None` until a declared thermal plant exists.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DcMotorCompletedTelemetry {
    /// Realized terminal voltage after supply and failure limits, in volts.
    pub terminal_voltage_v: f64,
    /// Realized armature or torque-producing current, in amperes.
    pub current_a: f64,
    /// Back electromotive force at the completed rotor speed, in volts.
    pub back_emf_v: f64,
    /// Optional completed winding temperature in degrees Celsius.
    pub winding_temperature_c: Option<f64>,
    /// Whether the plant clipped requested terminal voltage.
    pub voltage_saturated: bool,
    /// Whether the plant clipped unconstrained current.
    pub current_saturated: bool,
    /// Electrical failure active during the completed step.
    pub failure_mode: DcMotorFailureMode,
}

/// Backend-neutral motor-to-wheel transmission parameters.
///
/// Positive ratio preserves coordinate sign and negative ratio reverses it. Backlash and
/// torsional compliance are declared here for later stateful driveline integration; the M1-A
/// static torque map reports them but does not pretend to simulate their transient response.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TransmissionSpec {
    /// Motor radians per wheel radian, including coordinate direction.
    pub ratio_motor_rad_per_wheel_rad: f64,
    /// Efficiency ratio when mechanical power flows from motor to wheel, in `[0, 1]`.
    pub drive_efficiency_ratio: f64,
    /// Efficiency ratio when mechanical power flows from wheel to motor, in `[0, 1]`.
    pub backdrive_efficiency_ratio: f64,
    /// Total wheel-side angular backlash in radians.
    pub backlash_rad: f64,
    /// Optional wheel-side torsional stiffness in newton-meters per radian.
    pub torsional_stiffness_nm_rad: Option<f64>,
    /// Wheel-side torsional damping in newton-meter-seconds per radian.
    pub torsional_damping_nm_s_rad: f64,
}

impl Default for TransmissionSpec {
    fn default() -> Self {
        Self {
            ratio_motor_rad_per_wheel_rad: 20.0,
            drive_efficiency_ratio: 0.9,
            backdrive_efficiency_ratio: 0.75,
            backlash_rad: 0.0,
            torsional_stiffness_nm_rad: None,
            torsional_damping_nm_s_rad: 0.0,
        }
    }
}

impl TransmissionSpec {
    /// Returns whether all parameters are finite and physically valid.
    pub fn is_valid(&self) -> bool {
        self.ratio_motor_rad_per_wheel_rad.is_finite()
            && self.ratio_motor_rad_per_wheel_rad != 0.0
            && self.drive_efficiency_ratio.is_finite()
            && (0.0..=1.0).contains(&self.drive_efficiency_ratio)
            && self.backdrive_efficiency_ratio.is_finite()
            && (0.0..=1.0).contains(&self.backdrive_efficiency_ratio)
            && self.backlash_rad.is_finite()
            && self.backlash_rad >= 0.0
            && self
                .torsional_stiffness_nm_rad
                .is_none_or(|stiffness_nm_rad| {
                    stiffness_nm_rad.is_finite() && stiffness_nm_rad > 0.0
                })
            && self.torsional_damping_nm_s_rad.is_finite()
            && self.torsional_damping_nm_s_rad >= 0.0
    }
}

/// Geometry and inertia for one steerable or fixed wheel assembly.
///
/// `forward_axis` and `axle_axis` form the wheel contact frame in the wheel link's local
/// coordinates. They must be unit length and orthogonal. Surface and tire-force laws are
/// intentionally not embedded here so physics backends can share the same assembly spec.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WheelAssemblySpec {
    /// Unloaded rolling radius in meters.
    pub radius_m: f64,
    /// Physical tread width in meters.
    pub width_m: f64,
    /// Wheel rotational inertia about its axle in kilogram square meters.
    pub inertia_kg_m2: f64,
    /// Dimensionless rolling-resistance coefficient.
    pub rolling_resistance_coefficient: f64,
    /// Local unit vector pointing in the free-rolling direction.
    pub forward_axis: Vec3,
    /// Local unit vector along the positive wheel axle.
    pub axle_axis: Vec3,
}

impl Default for WheelAssemblySpec {
    fn default() -> Self {
        Self {
            radius_m: 0.1,
            width_m: 0.04,
            inertia_kg_m2: 0.01,
            rolling_resistance_coefficient: 0.015,
            forward_axis: Vec3::X,
            axle_axis: Vec3::Z,
        }
    }
}

impl WheelAssemblySpec {
    /// Returns whether dimensions, inertia, and the declared contact frame are valid.
    pub fn is_valid(&self) -> bool {
        const AXIS_TOLERANCE: f64 = 1.0e-6;
        [
            self.radius_m,
            self.width_m,
            self.inertia_kg_m2,
            self.rolling_resistance_coefficient,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.radius_m > 0.0
            && self.width_m > 0.0
            && self.inertia_kg_m2 >= 0.0
            && self.rolling_resistance_coefficient >= 0.0
            && self.forward_axis.is_finite()
            && self.axle_axis.is_finite()
            && (self.forward_axis.length() - 1.0).abs() <= AXIS_TOLERANCE
            && (self.axle_axis.length() - 1.0).abs() <= AXIS_TOLERANCE
            && self.forward_axis.dot(self.axle_axis).abs() <= AXIS_TOLERANCE
    }
}

/// Backend-neutral mounting and steering geometry for one physical wheel station.
///
/// The body frame is `+X` forward and `+Y` up by convention, but explicit axes make
/// imported robots and vehicles unambiguous. The station belongs on the wheel entity;
/// motor, transmission, wheel-assembly, tire, and dynamic states remain separate
/// components so fidelity tiers can be composed without backend handles.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WheelStationSpec {
    /// Wheel-center position in the owning rigid body's local frame, in meters.
    pub center_body_m: Vec3,
    /// Zero-steer rolling direction in the owning rigid body's local frame.
    pub zero_steer_forward_body: Vec3,
    /// Positive axle direction at zero steer in the owning rigid body's local frame.
    pub zero_steer_axle_body: Vec3,
    /// Positive steering axis in the owning rigid body's local frame.
    pub steering_axis_body: Vec3,
    /// Whether motor/transmission torque is applied at this station.
    pub driven: bool,
    /// Maximum absolute steering angle in radians; zero declares a fixed station.
    pub maximum_steering_rad: f64,
}

impl Default for WheelStationSpec {
    fn default() -> Self {
        Self {
            center_body_m: Vec3::ZERO,
            zero_steer_forward_body: Vec3::X,
            zero_steer_axle_body: Vec3::Z,
            steering_axis_body: Vec3::Y,
            driven: true,
            maximum_steering_rad: 0.0,
        }
    }
}

impl WheelStationSpec {
    /// Returns whether the station geometry and steering bound are physically usable.
    pub fn is_valid(&self) -> bool {
        const AXIS_TOLERANCE: f64 = 1.0e-6;
        self.center_body_m.is_finite()
            && self.zero_steer_forward_body.is_finite()
            && self.zero_steer_axle_body.is_finite()
            && self.steering_axis_body.is_finite()
            && (self.zero_steer_forward_body.length() - 1.0).abs() <= AXIS_TOLERANCE
            && (self.zero_steer_axle_body.length() - 1.0).abs() <= AXIS_TOLERANCE
            && (self.steering_axis_body.length() - 1.0).abs() <= AXIS_TOLERANCE
            && self
                .zero_steer_forward_body
                .dot(self.zero_steer_axle_body)
                .abs()
                <= AXIS_TOLERANCE
            && self
                .steering_axis_body
                .dot(self.zero_steer_forward_body)
                .abs()
                <= AXIS_TOLERANCE
            && self.steering_axis_body.dot(self.zero_steer_axle_body).abs() <= AXIS_TOLERANCE
            && self.maximum_steering_rad.is_finite()
            && ((0.0..std::f64::consts::FRAC_PI_2).contains(&self.maximum_steering_rad)
                || self.maximum_steering_rad == 0.0)
    }
}

/// Backend-neutral linear spring-damper contract for one suspension strut.
///
/// The suspension coordinate is positive along [`Self::axis_body`]. The
/// equilibrium coordinate, travel stops, stiffness, damping, and force limit are
/// explicit so a physics backend can realize the same force-based position law
/// without exposing a backend-native joint or constraint type.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SuspensionStrutSpec {
    /// Unit travel axis expressed in the chassis body frame.
    pub axis_body: Vec3,
    /// Unloaded spring equilibrium coordinate in meters.
    ///
    /// This may lie outside mechanical travel: a spring longer than full droop
    /// retains preload against the droop stop, as on a preloaded vehicle strut.
    pub equilibrium_position_m: f64,
    /// Minimum permitted suspension coordinate in meters.
    pub minimum_position_m: f64,
    /// Maximum permitted suspension coordinate in meters.
    pub maximum_position_m: f64,
    /// Linear spring stiffness in newtons per meter.
    pub stiffness_n_per_m: f64,
    /// Linear viscous damping in newton-seconds per meter.
    pub damping_n_s_per_m: f64,
    /// Symmetric strut-force limit in newtons.
    pub maximum_force_n: f64,
    /// Unsprung mass carried by this station in kilograms.
    pub unsprung_mass_kg: f64,
}

impl Default for SuspensionStrutSpec {
    fn default() -> Self {
        Self {
            axis_body: Vec3::Y,
            equilibrium_position_m: 0.0,
            minimum_position_m: -0.08,
            maximum_position_m: 0.08,
            stiffness_n_per_m: 20_000.0,
            damping_n_s_per_m: 2_000.0,
            maximum_force_n: 10_000.0,
            unsprung_mass_kg: 20.0,
        }
    }
}

impl SuspensionStrutSpec {
    /// Returns whether geometry, travel, force law, and unsprung mass are usable.
    pub fn is_valid(self) -> bool {
        const AXIS_TOLERANCE: f64 = 1.0e-6;
        self.axis_body.is_finite()
            && (self.axis_body.length() - 1.0).abs() <= AXIS_TOLERANCE
            && self.equilibrium_position_m.is_finite()
            && self.minimum_position_m.is_finite()
            && self.maximum_position_m.is_finite()
            && self.minimum_position_m < self.maximum_position_m
            && self.stiffness_n_per_m.is_finite()
            && self.stiffness_n_per_m > 0.0
            && self.damping_n_s_per_m.is_finite()
            && self.damping_n_s_per_m >= 0.0
            && self.maximum_force_n.is_finite()
            && self.maximum_force_n > 0.0
            && self.unsprung_mass_kg.is_finite()
            && self.unsprung_mass_kg > 0.0
    }
}

/// One finite planar patch in a backend-neutral rigid-road profile.
///
/// `surface_center_world_m` names the center of the driving surface, not the
/// center of its collision solid. Positive grade rises along world `+X`, world
/// `+Y` is up, and the patch spans world `Z` laterally. This deliberately small
/// contract maps exactly to primitive rigid terrain in multiple physics backends
/// while retaining metric elevation, normal, and friction provenance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RigidRoadPatchSpec {
    /// Center of the top driving surface in world coordinates, in meters.
    pub surface_center_world_m: Vec3,
    /// Length of the driving surface along its grade tangent, in meters.
    pub surface_length_m: f64,
    /// Half width of the driving surface along world `Z`, in meters.
    pub half_width_m: f64,
    /// Collision-solid thickness measured along the surface normal, in meters.
    pub thickness_m: f64,
    /// Longitudinal road grade, positive uphill along world `+X`, in radians.
    pub grade_rad: f64,
    /// Non-negative multiplier applied to the identified tire-road friction.
    pub friction_scale: f64,
}

impl RigidRoadPatchSpec {
    /// Returns whether geometry, grade, and friction are finite and physical.
    pub fn is_valid(self) -> bool {
        self.surface_center_world_m.is_finite()
            && self.surface_length_m.is_finite()
            && self.surface_length_m > 0.0
            && self.half_width_m.is_finite()
            && self.half_width_m > 0.0
            && self.thickness_m.is_finite()
            && self.thickness_m > 0.0
            && self.grade_rad.is_finite()
            && self.grade_rad.abs() < std::f64::consts::FRAC_PI_2
            && self.friction_scale.is_finite()
            && self.friction_scale >= 0.0
    }
}

/// Canonically ordered finite rigid-road patches.
///
/// Patches are ordered by driving-surface center `x`. Gaps and elevation steps
/// are intentional: a gap can produce wheel lift and adjacent patches with
/// different elevations form a curb face through their finite collision solids.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RigidRoadProfileSpec {
    /// Ordered planar road patches.
    pub patches: Vec<RigidRoadPatchSpec>,
}

impl RigidRoadProfileSpec {
    /// Returns whether the profile is bounded, canonical, and physically usable.
    pub fn is_valid(&self) -> bool {
        !self.patches.is_empty()
            && self.patches.len() <= 4_096
            && self
                .patches
                .iter()
                .copied()
                .all(RigidRoadPatchSpec::is_valid)
            && self
                .patches
                .windows(2)
                .all(|pair| pair[0].surface_center_world_m.x < pair[1].surface_center_world_m.x)
    }
}

/// Backend-neutral geometry and inertial contract for one passive trailing caster.
///
/// The caster is represented by a vertical swivel bracket followed by a free rolling
/// wheel. Physics backends own both revolute coordinates; the tire force element owns
/// only transient slip. Keeping the swivel and rolling bodies explicit preserves the
/// posture-dependent inertia and bore torque that a point support cannot reproduce.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PassiveCasterSpec {
    /// Swivel-axis location in the chassis body frame, in meters.
    pub mount_body_m: Vec3,
    /// Positive distance from swivel axis to wheel axle behind it, in meters.
    pub trail_m: f64,
    /// Wheel rolling radius in meters.
    pub wheel_radius_m: f64,
    /// Swivel bracket mass in kilograms.
    pub bracket_mass_kg: f64,
    /// Wheel mass in kilograms.
    pub wheel_mass_kg: f64,
    /// Bracket inertia about the vertical swivel axis, in kilogram-square meters.
    pub swivel_inertia_kg_m2: f64,
    /// Wheel inertia about its rolling axle, in kilogram-square meters.
    pub wheel_axle_inertia_kg_m2: f64,
    /// Viscous damping about the swivel axis, in newton-meter-seconds per radian.
    pub swivel_damping_nm_s_per_rad: f64,
    /// Viscous damping about the rolling axle, in newton-meter-seconds per radian.
    pub rolling_damping_nm_s_per_rad: f64,
    /// Initial swivel coordinate relative to chassis forward, in radians.
    pub initial_swivel_rad: f64,
    /// Identifiable transient combined-slip tire profile for the caster contact.
    pub tire: CombinedSlipTireSpec,
}

impl Default for PassiveCasterSpec {
    fn default() -> Self {
        Self {
            mount_body_m: Vec3::new(0.35, -0.25, 0.0),
            trail_m: 0.08,
            wheel_radius_m: 0.12,
            bracket_mass_kg: 2.0,
            wheel_mass_kg: 3.0,
            swivel_inertia_kg_m2: 0.02,
            wheel_axle_inertia_kg_m2: 0.015,
            swivel_damping_nm_s_per_rad: 0.05,
            rolling_damping_nm_s_per_rad: 0.01,
            initial_swivel_rad: 0.0,
            tire: CombinedSlipTireSpec::default(),
        }
    }
}

impl PassiveCasterSpec {
    /// Returns whether geometry, inertias, damping, and tire parameters are usable.
    pub fn is_valid(self) -> bool {
        self.mount_body_m.is_finite()
            && self.trail_m.is_finite()
            && self.trail_m > 0.0
            && self.wheel_radius_m.is_finite()
            && self.wheel_radius_m > 0.0
            && self.bracket_mass_kg.is_finite()
            && self.bracket_mass_kg > 0.0
            && self.wheel_mass_kg.is_finite()
            && self.wheel_mass_kg > 0.0
            && self.swivel_inertia_kg_m2.is_finite()
            && self.swivel_inertia_kg_m2 > 0.0
            && self.wheel_axle_inertia_kg_m2.is_finite()
            && self.wheel_axle_inertia_kg_m2 > 0.0
            && self.swivel_damping_nm_s_per_rad.is_finite()
            && self.swivel_damping_nm_s_per_rad >= 0.0
            && self.rolling_damping_nm_s_per_rad.is_finite()
            && self.rolling_damping_nm_s_per_rad >= 0.0
            && self.initial_swivel_rad.is_finite()
            && self.tire.is_valid()
    }
}

/// Completed steering coordinate for one wheel station.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WheelSteeringState {
    /// Signed steering angle about the station steering axis, in radians.
    pub position_rad: f64,
    /// Signed steering rate, in radians per second.
    pub velocity_rad_s: f64,
}

/// Identifiable low-order combined-slip tire parameters.
///
/// This is a force-element model, not a generic collider material. Longitudinal
/// and lateral small-slip stiffnesses are identified at [`Self::reference_load_n`].
/// Peak friction decreases linearly with normalized load, bounded by
/// [`Self::minimum_friction_ratio`], and the resulting uncoupled forces share one
/// smooth friction ellipse. Relaxation lengths retain transient tread response.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CombinedSlipTireSpec {
    /// Reference normal load used for parameter identification, in newtons.
    pub reference_load_n: f64,
    /// Longitudinal small-slip stiffness at reference load, in newtons.
    pub longitudinal_stiffness_n: f64,
    /// Lateral small-slip stiffness at reference load, in newtons per unit tangent of slip angle.
    pub lateral_stiffness_n: f64,
    /// Peak longitudinal friction coefficient at reference load.
    pub longitudinal_peak_friction: f64,
    /// Peak lateral friction coefficient at reference load.
    pub lateral_peak_friction: f64,
    /// Fractional friction loss per unit increase in `load / reference_load`.
    pub load_sensitivity_per_load_ratio: f64,
    /// Lower bound on load-sensitive friction as a ratio of reference friction.
    pub minimum_friction_ratio: f64,
    /// Maximum `load / reference_load` admitted by this model's validity envelope.
    pub maximum_load_ratio: f64,
    /// Positive speed used to regularize slip coordinates near standstill, in meters per second.
    pub low_speed_regularization_m_s: f64,
    /// Longitudinal relaxation length in meters; zero selects instantaneous response.
    pub longitudinal_relaxation_length_m: f64,
    /// Lateral relaxation length in meters; zero selects instantaneous response.
    pub lateral_relaxation_length_m: f64,
}

impl Default for CombinedSlipTireSpec {
    fn default() -> Self {
        Self {
            reference_load_n: 1_000.0,
            longitudinal_stiffness_n: 8_000.0,
            lateral_stiffness_n: 7_000.0,
            longitudinal_peak_friction: 0.9,
            lateral_peak_friction: 0.9,
            load_sensitivity_per_load_ratio: 0.1,
            minimum_friction_ratio: 0.5,
            maximum_load_ratio: 3.0,
            low_speed_regularization_m_s: 0.1,
            longitudinal_relaxation_length_m: 0.05,
            lateral_relaxation_length_m: 0.08,
        }
    }
}

impl CombinedSlipTireSpec {
    /// Returns whether all parameters are finite and inside the declared physical domain.
    pub fn is_valid(&self) -> bool {
        [
            self.reference_load_n,
            self.longitudinal_stiffness_n,
            self.lateral_stiffness_n,
            self.longitudinal_peak_friction,
            self.lateral_peak_friction,
            self.load_sensitivity_per_load_ratio,
            self.minimum_friction_ratio,
            self.maximum_load_ratio,
            self.low_speed_regularization_m_s,
            self.longitudinal_relaxation_length_m,
            self.lateral_relaxation_length_m,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.reference_load_n > 0.0
            && self.longitudinal_stiffness_n > 0.0
            && self.lateral_stiffness_n > 0.0
            && self.longitudinal_peak_friction > 0.0
            && self.lateral_peak_friction > 0.0
            && (0.0..1.0).contains(&self.load_sensitivity_per_load_ratio)
            && (0.0..=1.0).contains(&self.minimum_friction_ratio)
            && self.minimum_friction_ratio > 0.0
            && self.maximum_load_ratio >= 1.0
            && self.low_speed_regularization_m_s > 0.0
            && self.longitudinal_relaxation_length_m >= 0.0
            && self.lateral_relaxation_length_m >= 0.0
    }
}

/// Relaxed combined-slip coordinates retained between completed tire steps.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CombinedSlipTireState {
    /// Relaxed longitudinal slip ratio, positive for driving traction.
    pub longitudinal_slip_ratio: f64,
    /// Relaxed tangent of lateral slip angle, signed in the wheel lateral frame.
    pub lateral_slip_tangent: f64,
}

/// Which axle a [`LongitudinalMobilityPlantSpec`]'s driven wheel(s) represent.
///
/// This only sets the sign of longitudinal weight transfer: forward
/// acceleration always loads the rear axle and unloads the front axle, and
/// braking does the reverse, regardless of which axle is driven.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DrivenAxle {
    /// The plant's driven wheel(s) are on the front axle.
    Front,
    /// The plant's driven wheel(s) are on the rear axle.
    Rear,
}

/// Rigid-body longitudinal weight-transfer geometry for a
/// [`LongitudinalMobilityPlantSpec`].
///
/// This is an analytic model of the classic single-track weight-transfer
/// relation `delta_F_z = m * a_x * h_cg / L` (see Milliken & Milliken, *Race
/// Car Vehicle Dynamics*, SAE, 1995, ch. 2), not a suspension model: there is
/// no spring/damper dynamics, no lateral or cornering transfer, and it has
/// not been validated against measured vehicle data. It is opt-in; a plant
/// without this spec keeps its original constant per-wheel load.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LongitudinalLoadTransferSpec {
    /// Distance between the front and rear axle contact points in meters.
    pub wheelbase_m: f64,
    /// Height of the vehicle center of gravity above the road plane in meters.
    pub cg_height_m: f64,
    /// Axle carrying the plant's driven wheel(s).
    pub driven_axle: DrivenAxle,
}

impl LongitudinalLoadTransferSpec {
    /// Returns whether the geometry is finite and physically positive.
    pub fn is_valid(&self) -> bool {
        self.wheelbase_m.is_finite()
            && self.wheelbase_m > 0.0
            && self.cg_height_m.is_finite()
            && self.cg_height_m >= 0.0
    }
}

/// Parameters for a coupled one-dimensional motor-to-road mobility plant.
///
/// One representative driven wheel is simulated and its longitudinal tire
/// force is multiplied by `driven_wheel_count` at the chassis. The declared
/// motor, transmission, inertia, load, and tire state therefore represent one
/// path shared by identical driven wheels. This is a control-oriented
/// straight-line model, not an Ackermann or suspension replacement.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LongitudinalMobilityPlantSpec {
    /// Total translating vehicle mass in kilograms.
    pub vehicle_mass_kg: f64,
    /// Number of identical driven wheel/motor paths.
    pub driven_wheel_count: u32,
    /// Static normal load carried by each driven wheel in newtons.
    ///
    /// Used directly when [`Self::longitudinal_load_transfer`] is absent.
    /// When present, `normal_load_per_driven_wheel_n * driven_wheel_count`
    /// is instead the static (zero-acceleration) total load on the driven
    /// axle, which the load-transfer model perturbs per step.
    pub normal_load_per_driven_wheel_n: f64,
    /// Constant road grade, positive uphill, in radians.
    pub road_grade_rad: f64,
    /// Quadratic aerodynamic force coefficient in newton-seconds squared per square meter.
    pub aerodynamic_drag_n_s2_m2: f64,
    /// Road friction multiplier applied to the tire model.
    pub road_friction_scale: f64,
    /// Electrical motor model for each driven wheel.
    pub motor: DcMotorSpec,
    /// Motor-to-wheel transmission for each driven wheel.
    pub transmission: TransmissionSpec,
    /// Driven wheel geometry, inertia, and rolling resistance.
    pub wheel: WheelAssemblySpec,
    /// Transient combined-slip tire model; lateral input remains zero in this plant.
    pub tire: CombinedSlipTireSpec,
    /// Optional analytic longitudinal weight-transfer geometry.
    ///
    /// Absent by default (`None`), which keeps this plant bit-for-bit
    /// identical to its original constant-load behavior. When present, the
    /// driven wheel's normal load is derived per step from the plant's own
    /// longitudinal acceleration instead of held constant.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub longitudinal_load_transfer: Option<LongitudinalLoadTransferSpec>,
}

impl LongitudinalMobilityPlantSpec {
    /// Returns whether all physical parameters and nested plant specs are valid.
    pub fn is_valid(self) -> bool {
        self.vehicle_mass_kg.is_finite()
            && self.vehicle_mass_kg > 0.0
            && self.driven_wheel_count > 0
            && self.normal_load_per_driven_wheel_n.is_finite()
            && self.normal_load_per_driven_wheel_n > 0.0
            && self.road_grade_rad.is_finite()
            && self.road_grade_rad.abs() < std::f64::consts::FRAC_PI_2
            && self.aerodynamic_drag_n_s2_m2.is_finite()
            && self.aerodynamic_drag_n_s2_m2 >= 0.0
            && self.road_friction_scale.is_finite()
            && self.road_friction_scale >= 0.0
            && self.motor.is_valid()
            && self.transmission.is_valid()
            && self.wheel.is_valid()
            && self.tire.is_valid()
            && self
                .longitudinal_load_transfer
                .is_none_or(|transfer| transfer.is_valid())
    }
}

/// Dynamic electrical, rotational, and slip state of one driven-wheel path.
///
/// Chassis pose and velocity are intentionally absent: a physics backend owns
/// those states when this path is coupled through completed contact evidence and
/// an external wrench.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct LongitudinalDrivePathState {
    /// Driven-wheel angle in radians.
    pub wheel_position_rad: f64,
    /// Driven-wheel angular velocity in radians per second.
    pub wheel_velocity_rad_s: f64,
    /// Electrical current state for the motor.
    pub motor_state: DcMotorState,
    /// Relaxed tire-slip state for the tire.
    pub tire_state: CombinedSlipTireState,
}

/// Dynamic state of [`LongitudinalMobilityPlantSpec`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LongitudinalMobilityPlantState {
    /// Chassis longitudinal position in meters.
    pub position_m: f64,
    /// Chassis longitudinal velocity in meters per second.
    pub velocity_m_s: f64,
    /// Representative driven-wheel angle in radians.
    pub wheel_position_rad: f64,
    /// Representative driven-wheel angular velocity in radians per second.
    pub wheel_velocity_rad_s: f64,
    /// Electrical current state for the representative motor.
    pub motor_state: DcMotorState,
    /// Relaxed tire-slip state for the representative tire.
    pub tire_state: CombinedSlipTireState,
    /// Chassis longitudinal acceleration completed on the previous step, in
    /// meters per second squared.
    ///
    /// Feeds [`LongitudinalLoadTransferSpec`] one step lagged, matching this
    /// plant's existing semi-implicit integration: contact evidence, and
    /// therefore load transfer, is always derived from completed motion.
    /// Zero at rest, so the first step of a fresh plant sees the static load.
    pub previous_chassis_acceleration_m_s2: f64,
}

/// Deterministic kinematic Ackermann drive state and safety limits.
///
/// The drive uses the entity's local `+X` axis as its forward direction. Commands
/// are clamped to the configured speed and steering limits. The integration
/// system ignores an entity when its limits are non-finite or physically invalid.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct AckermannDrive {
    /// Distance between front and rear axles in meters.
    pub wheelbase_m: f64,
    /// Maximum absolute forward or reverse speed in meters per second.
    pub max_speed_m_s: f64,
    /// Maximum absolute front-wheel steering angle in radians.
    pub max_steering_rad: f64,
    /// Maximum speed increase per second in meters per second squared.
    pub max_acceleration_m_s2: f64,
    /// Maximum braking or direction-change rate in meters per second squared.
    pub max_deceleration_m_s2: f64,
    /// Maximum steering-angle change in radians per second.
    pub max_steering_rate_rad_s: f64,
    /// Current signed longitudinal speed in meters per second.
    pub speed_m_s: f64,
    /// Current front-wheel steering angle in radians.
    pub steering_rad: f64,
    /// Clamped target signed longitudinal speed in meters per second.
    pub target_speed_m_s: f64,
    /// Clamped target front-wheel steering angle in radians.
    pub target_steering_rad: f64,
}

impl Default for AckermannDrive {
    fn default() -> Self {
        Self {
            wheelbase_m: 2.7,
            max_speed_m_s: 13.9,
            max_steering_rad: 0.6,
            max_acceleration_m_s2: 2.5,
            max_deceleration_m_s2: 5.0,
            max_steering_rate_rad_s: 0.8,
            speed_m_s: 0.0,
            steering_rad: 0.0,
            target_speed_m_s: 0.0,
            target_steering_rad: 0.0,
        }
    }
}

impl AckermannDrive {
    /// Returns whether all limits and state values are finite and physically valid.
    pub fn is_valid(&self) -> bool {
        [
            self.wheelbase_m,
            self.max_speed_m_s,
            self.max_steering_rad,
            self.max_acceleration_m_s2,
            self.max_deceleration_m_s2,
            self.max_steering_rate_rad_s,
            self.speed_m_s,
            self.steering_rad,
            self.target_speed_m_s,
            self.target_steering_rad,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.wheelbase_m > 0.0
            && self.max_speed_m_s >= 0.0
            && self.max_steering_rad >= 0.0
            && self.max_acceleration_m_s2 >= 0.0
            && self.max_deceleration_m_s2 >= 0.0
            && self.max_steering_rate_rad_s >= 0.0
    }
}

/// Deterministic multirotor position-flight state and safety limits.
///
/// The controller uses the entity's [`rne_world::Transform3`] as the aircraft
/// pose in a Y-up world. Position targets are converted into bounded velocity
/// and acceleration commands. Its rotors only push, along the body's up axis:
/// the body tilts to where the thrust points, and never falls faster than
/// freely. The air neither slows nor pushes it, unless the entity has a
/// [`MultirotorAir`] too. Invalid configurations are ignored transactionally by
/// [`crate::multirotor_flight`].
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MultirotorFlight {
    /// Maximum horizontal speed asked for in meters per second. While the thrust
    /// still lags, the speed can exceed it a little.
    pub max_horizontal_speed_m_s: f64,
    /// Maximum absolute climb or descent speed asked for in meters per second.
    pub max_climb_speed_m_s: f64,
    /// Maximum translational acceleration magnitude in meters per second squared.
    pub max_acceleration_m_s2: f64,
    /// Maximum yaw rate in radians per second.
    pub max_yaw_rate_rad_s: f64,
    /// Maximum body tilt from world up in radians.
    pub max_tilt_rad: f64,
    /// Position-error gain in inverse seconds.
    pub position_gain_s_inv: f64,
    /// Velocity-error gain in inverse seconds.
    pub velocity_gain_s_inv: f64,
    /// First-order response time of the thrust and with it the attitude in seconds.
    pub attitude_response_s: f64,
    /// Current world-space velocity in meters per second.
    pub velocity_m_s: Vec3,
    /// Current integrated yaw target in radians.
    pub yaw_rad: f64,
    /// Requested world-space position in meters.
    pub target_position_m: Vec3,
    /// Requested world-space heading in radians.
    pub target_yaw_rad: f64,
    /// Bounded acceleration the thrust gave in the most recent simulation step,
    /// beyond carrying gravity. Without [`MultirotorAir`] it is the aircraft's.
    pub commanded_acceleration_m_s2: Vec3,
}

/// The air around a [`MultirotorFlight`]: how much it slows the aircraft, and
/// the wind. An entity without it flies as in a vacuum.
///
/// The drag is linear in the airspeed, as that of spinning rotors is at the low
/// speeds of small multirotors, where the body's quadratic drag is smaller. It
/// is the same in every direction. The flight controller leans against the drag
/// it feels, as fast as the thrust follows
/// ([`MultirotorFlight::attitude_response_s`]) and within its limits: steady
/// wind tilts the aircraft, gusts also push it off its way.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MultirotorAir {
    /// Deceleration per airspeed in inverse seconds: the drag coefficient over
    /// the mass.
    pub linear_drag_s_inv: f64,
    /// World-space velocity of the air in meters per second.
    pub wind_m_s: Vec3,
}

impl MultirotorAir {
    /// The acceleration the air gives an aircraft of this world-space velocity.
    pub fn drag_m_s2(&self, velocity_m_s: Vec3) -> Vec3 {
        (self.wind_m_s - velocity_m_s) * self.linear_drag_s_inv
    }

    /// Returns whether the drag is finite and not negative and the wind finite.
    pub fn is_valid(&self) -> bool {
        self.linear_drag_s_inv.is_finite()
            && self.linear_drag_s_inv >= 0.0
            && self.wind_m_s.is_finite()
    }
}

impl Default for MultirotorFlight {
    fn default() -> Self {
        Self {
            max_horizontal_speed_m_s: 12.0,
            max_climb_speed_m_s: 4.0,
            max_acceleration_m_s2: 6.0,
            max_yaw_rate_rad_s: 1.2,
            max_tilt_rad: 0.52,
            position_gain_s_inv: 0.8,
            velocity_gain_s_inv: 2.5,
            attitude_response_s: 0.12,
            velocity_m_s: Vec3::ZERO,
            yaw_rad: 0.0,
            target_position_m: Vec3::ZERO,
            target_yaw_rad: 0.0,
            commanded_acceleration_m_s2: Vec3::ZERO,
        }
    }
}

/// Gravity that a multirotor's thrust has to carry.
pub(crate) const GRAVITY_M_S2: f64 = 9.81;
/// What a multirotor's rotors push at least, as a share of its weight.
const IDLE_THRUST: f64 = 0.1;

impl MultirotorFlight {
    /// How fast the thrust and gravity can accelerate the aircraft towards a unit
    /// direction at most.
    pub fn most_acceleration_m_s2(&self, direction: Vec3) -> f64 {
        let slope = self.max_tilt_rad.tan();
        let mut most = self.max_acceleration_m_s2;
        if direction.y < 0.0 {
            most = most.min((1.0 - IDLE_THRUST) * GRAVITY_M_S2 / -direction.y);
        }
        let leans = direction.x.hypot(direction.z) - direction.y * slope;
        if leans > 0.0 {
            most = most.min(GRAVITY_M_S2 * slope / leans);
        }
        most
    }

    /// The acceleration a time step after the current one of an aircraft at a
    /// position that heads for its target.
    ///
    /// What it is to be is bounded by [`Self::max_acceleration_m_s2`], by what
    /// idling rotors leave of gravity, and by [`Self::max_tilt_rad`] of the thrust.
    /// The thrust follows with [`Self::attitude_response_s`]. The air is still
    /// and gives no drag.
    pub fn next_acceleration_m_s2(&self, position_m: Vec3, dt_s: f64) -> Vec3 {
        self.next_thrust_m_s2(position_m, Vec3::ZERO, dt_s)
    }

    /// What the thrust gives beyond carrying gravity a time step after the
    /// current one, against the acceleration `drag_m_s2` that the air gives.
    pub(crate) fn next_thrust_m_s2(&self, position_m: Vec3, drag_m_s2: Vec3, dt_s: f64) -> Vec3 {
        let level = |v: Vec3, most: f64| {
            let share = (most / v.x.hypot(v.z).max(f64::MIN_POSITIVE)).min(1.0);
            Vec3::new(v.x * share, v.y, v.z * share)
        };
        let mut velocity_m_s = level(
            (self.target_position_m - position_m) * self.position_gain_s_inv,
            self.max_horizontal_speed_m_s,
        );
        velocity_m_s.y = velocity_m_s
            .y
            .clamp(-self.max_climb_speed_m_s, self.max_climb_speed_m_s);
        let mut wanted_m_s2 = ((velocity_m_s - self.velocity_m_s) * self.velocity_gain_s_inv)
            .clamp_length_max(self.max_acceleration_m_s2)
            - drag_m_s2;
        wanted_m_s2.y = wanted_m_s2.y.max((IDLE_THRUST - 1.0) * GRAVITY_M_S2);
        let level_m_s2 = (wanted_m_s2.y + GRAVITY_M_S2) * self.max_tilt_rad.tan();
        wanted_m_s2 = level(wanted_m_s2, level_m_s2);
        // Every bound holds for all that is between two accelerations within it.
        let follows = if self.attitude_response_s == 0.0 {
            1.0
        } else {
            1.0 - (-dt_s / self.attitude_response_s).exp()
        };
        self.commanded_acceleration_m_s2
            + (wanted_m_s2 - self.commanded_acceleration_m_s2) * follows
    }

    /// Returns whether every limit, gain, command, and state value is finite and valid.
    pub fn is_valid(&self) -> bool {
        [
            self.max_horizontal_speed_m_s,
            self.max_climb_speed_m_s,
            self.max_acceleration_m_s2,
            self.max_yaw_rate_rad_s,
            self.max_tilt_rad,
            self.position_gain_s_inv,
            self.velocity_gain_s_inv,
            self.attitude_response_s,
            self.yaw_rad,
            self.target_yaw_rad,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.velocity_m_s.is_finite()
            && self.target_position_m.is_finite()
            && self.commanded_acceleration_m_s2.is_finite()
            && self.max_horizontal_speed_m_s >= 0.0
            && self.max_climb_speed_m_s >= 0.0
            && self.max_acceleration_m_s2 >= 0.0
            && self.max_yaw_rate_rad_s >= 0.0
            && (0.0..std::f64::consts::FRAC_PI_2).contains(&self.max_tilt_rad)
            && self.position_gain_s_inv > 0.0
            && self.velocity_gain_s_inv > 0.0
            && self.attitude_response_s >= 0.0
    }
}

/// Inertial properties for a link.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Inertial {
    /// Mass in kilograms.
    pub mass_kg: f64,
    /// Center of mass offset in meters.
    pub center_of_mass_m: Vec3,
    /// Orientation of inertial frame.
    pub orientation: Quat,
}

impl Default for Inertial {
    fn default() -> Self {
        Self {
            mass_kg: 1.0,
            center_of_mass_m: Vec3::ZERO,
            orientation: Quat::IDENTITY,
        }
    }
}

/// Optional load-dependent cornering-stiffness adjustment for [`VehicleDynamics`].
///
/// Reuses [`CombinedSlipTireSpec`]'s load-sensitivity functional form and clamping
/// conventions rather than inventing a second load-sensitivity law: a load ratio
/// (`axle_load / static_axle_load`) is capped at [`Self::maximum_load_ratio`], then
/// scales stiffness affinely through [`Self::load_sensitivity_per_load_ratio`]. Unlike
/// the tire's friction sensitivity, which decreases with load, cornering stiffness
/// increases with load, so the slope sign is flipped; the clamp and parameter
/// semantics are otherwise identical. This is a refinement of a deliberately simple
/// linear tire, not a measurement: it has not been validated against measured vehicle
/// or tire data.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CorneringStiffnessLoadSensitivity {
    /// Fractional cornering-stiffness gain per unit increase in `axle_load / static_axle_load`.
    pub load_sensitivity_per_load_ratio: f64,
    /// Maximum `axle_load / static_axle_load` admitted by this model's validity envelope.
    pub maximum_load_ratio: f64,
}

impl CorneringStiffnessLoadSensitivity {
    /// Returns whether the load-sensitivity parameters are finite and inside the
    /// declared physical domain, matching [`CombinedSlipTireSpec`]'s conventions.
    pub fn is_valid(&self) -> bool {
        self.load_sensitivity_per_load_ratio.is_finite()
            && (0.0..1.0).contains(&self.load_sensitivity_per_load_ratio)
            && self.maximum_load_ratio.is_finite()
            && self.maximum_load_ratio >= 1.0
    }
}

/// Optional lateral (left/right) load-transfer model for the dynamic bicycle.
///
/// The single-track model has one tire per axle, so it cannot represent the
/// left/right load shift a corner produces. When present, each axle is split
/// into two equal-slip tires: the total lateral transfer `m |ay| h / track` is
/// split front/rear by [`Self::front_roll_stiffness_fraction`], and the axle
/// force becomes the sum of the two sides at their own loads. Because the
/// friction limit is linear in load but the load-sensitive linear tire clamps
/// one side earlier than the other, the split reduces the axle's usable lateral
/// force and shifts the balance between the axles — the classical
/// load-transfer understeer/oversteer effect.
///
/// This is a deliberately lower-order model, not a measurement: it uses a mean
/// track width, a single roll-stiffness fraction, and the steady centripetal
/// acceleration `vx r` rather than a full roll dynamic. `None` reproduces the
/// single-tire-per-axle behavior bit-for-bit, so existing trajectories,
/// goldens, and evidence digests are unaffected.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LateralLoadTransferSpec {
    /// Distance between the left and right contact patches, in meters.
    pub track_width_m: f64,
    /// Fraction of the total roll moment carried by the front axle, in `[0, 1]`.
    ///
    /// `0.0` transfers all lateral load at the rear axle, `1.0` all at the
    /// front. A front-biased value tends toward understeer.
    pub front_roll_stiffness_fraction: f64,
}

impl LateralLoadTransferSpec {
    /// Returns whether the track width and roll-stiffness split are physical.
    pub fn is_valid(&self) -> bool {
        self.track_width_m.is_finite()
            && self.track_width_m > 0.0
            && self.front_roll_stiffness_fraction.is_finite()
            && (0.0..=1.0).contains(&self.front_roll_stiffness_fraction)
    }
}

/// Optional four-wheel (per-wheel) steering and load model for [`VehicleDynamics`].
///
/// The single-track model has one tire per axle, so its left and right wheels share a
/// single slip angle and steer angle. When present on [`VehicleDynamics::four_wheel`],
/// this spec replaces that axle abstraction with four explicit wheels: the front wheels
/// receive individual Ackermann steer angles, each wheel carries its own normal load and
/// slip angle, and the axle forces and yaw moment are explicit per-wheel sums. It is the
/// higher-order counterpart of [`LateralLoadTransferSpec`], which only split an axle into
/// two equal-slip tires.
///
/// The wheel order used by the telemetry arrays is front-left, front-right, rear-left,
/// rear-right, with the left wheels at lateral offset `+track/2`. The model chooses the
/// rear-axle path radius `R = L / tan(delta)`, so the front wheel at lateral offset `z`
/// steers by `atan(L / (R + z))`; [`Self::ackermann_fraction`] blends between the exact
/// geometry (`1.0`) and parallel steering (`0.0`). This is a deliberately lower-order
/// model with no roll degree of freedom and a linear, friction-saturated tire, not a
/// measurement: it has not been validated against measured vehicle or tire data.
///
/// `None` on [`VehicleDynamics`] keeps the single-track behavior bit-for-bit identical,
/// so serialized artifacts, goldens, and retained evidence digests are unaffected.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FourWheelVehicleSpec {
    /// Distance between the left and right contact patches, in meters.
    pub track_width_m: f64,
    /// Fraction of the total lateral roll moment carried by the front axle, in `[0, 1]`.
    ///
    /// The per-side load shift uses the same convention as the single-track
    /// [`LateralLoadTransferSpec`], so a front-biased value tends toward understeer.
    pub front_roll_stiffness_fraction: f64,
    /// Blend toward exact Ackermann front steering geometry, in `[0, 1]`.
    ///
    /// `0.0` gives both front wheels the center steer angle (parallel steering); `1.0`
    /// gives each front wheel its exact Ackermann angle. Intermediate values linearly
    /// interpolate the two.
    pub ackermann_fraction: f64,
}

impl FourWheelVehicleSpec {
    /// Returns whether the track width and blends are finite and physical.
    pub fn is_valid(&self) -> bool {
        self.track_width_m.is_finite()
            && self.track_width_m > 0.0
            && self.front_roll_stiffness_fraction.is_finite()
            && (0.0..=1.0).contains(&self.front_roll_stiffness_fraction)
            && self.ackermann_fraction.is_finite()
            && (0.0..=1.0).contains(&self.ackermann_fraction)
    }
}

fn wheel_slip_is_default(value: &[f64; 4]) -> bool {
    *value == [0.0; 4]
}

fn wheel_saturation_is_default(value: &[bool; 4]) -> bool {
    *value == [false; 4]
}

/// Planar dynamic bicycle model state and parameters for an Ackermann vehicle.
///
/// [`crate::ackermann_kinematics`] assumes the tires never slip, which makes every
/// controller look perfect: the vehicle goes exactly where the steering points it.
/// Attaching this component opts a vehicle into the single-track *dynamic* model
/// instead, where lateral tire forces are finite. Understeer, oversteer, and the
/// widening of a line with speed all emerge from the force balance rather than being
/// scripted.
///
/// The model runs in the ground plane. Front and rear slip angles produce lateral
/// forces through a linear tire that saturates at the friction limit, and longitudinal
/// weight transfer shifts that limit between the axles under acceleration and braking.
/// An optional [`LateralLoadTransferSpec`] additionally splits each axle left/right to
/// represent cornering load transfer.
/// Below [`Self::blend_low_speed_m_s`] the update blends into the kinematic solution,
/// because slip angles divide by forward speed and become singular near standstill.
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VehicleDynamics {
    /// Vehicle mass in kilograms.
    pub mass_kg: f64,
    /// Yaw moment of inertia in kilogram square meters.
    pub yaw_inertia_kg_m2: f64,
    /// Distance from the center of mass to the front axle in meters.
    pub front_axle_m: f64,
    /// Distance from the center of mass to the rear axle in meters.
    pub rear_axle_m: f64,
    /// Height of the center of mass above ground in meters, for load transfer.
    pub center_of_mass_height_m: f64,
    /// Front axle cornering stiffness in newtons per radian.
    pub front_cornering_stiffness_n_rad: f64,
    /// Rear axle cornering stiffness in newtons per radian.
    pub rear_cornering_stiffness_n_rad: f64,
    /// Tire-road friction coefficient.
    pub friction_coefficient: f64,
    /// Forward speed below which the kinematic solution takes over, in meters per second.
    pub blend_low_speed_m_s: f64,
    /// First-order steering actuator time constant in seconds; `0.0` is instantaneous.
    ///
    /// A real steering actuator does not reach its target within one control tick: the
    /// steering column follows the command with a lag. This delays the whole lateral
    /// response, which is exactly the phase loss that destabilizes aggressively tuned
    /// controllers on hardware while they look fine against an instant plant.
    pub steering_lag_s: f64,
    /// Current lateral velocity at the center of mass in meters per second.
    pub lateral_velocity_m_s: f64,
    /// Current yaw rate in radians per second.
    pub yaw_rate_rad_s: f64,
    /// Front slip angle of the last step in radians, for telemetry.
    pub front_slip_rad: f64,
    /// Rear slip angle of the last step in radians, for telemetry.
    pub rear_slip_rad: f64,
    /// Whether the front axle saturated its friction limit during the last step.
    pub front_saturated: bool,
    /// Whether the rear axle saturated its friction limit during the last step.
    pub rear_saturated: bool,
    /// Optional load-dependent cornering-stiffness adjustment.
    ///
    /// Absent by default (`None`), which keeps this model bit-for-bit identical to its
    /// original constant-stiffness behavior: [`Self::front_cornering_stiffness_n_rad`]
    /// and [`Self::rear_cornering_stiffness_n_rad`] are then used exactly as declared,
    /// unaffected by load transfer. When present, each axle's stiffness scales with its
    /// instantaneous load relative to its own static load
    /// ([`Self::static_front_load_n`] / [`Self::static_rear_load_n`]), so the declared
    /// stiffness values keep their meaning at the static load exactly.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cornering_stiffness_load_sensitivity: Option<CorneringStiffnessLoadSensitivity>,
    /// Optional lateral (left/right) load-transfer model.
    ///
    /// Absent by default (`None`), which keeps the single-tire-per-axle model
    /// bit-for-bit identical. When present, each axle splits into two equal-slip
    /// tires at half the axle load plus or minus its share of
    /// `m |vx r| h / track`, and the axle force is their sum. This is the
    /// left/right counterpart of the longitudinal transfer that shifts `Fz`
    /// between the axles under acceleration and braking.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lateral_load_transfer: Option<LateralLoadTransferSpec>,
    /// Optional four-wheel (per-wheel) steering and load model.
    ///
    /// Absent by default (`None`), which keeps the single-track behavior bit-for-bit
    /// identical. When present, [`crate::vehicle_dynamics`] computes each wheel's own
    /// slip angle, normal load, and lateral force with individual Ackermann front
    /// steering; [`Self::lateral_load_transfer`] is then ignored, because the four-wheel
    /// spec carries its own track width and roll split.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub four_wheel: Option<FourWheelVehicleSpec>,
    /// Per-wheel slip angles of the last step in FL, FR, RL, RR order, in radians.
    ///
    /// Only the four-wheel model populates this array; the single-track path leaves it
    /// at its zero default, which is also skipped when serializing.
    #[serde(default, skip_serializing_if = "wheel_slip_is_default")]
    pub wheel_slip_rad: [f64; 4],
    /// Whether each wheel saturated its friction limit last step, in FL, FR, RL, RR order.
    #[serde(default, skip_serializing_if = "wheel_saturation_is_default")]
    pub wheel_saturated: [bool; 4],
}

impl Default for VehicleDynamics {
    fn default() -> Self {
        Self {
            // A mid-size sedan; cornering stiffness values are per axle.
            mass_kg: 1_500.0,
            yaw_inertia_kg_m2: 2_250.0,
            front_axle_m: 1.2,
            rear_axle_m: 1.5,
            center_of_mass_height_m: 0.55,
            front_cornering_stiffness_n_rad: 80_000.0,
            rear_cornering_stiffness_n_rad: 88_000.0,
            friction_coefficient: 0.9,
            blend_low_speed_m_s: 2.0,
            steering_lag_s: 0.0,
            lateral_velocity_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
            front_slip_rad: 0.0,
            rear_slip_rad: 0.0,
            front_saturated: false,
            rear_saturated: false,
            cornering_stiffness_load_sensitivity: None,
            lateral_load_transfer: None,
            four_wheel: None,
            wheel_slip_rad: [0.0; 4],
            wheel_saturated: [false; 4],
        }
    }
}

impl VehicleDynamics {
    /// Returns whether all parameters are finite and physically valid.
    pub fn is_valid(&self) -> bool {
        [
            self.mass_kg,
            self.yaw_inertia_kg_m2,
            self.front_axle_m,
            self.rear_axle_m,
            self.center_of_mass_height_m,
            self.front_cornering_stiffness_n_rad,
            self.rear_cornering_stiffness_n_rad,
            self.friction_coefficient,
            self.blend_low_speed_m_s,
            self.lateral_velocity_m_s,
            self.yaw_rate_rad_s,
        ]
        .iter()
        .all(|value| value.is_finite())
            && self.mass_kg > 0.0
            && self.yaw_inertia_kg_m2 > 0.0
            && self.front_axle_m > 0.0
            && self.rear_axle_m > 0.0
            && self.center_of_mass_height_m >= 0.0
            && self.front_cornering_stiffness_n_rad > 0.0
            && self.rear_cornering_stiffness_n_rad > 0.0
            && self.friction_coefficient > 0.0
            && self.blend_low_speed_m_s >= 0.0
            && self.steering_lag_s.is_finite()
            && self.steering_lag_s >= 0.0
            && self
                .cornering_stiffness_load_sensitivity
                .is_none_or(|sensitivity| sensitivity.is_valid())
            && self
                .lateral_load_transfer
                .is_none_or(|transfer| transfer.is_valid())
            && self
                .four_wheel
                .is_none_or(|four_wheel| four_wheel.is_valid())
    }

    /// Wheelbase implied by the axle distances, in meters.
    pub fn wheelbase_m(&self) -> f64 {
        self.front_axle_m + self.rear_axle_m
    }

    /// Static front axle load in newtons under standard gravity.
    pub fn static_front_load_n(&self) -> f64 {
        self.mass_kg * 9.81 * self.rear_axle_m / self.wheelbase_m()
    }

    /// Static rear axle load in newtons under standard gravity.
    pub fn static_rear_load_n(&self) -> f64 {
        self.mass_kg * 9.81 * self.front_axle_m / self.wheelbase_m()
    }
}
