//! Sensor framework for Robot Native Engine.

#![deny(missing_docs)]

pub mod allan;
#[cfg(test)]
mod allan_imu_validation;
pub mod camera;
pub mod components;
pub mod imu;
pub mod lidar;
pub mod lidar_interference;
pub mod livox;
mod livox_mid360_coefficients;
pub mod noise;
pub mod resources;
pub mod systems;
pub mod wheel_encoder;

pub use camera::{
    sample_camera, sample_camera_rgbd, sample_camera_rgbd_keyed, sample_camera_rgbd_swept,
    CameraDistortion, CameraRgbdSample, CameraSpec, CameraSweep,
};
pub use components::{
    ImuFeedbackFault, ImuFeedbackSensor, ImuFeedbackSensorState, ImuKinematicState, ImuMount,
    ImuState, IncrementalEncoderFault, IncrementalEncoderOverflowBehavior,
    IncrementalEncoderSensor, IncrementalEncoderSensorState, IncrementalEncoderSpec,
    JointFeedbackChannelSpec, JointFeedbackFault, JointFeedbackSensor, JointFeedbackSensorState,
    LidarMaterial, LidarScanWindow, LidarSpoofMode, LidarSpoofer, MotorElectricalFeedbackFault,
    MotorElectricalFeedbackSensor, MotorElectricalFeedbackSensorState, MotorElectricalFeedbackSpec,
    Sensor, SensorKind, SensorSamplingJitter, SensorState,
};
pub use imu::{
    sample_imu, sample_imu_keyed, sample_imu_stateful, sample_imu_stateful_diagnostic,
    sample_imu_stateful_diagnostic_with_kinematics, sample_imu_stateful_with_kinematics,
    ImuAxisErrors, ImuDiagnosticSample, ImuSampleError, ImuSpec, ImuTruth, GRAVITY_M_S2,
};
pub use lidar::{
    sample_lidar, sample_lidar_at_entity, sample_lidar_at_entity_keyed, sample_lidar_keyed,
    sample_lidar_pattern_swept, sample_lidar_swept, LidarAtmosphere, LidarDomainRandomization,
    LidarFailureBehavior, LidarRay, LidarRaycaster, LidarSelfFilter, LidarSpec, LidarSweep,
    RANGE_REFERENCE_M,
};
pub use lidar_interference::{
    apply_lidar_interference, lidar_spoof_sources, LidarInterferedCloud, LidarInterference,
    LidarSpoofSource,
};
pub use livox::{
    livox_mid360_near_blanking_probability, livox_mid360_spec, sample_livox_mid360,
    LidarRigOcclusion, LidarRigOcclusionCell, LivoxMid360Pattern, LIVOX_MID360_FIRING_PERIOD_S,
    LIVOX_MID360_FRAME_PERIOD_S, LIVOX_MID360_LINE_COUNT, LIVOX_MID360_MAX_ELEVATION_RAD,
    LIVOX_MID360_MIN_ELEVATION_RAD, LIVOX_MID360_POINTS_PER_PACKET, LIVOX_MID360_POINT_PERIOD_S,
};
pub use noise::{NoiseModel, SensorNoiseKey};
pub use resources::SensorGravity;
pub use systems::{
    sample_imu_feedback_sensors, sample_incremental_encoder_sensors, sample_joint_feedback_sensors,
    sample_motor_electrical_feedback_sensors, sample_sensors, ImuFeedbackError,
    IncrementalEncoderError, JointFeedbackError, MotorElectricalFeedbackError, SensorSampleContext,
    SensorSampler, CAMERA_DEPTH_STREAM_OFFSET,
};
pub use wheel_encoder::{sample_wheel_encoder, WheelEncoderSpec};
