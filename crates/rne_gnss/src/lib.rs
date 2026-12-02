//! Ray-traced GNSS simulation for Robot Native Engine.
//!
//! `rne_gnss` simulates what a GNSS receiver measures in a built environment:
//!
//! * [`geodesy`] — exact WGS-84 geodetic / ECEF / local ENU conversions.
//! * [`orbit`] — Keplerian orbits and nominal GPS and Galileo constellations.
//! * [`scene`] — buildings and walls as material-tagged boxes, plus ground.
//! * [`time`], [`ephemeris`] — GPS time and broadcast ephemerides that
//!   reproduce the simulated orbits exactly, for external solvers.
//! * [`rinex`] — real broadcast ephemerides from RINEX 3 navigation files
//!   (open IGS data): the sky of a real date and place.
//! * [`rinex_obs`] — real receiver observations (RINEX 3) to set against
//!   the simulated receiver.
//! * [`ionex`] — IGS global ionosphere maps as the true ionosphere.
//! * [`sp3`] — IGS precise orbits and clocks as the true satellite motion.
//! * [`atmosphere`] — Klobuchar ionosphere and Saastamoinen troposphere.
//! * [`raytrace`] — line-of-sight occlusion, multi-bounce specular
//!   reflections (image method), and knife-edge diffraction over box edges,
//!   giving LOS, LOS with multipath, NLOS, diffracted, and blocked receptions.
//! * [`signal`] — GPS L1/L2C and Galileo E1/E5a, antenna gain, DLL and PLL
//!   thermal noise from C/N0, and code and carrier multipath.
//! * [`receiver`] — a seeded receiver that turns the ray trace into
//!   pseudoranges, carrier phases (integer ambiguities, cycle slips), Doppler
//!   and fixes at a set rate and latency.
//! * [`antenna`] — multi-antenna rigs with body-frame lever arms.
//! * [`solver`] — weighted least squares single-point positioning with DOP
//!   and RAIM fault detection and exclusion.
//!
//! Everything is deterministic: time is simulation time, iteration is in
//! satellite-id and box-index order, and noise comes from seeded
//! [`rne_core::DeterministicRng`] streams. The crate does not depend on a
//! renderer, physics backend, ROS 2, or an external GNSS library.

#![deny(missing_docs)]

pub mod antenna;
pub mod atmosphere;
pub mod components;
pub mod ephemeris;
pub mod geodesy;
pub mod ionex;
pub mod mesh;
pub mod orbit;
pub mod raytrace;
pub mod receiver;
pub mod resources;
pub mod rinex;
pub mod rinex_obs;
pub mod scene;
pub mod signal;
pub mod solver;
pub mod sp3;
pub mod systems;
pub mod time;
pub mod unmodelled;

pub use antenna::{AntennaRig, BodyPose, RigAntenna};
pub use atmosphere::{
    saastamoinen_delay_m, AtmosphereConfig, KlobucharParams, SurfaceWeather, GPS_L1_HZ,
};
pub use components::GnssAntenna;
pub use ephemeris::{BroadcastEphemeris, Harmonics, NavigationMessage};
pub use geodesy::{azimuth_elevation, EnuFrame, Geodetic};
pub use ionex::{l1_delay_m_per_tecu, parse_ionex, IonexError, IonexMaps, IONEX_GPS_MINUS_UTC_S};
pub use mesh::{box_triangles, DiffractionEdge, MeshTriangle, TriangleMesh};
pub use orbit::{
    Constellation, GnssSystem, KeplerOrbit, Satellite, SatelliteId, EARTH_ROTATION_RAD_S,
    SPEED_OF_LIGHT_M_S,
};
pub use raytrace::{
    knife_edge_loss_db, trace_satellite, PathKind, Propagation, PropagationPath, TraceConfig,
};
pub use receiver::{
    tracked_path, ClockConfig, FixStatus, GnssEpoch, GnssFix, GnssReceiver, ReceiverConfig,
    ReceiverError, SatelliteObservation, SignalObservation, SignalPath, TrackedPath,
};
pub use resources::GnssEnvironment;
pub use rinex::{
    gnss_time_from_calendar, parse_rinex3_navigation, RinexEphemeris, RinexError, RinexNavigation,
};
pub use rinex_obs::{
    parse_rinex3_observation, ObservationEpoch, RinexObsError, RinexObservations, SatelliteRecord,
};
pub use scene::{
    FacetSource, FoliageVolume, GnssScene, GroundPlane, RayHit, SceneBox, SurfaceMaterial,
};
pub use signal::{PhaseOutageConfig, PhaseSpell, SignalConfig, SignalKind};
pub use solver::{
    chi_square_quantile, solve_position, Dop, PositionSolution, PseudorangeInput, SolveError,
    SolverConfig,
};
pub use sp3::{parse_sp3, PreciseOrbits, Sp3Error, Sp3Sample};
pub use systems::step_gnss_antennas;
pub use time::{GnssTime, SECONDS_PER_WEEK};
pub use unmodelled::{UnmodelledLossConfig, UnmodelledPathConfig};
