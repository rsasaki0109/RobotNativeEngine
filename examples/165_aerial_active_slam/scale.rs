//! The distances the mission works in: an apartment's (the default) or a
//! city block's (`--city`). Everything else is the same code at either
//! scale.

use std::sync::OnceLock;

/// What makes one next-best view better than another. Both count the new
/// voxels a view promises, less where there is little to track.
#[derive(Clone, Copy, Debug)]
pub(crate) enum ViewScore {
    /// The voxels, less this many for every metre of the way there.
    PerMetre(f64),
    /// The voxels over the length of the way there plus this many metres:
    /// voxels for the time spent, with the flight a view costs however near
    /// it is (speeding up, braking and turning to it).
    Rate {
        /// Metres added to every way.
        overhead_m: f64,
    },
}

impl ViewScore {
    /// The score of a view worth `voxels` at the end of `path_m` metres.
    pub(crate) fn of(self, voxels: f64, path_m: f64) -> f64 {
        match self {
            Self::PerMetre(weight) => voxels - weight * path_m,
            Self::Rate { overhead_m } => voxels / (path_m + overhead_m),
        }
    }
}

/// Lengths, speeds and counts that change with the place flown in.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Scale {
    /// Map voxel edge (m).
    pub(crate) voxel_m: f64,
    /// Flying space keeps this many voxels from occupied and unknown ones.
    pub(crate) clearance_voxels: u8,
    /// Candidate views: every this many voxels across, at these heights
    /// above the map's floor, within this distance of the drone.
    pub(crate) candidate_step: usize,
    pub(crate) candidate_heights_m: &'static [f64],
    pub(crate) candidate_radius_m: f64,
    /// Views stay this many voxels inside the map's sides: the flying ends
    /// there, and the estimate can be off by some tenths of a metre.
    pub(crate) candidate_edge_voxels: usize,
    /// The depth camera's and the planner's range (m).
    pub(crate) range_m: f64,
    /// Candidate rays start this far out.
    pub(crate) camera_clear_m: f64,
    /// A view must see this many frontier voxels.
    pub(crate) min_gain_voxels: usize,
    /// How views are compared, unless `--nbv-weight` is given.
    pub(crate) view_score: ViewScore,
    /// A meeting that is due waits while the next view scores at least this
    /// (by `view_score`); infinite: it never waits.
    pub(crate) meeting_waits_score: f64,
    /// Drones keep their views and landing sites this far (m) from each
    /// other.
    pub(crate) separation_m: f64,
    /// Drones give way to each other in flight to stay this far (m) apart,
    /// centre to centre ([`crate::avoid`]).
    pub(crate) keep_apart_m: f64,
    /// Views this close (m) to one already chosen are not chosen again.
    pub(crate) tried_radius_m: f64,
    /// Paths may leave flying space this close to their start.
    pub(crate) escape_m: f64,
    /// A landing site is flat over this radius and free this high above.
    pub(crate) landing_radius_voxels: i64,
    pub(crate) landing_headroom_voxels: usize,
    /// Stereo baseline (m).
    pub(crate) baseline_m: f64,
    /// The body's and the legs' radius (m), and how high the body rests
    /// above what it stands on.
    pub(crate) drone_radius_m: f64,
    pub(crate) legs_radius_m: f64,
    pub(crate) rest_height_m: f64,
    /// Take-off height above the pad.
    pub(crate) takeoff_m: f64,
    /// Path following: the carrot's lead, arrival tolerance and where the
    /// drone turns to the view's heading.
    pub(crate) lookahead_m: f64,
    pub(crate) arrive_m: f64,
    pub(crate) face_goal_m: f64,
    /// The descent aims this far below the landing site's height in the
    /// map, so it ends on touchdown where the map's voxels are coarse.
    pub(crate) descend_below_m: f64,
    /// Radius of the map region marked occupied where the drone bumped.
    pub(crate) bump_radius_m: f64,
    /// A view not reached in this long is abandoned.
    pub(crate) view_timeout_s: f64,
    /// Flight limits: horizontal and climb speed, acceleration, how fast it
    /// turns, tilt.
    pub(crate) speed_m_s: f64,
    pub(crate) climb_m_s: f64,
    /// How fast it comes down to land until it is `slow_above_site_m` over
    /// the site, and at `climb_m_s` from there.
    pub(crate) descent_m_s: f64,
    pub(crate) slow_above_site_m: f64,
    pub(crate) acceleration_m_s2: f64,
    pub(crate) yaw_rate_rad_s: f64,
    pub(crate) tilt_rad: f64,
    /// Ground truth: triangle sample spacing and collision cell (m).
    pub(crate) sample_m: f64,
    pub(crate) fine_m: f64,
    /// Ground truth: the heights the observable surface is seen from, and
    /// the grid it is seen from (voxels).
    pub(crate) observe_heights_m: (f64, f64),
    pub(crate) observe_step: usize,
    /// The space over the pad taken to be clear before the camera has seen
    /// it: radius, and bottom and top above the ground (m).
    pub(crate) pad_clear_m: (f64, f64, f64),
    /// Whether pixels that saw nothing in range clear the space they look
    /// through (the sky outdoors).
    pub(crate) clear_misses: bool,
    /// What the camera sees where nothing is, and how far it draws (m).
    pub(crate) sky_rgba: [f32; 4],
    pub(crate) far_m: f64,
    /// Farthest stereo point (m) visloc-rs fits a loop's relative pose to
    /// (`--loop-depth`; `None` keeps the server's 8 m).
    pub(crate) loop_depth_m: Option<f64>,
    /// Fit loops to point-to-ray angles within this many degrees
    /// (`--loop-pointwise`; `None` keeps the server's rigid point fit).
    pub(crate) loop_pointwise_deg: Option<f64>,
    /// Weigh a loop as if its noise were this much of the server's own
    /// (`--loop-sigma-scale`), dropped at the same residual. What a drone
    /// matches over a city is some 50 m away, where a loop's pose can turn by
    /// a degree and shift by a metre and still fit, and the loops of one
    /// frame shift the same way (`None` keeps the server's weight).
    pub(crate) loop_sigma_scale: Option<f64>,
    /// Leave out a loop off the VIO by more than this in roll and pitch
    /// (`--loop-tilt`, degrees): the VIO is within 0.05 there, so the loop
    /// is wrong, in yaw and position too (`None` keeps every loop).
    pub(crate) loop_tilt_deg: Option<f64>,
    /// Leave out a loop off the VIO by more than this in yaw (`--loop-yaw`,
    /// degrees): over a city the VIO is within 0.2 there for a whole flight,
    /// and loops are off by about a degree (`None` keeps every loop).
    pub(crate) loop_yaw_deg: Option<f64>,
    /// How far the pose graph lets the VIO turn between two keyframes
    /// (`--odometry-yaw-sigma`, degrees; `None` keeps the server's 0.2,
    /// which a few loops can turn a flight by half a degree against).
    pub(crate) odometry_yaw_sigma_deg: Option<f64>,
    /// Ask visloc-rs to leave out tracks that move against the IMU's
    /// prediction (`--moving-tracks`): traffic in view.
    pub(crate) moving_tracks: bool,
    /// Active loop closure: every this many metres flown (on the
    /// estimate), fly back to an earlier view to let visloc-rs recognise
    /// the place; hold there at most this long.
    pub(crate) revisit_after_m: f64,
    /// The longest way back to go for an older view rather than a nearer.
    pub(crate) revisit_reach_m: f64,
    pub(crate) revisit_hold_s: f64,
    /// Whether a drone flies past a view it goes on exploring from, the next
    /// one chosen on the way, turns to that at once, and in time to face it
    /// on arrival. Otherwise it stops at each.
    pub(crate) fly_past: bool,
}

/// Inside the `ReplicaCAD` apartment.
pub(crate) const APARTMENT: Scale = Scale {
    voxel_m: 0.1,
    clearance_voxels: 3,
    candidate_step: 4,
    candidate_heights_m: &[0.7, 1.1, 1.5],
    candidate_radius_m: f64::INFINITY,
    candidate_edge_voxels: 0,
    range_m: 4.0,
    camera_clear_m: 0.3,
    min_gain_voxels: 30,
    view_score: ViewScore::PerMetre(15.0),
    meeting_waits_score: f64::INFINITY,
    separation_m: 1.0,
    keep_apart_m: 0.8,
    tried_radius_m: 0.3,
    escape_m: 0.5,
    landing_radius_voxels: 2,
    landing_headroom_voxels: 6,
    baseline_m: 0.06,
    drone_radius_m: 0.15,
    legs_radius_m: 0.08,
    rest_height_m: 0.12,
    takeoff_m: 1.0,
    lookahead_m: 0.35,
    arrive_m: 0.15,
    face_goal_m: 0.6,
    descend_below_m: 0.02,
    bump_radius_m: 0.15,
    view_timeout_s: 40.0,
    speed_m_s: 0.7,
    climb_m_s: 0.4,
    descent_m_s: 0.4,
    slow_above_site_m: 0.0,
    acceleration_m_s2: 1.5,
    yaw_rate_rad_s: 0.8,
    tilt_rad: 0.3,
    sample_m: 0.03,
    fine_m: 0.05,
    observe_heights_m: (0.45, 2.05),
    observe_step: 5,
    pad_clear_m: (0.6, 0.1, 1.7),
    clear_misses: false,
    sky_rgba: [0.05, 0.06, 0.08, 1.0],
    far_m: 100.0,
    loop_depth_m: None,
    loop_pointwise_deg: None,
    loop_sigma_scale: None,
    loop_tilt_deg: None,
    loop_yaw_deg: None,
    odometry_yaw_sigma_deg: None,
    moving_tracks: false,
    revisit_after_m: f64::INFINITY,
    revisit_reach_m: f64::INFINITY,
    revisit_hold_s: 4.0,
    fly_past: false,
};

/// Over a city block: a larger drone among buildings.
pub(crate) const CITY: Scale = Scale {
    voxel_m: 1.0,
    clearance_voxels: 3,
    candidate_step: 6,
    candidate_heights_m: &[8.0, 14.0, 20.0, 28.0],
    candidate_radius_m: 70.0,
    candidate_edge_voxels: 2,
    range_m: 35.0,
    camera_clear_m: 2.0,
    min_gain_voxels: 30,
    view_score: ViewScore::Rate { overhead_m: 12.0 },
    meeting_waits_score: 14.0,
    separation_m: 10.0,
    keep_apart_m: 6.0,
    tried_radius_m: 4.0,
    escape_m: 3.0,
    landing_radius_voxels: 2,
    landing_headroom_voxels: 6,
    baseline_m: 0.6,
    drone_radius_m: 0.5,
    legs_radius_m: 0.25,
    rest_height_m: 0.3,
    takeoff_m: 8.0,
    lookahead_m: 3.4,
    arrive_m: 1.0,
    face_goal_m: 5.0,
    descend_below_m: 1.5,
    bump_radius_m: 1.0,
    view_timeout_s: 60.0,
    speed_m_s: 4.0,
    climb_m_s: 1.5,
    descent_m_s: 3.0,
    slow_above_site_m: 6.0,
    acceleration_m_s2: 2.5,
    yaw_rate_rad_s: 1.2,
    tilt_rad: 0.35,
    sample_m: 0.12,
    fine_m: 0.25,
    observe_heights_m: (6.0, 30.0),
    observe_step: 4,
    pad_clear_m: (5.0, 0.5, 14.0),
    clear_misses: true,
    sky_rgba: [0.55, 0.68, 0.85, 1.0],
    far_m: 400.0,
    loop_depth_m: Some(60.0),
    loop_pointwise_deg: Some(0.5),
    loop_sigma_scale: Some(2.0),
    loop_tilt_deg: Some(0.2),
    loop_yaw_deg: Some(0.3),
    odometry_yaw_sigma_deg: Some(0.02),
    moving_tracks: true,
    revisit_after_m: 330.0,
    revisit_reach_m: 105.0,
    revisit_hold_s: 6.0,
    fly_past: true,
};

static SCALE: OnceLock<Scale> = OnceLock::new();

/// Sets the scale once, before anything uses it.
pub(crate) fn set(scale: Scale) {
    assert!(SCALE.set(scale).is_ok(), "the scale is set once");
}

/// The scale in use: [`APARTMENT`] unless [`set`] said otherwise.
pub(crate) fn scale() -> &'static Scale {
    SCALE.get_or_init(|| APARTMENT)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rate_puts_leftovers_off_for_a_big_view_farther_on() {
        // A leftover next door against a large unseen area 40 m away.
        let (leftover, far) = ((100.0, 3.0), (600.0, 40.0));
        let prefers_far =
            |score: ViewScore| score.of(far.0, far.1) > score.of(leftover.0, leftover.1);
        assert!(!prefers_far(ViewScore::PerMetre(15.0)));
        assert!(prefers_far(CITY.view_score));
    }

    #[test]
    fn of_two_equal_views_the_nearer_is_better() {
        for score in [APARTMENT.view_score, CITY.view_score] {
            assert!(score.of(200.0, 5.0) > score.of(200.0, 6.0));
            assert!(score.of(201.0, 5.0) > score.of(200.0, 5.0));
        }
    }
}
