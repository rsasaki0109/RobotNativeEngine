//! An `OpenArm` on a cart that runs on the heating pipes between two rows and lifts.
//! The cart also carries a tray for the trusses.

use crate::hand::Stand;
pub(crate) use crate::hand::WRIST;
use crate::limb::{self, gap, Joints, Thick, JOINTS, SPEED_RAD_S};
use rne_math::{Quat, Transform3, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

/// The way to the row that is picked.
pub(crate) const AHEAD: f64 = -FRAC_PI_2;
const YAW: f64 = -1.0;
const ROLL: f64 = -FRAC_PI_2;
/// The shoulder is this far from the middle of the aisle.
pub(crate) const SHOULDER_X: f64 = 0.13;
/// The middle of the tray's floor from the shoulder, and its inner size along the
/// aisle, up and across.
pub(crate) const TRAY: Vec3 = Vec3::new(-0.05, -0.40, 0.46);
pub(crate) const TRAY_M: Vec3 = Vec3::new(0.38, 0.15, 0.50);
pub(crate) const DECK_M: f64 = 0.412;
/// How low and how high the shoulder gets.
pub(crate) const LIFTS: [f64; 2] = [0.70, 1.75];

/// Turns from the arm's own axes, ahead, left and up, to the world's.
pub(crate) fn mount() -> Quat {
    let own = Quat::from_mat3(&rne_math::Mat3::from_cols(
        Vec3::NEG_Z,
        Vec3::NEG_X,
        Vec3::Y,
    ));
    Quat::from_rotation_y(AHEAD + YAW) * own
}

pub(crate) fn links(shoulder: Vec3, joints: &Joints) -> [Transform3; 8] {
    limb::links(shoulder, mount(), joints)
}

/// An arm on its cart, at an instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Posed {
    pub(crate) shoulder: Vec3,
    pub(crate) joints: Joints,
}

impl Posed {
    pub(crate) fn limbs(&self) -> [Thick; 2] {
        limb::limbs(self.shoulder, mount(), &self.joints)
    }
}

/// How little an arm likes to stand so; nothing if it cannot.
fn dislike(joints: &Joints) -> Option<f64> {
    let [(_, elbow, _), fore] = limb::limbs(Vec3::ZERO, mount(), joints);
    let post = mount() * Vec3::new(0.0, 0.17, 0.0);
    let post = (post - Vec3::Y * 0.55, post + Vec3::Y * 0.05);
    // Not into the tray nor the post, nor into the plants to both sides.
    let over = (elbow.z - TRAY.z).abs() < 0.36;
    if elbow.y < if over { -0.28 } else { -0.42 }
        || gap((fore.0, fore.1), post) < 0.10
        || !(-0.27..0.42).contains(&elbow.x)
    {
        return None;
    }
    let near: f64 = JOINTS
        .iter()
        .zip(joints)
        .map(|((_, _, [low, high]), q)| (0.25 - (q - low).min(high - q)).max(0.0).powi(2))
        .sum();
    Some(4.0 * near + 1.5 * (elbow.x - 0.15).max(0.0) + 0.3 * elbow.y.max(0.0))
}

/// An arm that brings the hand from stand to stand, each time with the joints nearest to
/// those before that will do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Follow {
    swing: f64,
    pub(crate) joints: Joints,
}

fn all<'a>(
    shoulder: Vec3,
    hand: &Stand,
    swings: impl Iterator<Item = f64> + 'a,
) -> impl Iterator<Item = (f64, Follow)> + 'a {
    let base = mount().inverse();
    let wrist = base * (hand.pose().transform_point(WRIST) - shoulder);
    let turned = base * hand.rotation() * Quat::from_rotation_z(ROLL);
    swings.flat_map(move |swing| {
        limb::joints(wrist, turned, swing)
            .into_iter()
            .flatten()
            .filter_map(move |joints| Some((dislike(&joints)?, Follow { swing, joints })))
    })
}

fn around() -> impl Iterator<Item = f64> {
    (0..72).map(|k| TAU * f64::from(k) / 72.0)
}

impl Follow {
    pub(crate) fn posed(&self, shoulder: Vec3) -> Posed {
        Posed {
            shoulder,
            joints: self.joints,
        }
    }

    /// Ways to begin, those that the arm likes best first, one of each kind.
    pub(crate) fn begin(shoulder: Vec3, hand: &Stand) -> Vec<Self> {
        let mut found: Vec<(f64, Self)> = all(shoulder, hand, around()).collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut kinds: Vec<Self> = Vec::new();
        for (_, arm) in found {
            let far = |other: &Self| {
                let apart = arm.joints.iter().zip(&other.joints);
                apart.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
            };
            if kinds.iter().all(|other| far(other) > 0.6) {
                kinds.push(arm);
            }
        }
        kinds.truncate(4);
        kinds
    }

    /// The next joints, `after_s` later. Nothing if the arm cannot follow.
    pub(crate) fn go(&mut self, shoulder: Vec3, hand: &Stand, after_s: f64) -> Option<()> {
        const BY: [f64; 13] = [
            0.0, 0.002, -0.002, 0.008, -0.008, 0.02, -0.02, 0.06, -0.06, 0.15, -0.15, 0.3, -0.3,
        ];
        let (from, swing) = (self.joints, self.swing);
        let far = |q: &Joints| -> f64 { q.iter().zip(&from).map(|(a, b)| (a - b).powi(2)).sum() };
        let (_, next) = all(shoulder, hand, BY.into_iter().map(move |by| swing + by))
            .map(|(dislike, next)| (far(&next.joints) + 0.004 * dislike, next))
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        let turned = next.joints.iter().zip(&from).map(|(a, b)| (a - b).abs());
        if turned
            .zip(&SPEED_RAD_S)
            .any(|(by, most)| by > *most * after_s)
        {
            return None;
        }
        *self = next;
        Some(())
    }
}

/// A way of the hand: where it is to be, where the shoulder is then, and how long it
/// takes to get there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Way {
    pub(crate) stand: Stand,
    pub(crate) shoulder: Vec3,
    pub(crate) took_s: f64,
}

/// Starts and stops gently.
pub(crate) fn gently(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * t * (t * (6.0 * t - 15.0) + 10.0)
}

impl Way {
    pub(crate) fn toward(&self, to: &Self, time_s: f64) -> (Stand, Vec3) {
        let part = gently(time_s / to.took_s);
        (
            self.stand.toward(&to.stand, part),
            self.shoulder.lerp(to.shoulder, part),
        )
    }
}

/// Steps of the arm in a second.
pub(crate) const ARM_HZ: f64 = 50.0;

/// Whether an arm that begins so can go along these ways.
pub(crate) fn follows(mut arm: Follow, ways: &[Way]) -> Option<Follow> {
    for pair in ways.windows(2) {
        let steps = (pair[1].took_s * ARM_HZ).round();
        for k in 1..=steps as usize {
            let (stand, shoulder) = pair[0].toward(&pair[1], k as f64 / ARM_HZ);
            arm.go(shoulder, &stand, 1.0 / ARM_HZ)?;
        }
    }
    Some(arm)
}
