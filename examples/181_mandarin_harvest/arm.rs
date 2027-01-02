//! The arm behind the hand: an OpenArm v2.0 with its true lengths and joint
//! limits, upright on a deck that drives and lifts.

use crate::hand::GRIP;
use crate::limb::{self, gap, Joints, Thick, JOINTS, SPEED_RAD_S};
use crate::pick::{into_crate, Pick, Stand, ARM_TURN, ROLLS_BACK_M};
use crate::tree::{Tree, STIFF_M};
use rne_math::{Quat, Transform3, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

/// The wrist from the camera of the hand, and how the hand is rolled on it.
pub(crate) const WRIST: Vec3 = Vec3::new(0.0, -0.078, 0.08);
const ROLL: f64 = -FRAC_PI_2;
/// The arm looks a little to the right of the way the deck does, where the
/// crate is.
const YAW: f64 = -0.5;
/// The middle of the crate's floor from the shoulder; it is turned across.
const CRATE_AT: Vec3 = Vec3::new(0.40, -0.58, 0.0);
/// The deck is as far under the shoulder, and is not lower than this.
pub(crate) const DECK_M: f64 = 0.592;
const LOWEST_M: f64 = 0.30;

/// Turns from the arm's own axes, ahead, left and up, to the world's.
pub(crate) fn mount() -> Quat {
    let own = Quat::from_mat3(&rne_math::Mat3::from_cols(
        Vec3::NEG_Z,
        Vec3::NEG_X,
        Vec3::Y,
    ));
    Quat::from_rotation_y(YAW) * own
}

/// The crate on the deck whose arm has its shoulder here.
pub(crate) fn crate_on(shoulder: Vec3) -> Transform3 {
    Transform3 {
        translation: shoulder + CRATE_AT,
        rotation: Quat::from_rotation_y(-FRAC_PI_2),
        scale: Vec3::ONE,
    }
}

/// Places of base, links 1 to 6 and hand, by the shoulder and the joints.
pub(crate) fn links(shoulder: Vec3, joints: &Joints) -> [Transform3; 8] {
    limb::links(shoulder, mount(), joints)
}

/// The joints that bring the hand here with the elbow swung by this much.
fn joints(shoulder: Vec3, hand: &Stand, swing: f64) -> [Option<Joints>; 2] {
    let base = mount().inverse();
    let wrist = base * (hand.pose().transform_point(WRIST) - shoulder);
    let turned = base * hand.rotation() * Quat::from_rotation_z(ROLL);
    limb::joints(wrist, turned, swing)
}

/// Upper arm and forearm.
pub(crate) fn limbs(shoulder: Vec3, joints: &Joints) -> [Thick; 2] {
    limb::limbs(shoulder, mount(), joints)
}

/// The hand with its camera, as thick lines.
fn hand_lines(hand: &Stand, half_gap_m: f64) -> [Thick; 5] {
    let x = half_gap_m + 0.012;
    let line = |a: [f64; 3], b: [f64; 3], r: f64| {
        let at = |p| hand.pose().transform_point(Vec3::from_array(p));
        (at(a), at(b), r)
    };
    [
        line([x, GRIP.y, -0.143], [x, -0.062, -0.070], 0.010),
        line([-x, GRIP.y, -0.143], [-x, -0.062, -0.070], 0.010),
        line([-0.05, -0.078, -0.018], [0.05, -0.078, -0.018], 0.026),
        line([0.0, -0.030, -0.075], [0.0, -0.040, -0.035], 0.012),
        line([0.0, 0.0, 0.022], WRIST.to_array(), 0.022),
    ]
}

/// An arm on its deck, at an instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Posed {
    pub(crate) shoulder: Vec3,
    pub(crate) joints: Joints,
}

impl Posed {
    /// Hand, arm, and the edges of deck and crate as thick lines, the fingers first.
    pub(crate) fn lines(&self, hand: &Stand, half_gap_m: f64) -> Vec<Thick> {
        let mut lines = hand_lines(hand, half_gap_m).to_vec();
        lines.extend(limbs(self.shoulder, &self.joints));
        for (left, right, y, front, r) in [
            (-0.25, 0.59, -DECK_M, -0.20, 0.05),
            (0.25, 0.55, CRATE_AT.y + 0.26, -0.22, 0.03),
        ] {
            let corner = |x: f64, z: f64| self.shoulder + Vec3::new(x, y, z);
            lines.push((corner(left, front), corner(right, front), r));
            lines.push((corner(left, front), corner(left, 0.25), r));
            lines.push((corner(right, front), corner(right, 0.25), r));
        }
        lines
    }

    /// Whether any of it touches wood that does not give way.
    pub(crate) fn touches_wood(&self, hand: &Stand, half_gap_m: f64, tree: &Tree) -> bool {
        let lines = self.lines(hand, half_gap_m);
        let wood = tree.lines.iter().filter(|(_, _, r)| *r >= STIFF_M);
        wood.into_iter().any(|(from, to, thick)| {
            lines
                .iter()
                .any(|(a, b, r)| gap((*a, *b), (*from, *to)) < r + thick)
        })
    }
}

/// How little an arm likes to stand so; nothing if it cannot.
fn dislike(joints: &Joints) -> Option<f64> {
    let limbs = limbs(Vec3::ZERO, joints);
    let (_, elbow, _) = limbs[0];
    // Not into its crate, nor into its post.
    let over = |p: Vec3| (0.17..0.64).contains(&p.x) && (-0.31..0.31).contains(&p.z);
    let post = mount() * Vec3::new(0.0, 0.17, 0.0);
    let post = (post - Vec3::Y * 0.55, post + Vec3::Y * 0.05);
    let low = if over(elbow) { -0.22 } else { -0.52 };
    if elbow.y < low || gap((limbs[1].0, limbs[1].1), post) < 0.10 {
        return None;
    }
    let near: f64 = JOINTS
        .iter()
        .zip(joints)
        .map(|((_, _, [low, high]), q)| {
            let left = (q - low).min(high - q);
            (0.25 - left).max(0.0).powi(2)
        })
        .sum();
    // The elbow stays out of the tree, which is ahead.
    Some(4.0 * near + 1.5 * (-elbow.z).max(0.0) + 0.3 * (elbow.y + 0.05).max(0.0))
}

const SWINGS: usize = 72;

/// All ways in which an arm can bring the hand here with the elbow swung by one of
/// these: how little it likes each, the swing, and the joints.
fn all<'a>(
    shoulder: Vec3,
    hand: &'a Stand,
    swings: impl Iterator<Item = f64> + 'a,
) -> impl Iterator<Item = (f64, f64, Joints)> + 'a {
    swings.flat_map(move |swing| {
        joints(shoulder, hand, swing)
            .into_iter()
            .flatten()
            .filter_map(move |q| Some((dislike(&q)?, swing, q)))
    })
}

fn around() -> impl Iterator<Item = f64> {
    (0..SWINGS).map(|k| TAU * k as f64 / SWINGS as f64)
}

/// An arm that brings the hand from stand to stand, each time with the joints
/// nearest to those before that will do.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Follow {
    swing: f64,
    pub(crate) joints: Joints,
}

impl Follow {
    /// Begins as the arm likes it best.
    pub(crate) fn begin(shoulder: Vec3, hand: &Stand) -> Option<Self> {
        all(shoulder, hand, around())
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, swing, joints)| Self { swing, joints })
    }

    /// The next joints, a moment later. Nothing if the arm cannot follow.
    pub(crate) fn go(&mut self, shoulder: Vec3, hand: &Stand) -> Option<Joints> {
        const BY: [f64; 13] = [
            0.0, 0.002, -0.002, 0.008, -0.008, 0.02, -0.02, 0.06, -0.06, 0.15, -0.15, 0.3, -0.3,
        ];
        let (from, swing) = (self.joints, self.swing);
        let far = |q: &Joints| -> f64 { q.iter().zip(&from).map(|(a, b)| (a - b).powi(2)).sum() };
        let (_, swing, next) = all(shoulder, hand, BY.into_iter().map(move |by| swing + by))
            .map(|(dislike, swing, q)| (far(&q) + 0.004 * dislike, swing, q))
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        if next.iter().zip(&from).any(|(a, b)| (a - b).abs() > 0.5) {
            return None;
        }
        *self = Self {
            swing,
            joints: next,
        };
        Some(next)
    }
}

/// Whether an arm with its shoulder here can bring the hand along these stands.
pub(crate) fn follows(shoulder: Vec3, ways: &[Stand]) -> Option<f64> {
    // First the stands themselves: that is quick.
    for way in ways {
        all(shoulder, way, around()).next()?;
    }
    let mut arm = Follow::begin(shoulder, &ways[0])?;
    let mut most: f64 = 0.0;
    for pair in ways.windows(2) {
        let steps = ((pair[1].at - pair[0].at).length() / 0.02)
            .max((pair[1].dip - pair[0].dip).abs() / 0.08)
            .max((pair[1].turn - pair[0].turn).abs() / 0.08)
            .ceil()
            .max(1.0);
        for k in 1..=steps as usize {
            let q = arm.go(shoulder, &pair[0].toward(&pair[1], k as f64 / steps))?;
            most = most.max(dislike(&q)?);
        }
    }
    Some(most)
}

/// Where to put the shoulder for a hand that goes along these stands and back, and
/// brings the `crated`th fruit into the crate. It stays where it is, or near, if that
/// will do. With a `home`, a stand and the shoulder there, the hand comes from it and
/// goes back to it as the deck drives. `rides` has the last word.
pub(crate) fn station(
    now: Option<Vec3>,
    ways: &[Stand],
    crated: usize,
    home: Option<(Stand, Vec3)>,
    rides: impl Fn(Vec3) -> bool,
) -> Option<Vec3> {
    /// So many of the places that look good are tried.
    const TRIED: usize = 60;
    let can = |shoulder: Vec3| {
        if shoulder.y - DECK_M < LOWEST_M {
            return None;
        }
        // From the shoulder, all goes straight while the deck drives.
        let home = home.map(|(stand, at)| Stand {
            at: stand.at + shoulder - at,
            ..stand
        });
        let mut all: Vec<Stand> = home.into_iter().collect();
        all.extend(ways);
        all.extend(ways.iter().rev().skip(1));
        if let Some(out) = all.last().copied().filter(|_| ways.len() > 1) {
            all.push(Stand {
                at: out.at - Vec3::Z * ROLLS_BACK_M,
                ..out
            });
        }
        all.extend(into_crate(crated, &crate_on(shoulder), ARM_TURN));
        all.extend(home);
        follows(shoulder, &all)
    };
    if let Some(now) = now {
        let steps = [0.0, 0.04, -0.04, 0.08, -0.08];
        let mut near: Vec<Vec3> = Vec::new();
        for x in steps {
            for y in steps {
                near.extend(steps.map(|z| Vec3::new(x, y, z)));
            }
        }
        near.sort_by(|a, b| a.length().total_cmp(&b.length()));
        let mut near = near.into_iter().map(|by| now + by);
        if let Some(found) = near.find(|at| can(*at).is_some() && rides(*at)) {
            return Some(found);
        }
    }
    let last = ways.last()?;
    let grip = last.pose().transform_point(GRIP);
    let mut found: Vec<(f64, Vec3)> = Vec::new();
    for x in [-0.32, -0.24, -0.16, -0.08, 0.0, 0.08, 0.16] {
        for y in [-0.16, -0.08, 0.0, 0.08, 0.16, 0.24, 0.32, 0.40] {
            for z in [0.40, 0.45, 0.50, 0.55, 0.60, 0.65] {
                let shoulder = grip + Vec3::new(x, y, z);
                found.extend(can(shoulder).map(|cost| (cost - 0.6 * z, shoulder)));
            }
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut found = found.into_iter().map(|(_, at)| at).take(TRIED);
    found.find(|at| rides(*at))
}

/// What an arm does in one pick.
#[derive(Clone, Debug)]
pub(crate) struct Ride {
    /// The arm at every 50th of a second.
    pub(crate) steps: Vec<Posed>,
    /// As it ends, to go on from there.
    pub(crate) end: Follow,
}

pub(crate) const RIDE_HZ: f64 = 50.0;

impl Ride {
    /// Follows the hand of this pick until then. Nothing if the arm cannot, or only
    /// faster than its joints turn.
    pub(crate) fn of(pick: &Pick, from: Option<Follow>, until_s: f64) -> Option<Self> {
        let mut arm = match from {
            Some(arm) => arm,
            None => Follow::begin(pick.shoulder(0.0)?, &pick.at(0.0).stand)?,
        };
        let mut steps = Vec::new();
        for k in 0..=(until_s * RIDE_HZ).round() as usize {
            let time_s = k as f64 / RIDE_HZ;
            let shoulder = pick.shoulder(time_s)?;
            let before = arm.joints;
            let joints = arm.go(shoulder, &pick.at(time_s).stand)?;
            let turned = joints
                .iter()
                .zip(&before)
                .map(|(a, b)| (a - b).abs() * RIDE_HZ);
            if turned.zip(&SPEED_RAD_S).any(|(speed, most)| speed > *most) {
                return None;
            }
            steps.push(Posed { shoulder, joints });
        }
        Some(Self { steps, end: arm })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pick::{Outcome, Way};

    #[test]
    fn the_joints_bring_the_hand_where_it_is_to_be() {
        let hand = Stand {
            at: Vec3::new(0.1, 1.2, 0.7),
            turn: 0.2,
            dip: 0.2,
        };
        let shoulder = Vec3::new(0.0, 1.05, 1.1);
        let want = hand.pose();
        let mut count = 0;
        for (_, _, q) in all(shoulder, &hand, around()) {
            let last = links(shoulder, &q)[7];
            let wrist = want.transform_point(WRIST);
            assert!((last.translation - wrist).length() < 1.0e-9);
            let turned = want.rotation * Quat::from_rotation_z(ROLL);
            for axis in [Vec3::X, Vec3::Y] {
                assert!((last.rotation * axis - turned * axis).length() < 1.0e-7);
            }
            count += 1;
        }
        println!("{count} ways");
        assert!(count > 3);
    }

    #[test]
    fn the_joints_are_those_of_the_model() {
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/robots/openarm_description/openarm_v2_right.rne.urdf");
        let text = std::fs::read_to_string(file).expect("the model");
        let numbers = |part: &str, name: &str| -> Vec<f64> {
            let from = part.find(&format!("{name}=\"")).expect(name) + name.len() + 2;
            let value = &part[from..];
            let value = &value[..value.find('"').expect("an end")];
            value
                .split(' ')
                .map(|x| x.parse().expect("a number"))
                .collect()
        };
        for (k, (at, axis, [low, high])) in JOINTS.iter().enumerate() {
            let name = format!("<joint name=\"openarm_right_joint{}\"", k + 1);
            let part = &text[text.find(&name).expect("a joint")..];
            let part = &part[..part.find("</joint>").expect("an end")];
            let axis_part = &part[part.find("<axis").expect("an axis")..];
            let close = |a: &[f64], b: &[f64]| {
                assert_eq!(a.len(), b.len());
                assert!(
                    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1.0e-5),
                    "{a:?} {b:?}"
                );
            };
            close(&numbers(part, "xyz"), at);
            close(&numbers(axis_part, "xyz"), axis);
            close(&numbers(part, "lower"), &[*low]);
            close(&numbers(part, "upper"), &[*high]);
            close(&numbers(part, "velocity"), &[SPEED_RAD_S[k]]);
        }
    }

    /// The hand goes to a fruit as `pick_by_eye.py` has it go.
    pub(crate) fn ways(at: Vec3, turn: f64, dip: f64) -> Vec<Stand> {
        let grip = Stand::holding(at, turn, dip);
        [
            [0.07, 0.0, 0.34],
            [-0.05, 0.03, 0.25],
            [0.0, 0.0, 0.16],
            [0.0, 0.0, 0.06],
            [0.0; 3],
        ]
        .map(|by| Stand {
            at: grip.at + grip.rotation() * Vec3::from_array(by),
            ..grip
        })
        .to_vec()
    }

    #[test]
    fn the_arm_picks_from_all_sides_and_gets_into_its_crate() {
        let tree = Tree::grow(3);
        let (mut cannot, mut most) = (0, [0.0_f64; 7]);
        let mut count = 0;
        for (n, at) in [[0.0, 1.0, 0.6], [0.4, 0.8, 0.5], [-0.6, 1.45, 0.5]]
            .iter()
            .enumerate()
        {
            for turn in [-0.45, 0.0, 0.45] {
                for dip in [0.1, 0.32] {
                    count += 1;
                    let ways = ways(Vec3::from_array(*at), turn, dip);
                    let look = Stand {
                        at: Vec3::new(0.35, 1.25 + 0.1 * n as f64, 1.42),
                        turn: -0.09,
                        dip: 0.25,
                    };
                    let first = Way {
                        stand: look,
                        took_s: 0.8,
                        shoulder: station(None, &[look], 0, None, |_| true),
                        open: false,
                    };
                    assert!(first.shoulder.is_some());
                    let came = Outcome {
                        fruit: 0,
                        cuts: true,
                        holds: true,
                        struck: 0,
                    };
                    let ride = |shoulder: Vec3| {
                        let mut all = vec![first];
                        all.extend(ways.iter().enumerate().map(|(k, stand)| Way {
                            open: false,
                            stand: *stand,
                            took_s: if k == 0 { 4.5 } else { 0.8 },
                            shoulder: Some(shoulder),
                        }));
                        let pick = Pick::along(&tree, &all, (Some(came), true), first, n);
                        Ride::of(&pick, None, pick.long_s)
                    };
                    let home = first.shoulder.map(|at| (look, at));
                    let found = station(None, &ways, n, home, |at| ride(at).is_some());
                    let Some(ride) = found.and_then(ride) else {
                        println!("cannot: {at:?} {turn} {dip}");
                        cannot += 1;
                        continue;
                    };
                    for pair in ride.steps.windows(2) {
                        for (k, most) in most.iter_mut().enumerate() {
                            let by = pair[1].joints[k] - pair[0].joints[k];
                            *most = most.max(by.abs() * RIDE_HZ);
                        }
                    }
                }
            }
        }
        println!("{cannot} cannot of {count}; fastest {most:.2?} rad/s");
        // The deck does not get low enough for some at 0.8 m.
        assert!(cannot <= 5);
    }
}
