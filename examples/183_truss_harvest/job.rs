//! The work of the arm: from stand to stand, closing the jaws, cutting, and laying the
//! truss into the tray, while the trusses swing.

use crate::arm::{follows, gently, Follow, Posed, Way, AHEAD, ARM_HZ, LIFTS, SHOULDER_X};
use crate::arm::{TRAY, TRAY_M};
use crate::farm::{crosses, off_hold, Farm, Rig, BLADES_UP_M, ZONE};
use crate::hand::{Stand, JAWS_Z, OPEN_M};
use crate::limb::{gap, Thick};
use crate::plant::Truss;
use crate::vine::{run, Held, Hull, Tray, STEP_S};
use rne_math::Vec3;

/// Jaws that are shut, or that hold a stalk.
const SHUT_M: f64 = 0.0015;
/// Each jaw presses this hard; two jaws hold by friction.
const JAWS_N: f64 = 10.0;
const JAWS_FRICTION: f64 = 0.5;
const HAND_M_S: f64 = 0.40;
const CART_M_S: f64 = 0.30;
/// Gutter, slab and cubes of the row: middle and radius of the edge toward the aisle.
const GUTTER: [[f64; 3]; 3] = [
    [0.695, 0.545, 0.025],
    [0.752, 0.615, 0.042],
    [0.80, 0.705, 0.045],
];

fn gutter() -> impl Iterator<Item = Thick> {
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    GUTTER
        .into_iter()
        .map(move |[x, y, r]| (at(x, y, -12.0), at(x, y, 2.0), r))
}

/// All that moves, at an instant.
#[derive(Clone, Debug)]
pub(crate) struct Snap {
    pub(crate) rig: Rig,
    /// Trusses that are not where they grew.
    pub(crate) moved: Vec<(usize, Truss)>,
    pub(crate) doing: &'static str,
}

/// What became of one closing of the jaws.
#[derive(Clone, Debug, Default)]
pub(crate) struct Came {
    /// The truss that was held, and whether all of it was ripe, or red at least.
    pub(crate) truss: Option<usize>,
    pub(crate) ripe: bool,
    pub(crate) red: bool,
    /// From the best place to hold that truss, as the hand sees it.
    pub(crate) off_m: Option<Vec3>,
    pub(crate) cut: bool,
    /// Other things between the blades.
    pub(crate) also_cut: Vec<&'static str>,
    pub(crate) in_tray: bool,
    /// Hardest pulls on the jaws, and presses on fruits that stay and that came along.
    pub(crate) holds_n: f64,
    pub(crate) pressed_n: f64,
    pub(crate) own_pressed_n: f64,
}

/// The arm at its work.
#[derive(Debug)]
pub(crate) struct Job {
    pub(crate) arm: Option<(Follow, Way)>,
    /// Where the hand looked from first, and the shoulder then.
    home: Option<(Stand, Vec3)>,
    half_gap_m: f64,
    blades_m: f64,
    /// How it came from where it looked: the arm, and half the gap of the jaws.
    came_by: Vec<(Follow, Way, f64)>,
    /// How many trusses lie in each lane of the tray, and which is next.
    lies: [usize; 3],
    lane: usize,
    pub(crate) time_s: f64,
    /// Hardest press on a fruit that stays, and pull on the jaws, since last asked.
    pressed_n: f64,
    holds_n: f64,
    /// Snaps are kept so often, if at all.
    film_hz: Option<f64>,
    pub(crate) film: Vec<Snap>,
    doing: &'static str,
}

/// How long the hand and the cart need for this.
fn takes_s(from: &Way, stand: &Stand, shoulder: Vec3) -> f64 {
    let hand = (from.stand.at - stand.at).length() / HAND_M_S;
    let turns = (from.stand.turn - stand.turn).abs() / 1.3;
    let cart = (from.shoulder - shoulder).length() / CART_M_S;
    let least = hand.max(turns).max(1.9 * cart).max(0.6);
    (least * ARM_HZ).ceil() / ARM_HZ
}

/// The way of these after which the truss lies down.
const RELEASE: usize = 6;

/// Where trusses are laid, from the middle of the tray.
const LANES_M: [f64; 3] = [0.0, -0.09, 0.09];

/// The ways from a hand that holds a truss to a lane of the tray that has so many
/// already, and back home.
fn to_tray(from: &Way, (lane, lie): (usize, usize), home: Option<(Stand, Vec3)>) -> Vec<Way> {
    let shoulder = from.shoulder;
    let out = Vec3::new(from.stand.turn.sin(), 0.0, from.stand.turn.cos()) * 0.12;
    let (lane, deep) = (LANES_M[lane], 0.03 * lie as f64);
    let over = |z: f64, y: f64, turn: f64, dip: f64| {
        let at = shoulder + TRAY + Vec3::new(lane, y, z);
        Stand::holding(at, AHEAD + turn, dip)
    };
    let back = from.stand.moved(out + Vec3::Y * 0.07);
    let high = shoulder.y + TRAY.y + TRAY_M.y + 0.44;
    let up = back.moved(Vec3::Y * (high - back.grip().y).max(0.0));
    let mut stands = vec![
        back,
        up,
        over(-0.04, TRAY_M.y + 0.44, -0.9, 0.35),
        over(0.06, TRAY_M.y + 0.33, -1.35, 0.5),
        over(0.04, 0.20 + deep, -1.35, 0.6),
        over(-0.11, 0.10 + deep, -1.35, 0.6),
        over(-0.11, TRAY_M.y + 0.24, -1.1, 0.45),
    ];
    stands.extend(home.map(|(stand, at)| stand.moved(shoulder - at)));
    let mut ways: Vec<Way> = Vec::new();
    for stand in stands {
        let last = *ways.last().unwrap_or(from);
        let slower = if ways.is_empty() { 1.6 } else { 1.0 };
        ways.push(Way {
            stand,
            shoulder,
            took_s: slower * takes_s(&last, &stand, shoulder),
        });
    }
    ways
}

impl Job {
    pub(crate) fn new(film_hz: Option<f64>) -> Self {
        Self {
            arm: None,
            home: None,
            half_gap_m: SHUT_M,
            blades_m: OPEN_M,
            came_by: Vec::new(),
            lies: [0; 3],
            lane: 0,
            time_s: 0.0,
            pressed_n: 0.0,
            holds_n: 0.0,
            film_hz,
            film: Vec::new(),
            doing: "look",
        }
    }

    pub(crate) fn rig(&self, stand: Stand) -> Rig {
        Rig {
            arm: self.arm.as_ref().map(|(arm, way)| Posed {
                shoulder: way.shoulder,
                joints: arm.joints,
            }),
            stand,
            half_gap_m: self.half_gap_m,
            blades_m: self.blades_m,
        }
    }

    /// Ways along these stands with the shoulder there.
    fn along(from: &Way, stands: &[Stand], shoulder: Vec3) -> Vec<Way> {
        let mut ways = vec![*from];
        for stand in stands {
            let last = ways[ways.len() - 1];
            ways.push(Way {
                stand: *stand,
                shoulder,
                took_s: takes_s(&last, stand, shoulder),
            });
        }
        ways
    }

    /// Shoulders to try for a hand that is to get here, the nearest to `now` first.
    fn shoulders(at: Vec3, now: Vec3) -> Vec<Vec3> {
        let mut all = Vec::new();
        for z in -5..=5 {
            for y in -4..=5 {
                let y = at.y + 0.08 * f64::from(y);
                if (LIFTS[0]..LIFTS[1]).contains(&y) {
                    all.push(Vec3::new(SHOULDER_X, y, at.z + 0.07 * f64::from(z)));
                }
            }
        }
        all.sort_by(|a, b| (*a - now).length().total_cmp(&(*b - now).length()));
        all.insert(0, now);
        all
    }

    /// Where the shoulder is to be for the arm to go along these stands, lay a truss
    /// down and come home, and in which lane it then lies.
    fn station(&self, ahead: &[Stand]) -> Option<(Vec3, usize)> {
        let (arm, from) = self.arm.as_ref()?;
        let shoulders = Self::shoulders(ahead.last()?.grip(), from.shoulder);
        let mut lanes = [0, 1, 2];
        lanes.sort_by_key(|lane| self.lies[*lane]);
        let there: Vec<(Vec3, Follow, Way)> = shoulders
            .into_iter()
            .filter_map(|shoulder| {
                let ways = Self::along(from, ahead, shoulder);
                Some((shoulder, follows(*arm, &ways)?, ways[ways.len() - 1]))
            })
            .collect();
        lanes.into_iter().find_map(|lane| {
            let found = there.iter().find(|(_, arm, last)| {
                let mut ways = vec![*last];
                ways.extend(to_tray(last, (lane, self.lies[lane]), self.home));
                follows(*arm, &ways).is_some()
            });
            found.map(|(shoulder, _, _)| (*shoulder, lane))
        })
    }

    pub(crate) fn can(&self, ahead: &[Stand]) -> bool {
        self.station(ahead).is_some()
    }

    /// Looks from here first. At the very first the arm just is there.
    pub(crate) fn begin(&mut self, farm: &mut Farm, stand: Stand) -> bool {
        let reach = Stand::holding(Vec3::new(0.52, stand.at.y, stand.at.z), AHEAD, 0.1);
        if let Some((arm, from)) = self.arm {
            let found = Self::shoulders(stand.at, from.shoulder)
                .into_iter()
                .find(|at| {
                    let ways = Self::along(&from, &[stand], *at);
                    follows(arm, &ways).is_some()
                });
            let Some(at) = found else {
                return false;
            };
            self.doing = "look";
            let way = Self::along(&from, &[stand], at)[1];
            self.travel(farm, way, SHUT_M);
            self.home = Some((stand, at));
            self.came_by.clear();
            return true;
        }
        for shoulder in Self::shoulders(stand.at, stand.at + Vec3::Y * 0.1) {
            if (shoulder.x - SHOULDER_X).abs() > 1.0e-9 {
                continue;
            }
            for arm in Follow::begin(shoulder, &stand) {
                let way = Way {
                    stand,
                    shoulder,
                    took_s: 0.0,
                };
                let mut ways = Self::along(&way, &[reach], shoulder);
                ways.extend(to_tray(&ways[1], (0, 0), Some((stand, shoulder))));
                if follows(arm, &ways).is_some() {
                    self.arm = Some((arm, way));
                    self.home = Some((stand, shoulder));
                    return true;
                }
            }
        }
        false
    }

    /// Goes on to this stand, to go along `then` afterwards. Gives whether it got there,
    /// and what it ran into.
    pub(crate) fn go(
        &mut self,
        farm: &mut Farm,
        stand: Stand,
        open: bool,
        then: &[Stand],
    ) -> (bool, Option<&'static str>) {
        let ahead: Vec<Stand> = std::iter::once(stand).chain(then.iter().copied()).collect();
        let (Some((shoulder, lane)), Some((_, from))) = (self.station(&ahead), self.arm) else {
            return (false, None);
        };
        self.lane = lane;
        self.doing = "approach";
        let way = Self::along(&from, &[stand], shoulder)[1];
        let bump = self.travel(farm, way, if open { OPEN_M } else { SHUT_M });
        (true, bump)
    }

    fn lines(&self, stand: &Stand, arm: &Posed) -> Vec<Thick> {
        let mut lines = stand.lines(self.half_gap_m).to_vec();
        lines.extend(arm.limbs());
        lines
    }

    /// Goes one way while all swings. Stops at a stem.
    fn travel(&mut self, farm: &mut Farm, way: Way, half_gap_m: f64) -> Option<&'static str> {
        let (mut arm, from) = self.arm?;
        let first_gap = self.half_gap_m;
        let steps = (way.took_s * ARM_HZ).round() as usize;
        for k in 1..=steps {
            let (stand, shoulder) = from.toward(&way, k as f64 / ARM_HZ);
            let mut next = arm;
            if next.go(shoulder, &stand, 1.0 / ARM_HZ).is_none() {
                return Some("its own limits");
            }
            let (was, gap_was) = (self.arm?.1, self.half_gap_m);
            let before = self.lines(&was.stand, &arm.posed(was.shoulder));
            self.half_gap_m =
                first_gap + (half_gap_m - first_gap) * gently(k as f64 / steps as f64);
            let after = self.lines(&stand, &next.posed(shoulder));
            let steel = gutter().chain(farm.stems.iter().copied());
            let hit = steel.zip(0..).find(|((a, b, r), _)| {
                let near = |line: &Thick| gap((line.0, line.1), (*a, *b)) < line.2 + *r;
                // What is already touched may be left again.
                after.iter().zip(&before).any(|(now, was)| {
                    near(now)
                        && gap((now.0, now.1), (*a, *b)) < gap((was.0, was.1), (*a, *b)) - 1.0e-6
                })
            });
            if let Some((_, which)) = hit {
                return Some(if which < GUTTER.len() {
                    "gutter"
                } else {
                    "stem"
                });
            }
            let now = Way {
                stand,
                shoulder,
                took_s: 0.0,
            };
            self.came_by.push((arm, was, gap_was));
            arm = next;
            self.arm = Some((arm, now));
            self.swing(farm, &before, &after, &was, &now);
        }
        None
    }

    /// Lets a step of the arm go by for the trusses.
    fn swing(&mut self, farm: &mut Farm, before: &[Thick], after: &[Thick], was: &Way, now: &Way) {
        const PARTS: usize = 10;
        let step_s = 1.0 / ARM_HZ;
        let steps = (step_s / STEP_S).round() as usize / PARTS;
        let speed = |a: Vec3, b: Vec3| (b - a) / step_s;
        let cart = speed(was.shoulder, now.shoulder);
        for part in 0..PARTS {
            let t = part as f64 / PARTS as f64;
            let hulls: Vec<Hull> = before
                .iter()
                .zip(after)
                .map(|(a, b)| {
                    let line = (a.0.lerp(b.0, t), a.1.lerp(b.1, t), b.2);
                    (line, [speed(a.0, b.0), speed(a.1, b.1)])
                })
                .collect();
            let tray = Tray {
                floor: was.shoulder.lerp(now.shoulder, t) + TRAY,
                size: TRAY_M,
                speed: cart,
            };
            let u = (part + 1) as f64 / PARTS as f64;
            let (a, b) = (
                was.stand.toward(&now.stand, t).pose(),
                was.stand.toward(&now.stand, u).pose(),
            );
            let turn = b.rotation * a.rotation.inverse();
            for vine in &mut farm.vines {
                let carry = |p: Vec3| b.translation + turn * (p - a.translation);
                vine.carried(turn, carry, step_s / PARTS as f64);
                // What lies in the tray goes with the cart.
                if !vine.awake && matches!(vine.held, Held::Loose { .. }) && cart.length() > 0.0 {
                    for p in &mut vine.at {
                        *p += cart * step_s / PARTS as f64;
                    }
                }
            }
            let felt = run(&mut farm.vines, &hulls, &tray, steps);
            self.pressed_n = self.pressed_n.max(felt.pressed_n);
            self.holds_n = self.holds_n.max(felt.holds_n);
            if felt.holds_n > 2.0 * JAWS_FRICTION * JAWS_N {
                for vine in &mut farm.vines {
                    vine.let_go();
                }
            }
        }
        self.snap(farm, step_s);
    }

    fn snap(&mut self, farm: &Farm, step_s: f64) {
        let Some(hz) = self.film_hz else {
            self.time_s += step_s;
            return;
        };
        let frame = |time_s: f64| (time_s * hz + 1.0e-6).floor();
        let due = self.film.is_empty() || frame(self.time_s + step_s) > frame(self.time_s);
        self.time_s += step_s;
        if let Some((_, way)) = self.arm.filter(|_| due) {
            let moved = farm.vines.iter().enumerate().filter(|(_, v)| v.moved);
            self.film.push(Snap {
                rig: self.rig(way.stand),
                moved: moved.map(|(k, v)| (k, v.now())).collect(),
                doing: self.doing,
            });
        }
    }

    /// Stands still while jaws and blades go to these gaps.
    fn stay(&mut self, farm: &mut Farm, time_s: f64, half_gap_m: f64, blades_m: f64) {
        let Some((arm, now)) = self.arm else {
            return;
        };
        let (from, blades) = (self.half_gap_m, self.blades_m);
        let posed = Posed {
            shoulder: now.shoulder,
            joints: arm.joints,
        };
        let steps = (time_s * ARM_HZ).round() as usize;
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let before = self.lines(&now.stand, &posed);
            self.half_gap_m = from + (half_gap_m - from) * t;
            self.blades_m = blades + (blades_m - blades) * t;
            let after = self.lines(&now.stand, &posed);
            self.swing(farm, &before, &after, &now, &now);
        }
    }

    /// Closes the jaws here. What is in them is held, cut off, and laid into the tray.
    pub(crate) fn grip(&mut self, farm: &mut Farm) -> Came {
        let mut came = Came::default();
        let Some((_, way)) = self.arm else {
            return came;
        };
        let stand = way.stand;
        self.doing = "close";
        self.stay(farm, 0.5, SHUT_M, self.blades_m);
        let within = |at: Vec3| at.x.abs() < 0.008 && (JAWS_Z[0]..JAWS_Z[1]).contains(&at.z);
        let held = farm.vines.iter().enumerate().find_map(|(k, vine)| {
            let (at, place) = crosses(vine, &stand, 0.0).filter(|_| vine.hangs())?;
            within(place).then_some((k, at))
        });
        if let Some((k, at)) = held {
            let vine = &mut farm.vines[k];
            (came.truss, came.ripe, came.red) = (Some(k), vine.ripe(), vine.red());
            came.off_m = Some(off_hold(vine, &stand));
            // The blades come from both sides, and take along what is between them.
            let cut = crosses(vine, &stand, BLADES_UP_M).filter(|(_, place)| {
                place.x.abs() < OPEN_M && (JAWS_Z[0]..-0.10).contains(&place.z)
            });
            let at = at.min(vine.points() - 4);
            came.cut = cut.is_some_and(|(cut, _)| cut <= at);
            let cut = cut.map_or((at, Vec3::ZERO), |(cut, place)| {
                (cut, stand.pose().transform_point(place))
            });
            self.doing = "cut";
            self.stay(farm, 0.1, SHUT_M, self.blades_m);
            if came.cut {
                farm.vines[k].hold(cut, at);
                farm.vines[k].pressed_n = 0.0;
            }
            self.stay(farm, 0.25, SHUT_M, 0.0);
            came.also_cut = self.also_cut(farm, &stand, k);
        }
        self.holds_n = 0.0;
        self.doing = "carry";
        let Some((_, way)) = self.arm else {
            return came;
        };
        if came.cut {
            let ways = to_tray(&way, (self.lane, self.lies[self.lane]), self.home);
            for (n, way) in ways.iter().enumerate() {
                if n == RELEASE {
                    self.doing = "release";
                    for vine in &mut farm.vines {
                        vine.let_go();
                    }
                    came.holds_n = self.holds_n;
                    self.stay(farm, 0.4, 0.02, OPEN_M);
                    self.doing = "return";
                }
                self.travel(farm, *way, if n < RELEASE { SHUT_M } else { 0.02 });
            }
            came.in_tray = came.truss.is_some_and(|k| {
                let vine = &farm.vines[k];
                let floor = self.arm.map_or(Vec3::ZERO, |(_, way)| way.shoulder) + TRAY;
                vine.at[vine.points()..].iter().all(|p| {
                    let off = *p - floor;
                    off.x.abs() < TRAY_M.x / 2.0
                        && off.z.abs() < TRAY_M.z / 2.0
                        && (0.0..TRAY_M.y + 0.03).contains(&off.y)
                })
            });
            self.came_by.clear();
            self.lies[self.lane] += usize::from(came.in_tray);
            came.own_pressed_n = came.truss.map_or(0.0, |k| farm.vines[k].pressed_n);
        } else {
            self.stay(farm, 0.3, OPEN_M, OPEN_M);
            self.leave(farm);
        }
        came.pressed_n = std::mem::take(&mut self.pressed_n);
        came
    }

    /// What else the blades went through.
    fn also_cut(&self, farm: &Farm, stand: &Stand, held: usize) -> Vec<&'static str> {
        let back = stand.pose().inverse();
        let high = crate::hand::GRIP.y + BLADES_UP_M;
        let within = |p: Vec3, r: f64| {
            (p.y - high).abs() < r + 0.001
                && p.x.abs() < OPEN_M + r
                && (JAWS_Z[0] - r..-0.10).contains(&p.z)
        };
        let mut all = Vec::new();
        let stem = farm.stems.iter().any(|(a, b, r)| {
            (0..=6).any(|k| {
                let p = back.transform_point(a.lerp(*b, f64::from(k) / 6.0));
                within(p, *r)
            })
        });
        if stem {
            all.push("stem");
        }
        for (k, vine) in farm.vines.iter().enumerate() {
            let hit = vine.hangs() || k == held;
            let n = vine.points();
            if hit
                && (n..vine.at.len())
                    .any(|i| within(back.transform_point(vine.at[i]), vine.radius_m(i) - 0.002))
            {
                all.push("fruit");
            }
            if k != held
                && vine.hangs()
                && crosses(vine, stand, BLADES_UP_M).is_some_and(|(_, p)| within(p, 0.001))
            {
                all.push("other stalk");
            }
        }
        all
    }

    /// Gives up, and goes back the way it came, which the arm surely can.
    pub(crate) fn leave(&mut self, farm: &mut Farm) {
        self.doing = "return";
        while let Some((next, now, half_gap_m)) = self.came_by.pop() {
            let Some((arm, was)) = self.arm else {
                return;
            };
            let before = self.lines(&was.stand, &arm.posed(was.shoulder));
            self.half_gap_m = half_gap_m;
            let after = self.lines(&now.stand, &next.posed(now.shoulder));
            self.arm = Some((next, now));
            self.swing(farm, &before, &after, &was, &now);
        }
    }

    pub(crate) fn taken_pressed_n(&mut self) -> f64 {
        std::mem::take(&mut self.pressed_n)
    }
}

/// Whether the cart gets there.
pub(crate) fn in_zone(z: f64) -> bool {
    (ZONE[0]..ZONE[1]).contains(&z)
}
