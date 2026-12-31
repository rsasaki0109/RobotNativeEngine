//! Finding the things to fetch in camera images.
//!
//! The robot knows what kinds of things there are and what each usually looks like, not where any
//! is. Each image gives candidates and how well each kind explains them ([`crate::detect`]). What
//! was seen at one place is weighed together from image to image, in the map frame, so a thing
//! mistaken from afar is told right from nearby, and the robot can come back to something it saw
//! earlier. There is one of each kind: the likeliest place is taken for it. Close up, the hand
//! camera looks straight down at one object and fits its top face: the centre and the turn about
//! the vertical that the fingers have to match.
//!
//! Every position comes from the depth points, with their noise.

use crate::detect::{self, Candidate, Model};
use crate::robot::BASE_Z;
use crate::sensors::{depth_sigma, Depth};
use rne_math::Vec3;
use rne_nav::Pose2d;
use serde::Serialize;

/// Something the robot can fetch.
#[derive(Clone, Debug)]
pub struct Kind {
    pub name: String,
    /// Its main colour, for drawing.
    pub rgb: u32,
    /// What is known of its looks and size, to tell it apart.
    pub model: Model,
    /// The edge of a cube; none for a thing whose shape has to be measured (see
    /// [`crate::grasp`]).
    pub size_m: Option<f32>,
}

/// A pixel's label ([`Depth::labels`]): 0 for nothing to pick up, 1 and up for the kinds in their
/// order, and these: small enough for a thing, but not known which; and what the hand holds.
pub const UNSURE: u8 = 254;
pub const HELD: u8 = 255;

/// The label of kind `k`.
pub fn label(k: usize) -> u8 {
    k as u8 + 1
}

/// Where the base camera last saw something, map frame; `z_m` above the floor: of a cube's centre,
/// of any other thing's top.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Sighting {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    /// Pixels behind the estimate so far, capped (a weight for averaging).
    pub weight: f64,
    pub time_s: f64,
}

/// What the hand camera measured of one object, base frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TopFace {
    /// The cube's centre.
    pub centre: [f32; 3],
    /// The turn of its sides about z, in [0, 90°).
    pub yaw: f32,
    pub pixels: usize,
}

/// Sightings older than this weigh only as much as a fresh one.
const WEIGHT_CAP: f64 = 30.0;
/// How much of the way a new sighting takes the height of a thing's top up and down: a top cut off by
/// the image's edge, or by something in front, only ever looks too low.
const TOP_RISES: f64 = 0.6;
const TOP_SINKS: f64 = 0.05;
/// Top-face points are within this of the highest point.
const TOP_BAND_M: f32 = 0.012;
const MIN_TOP_PIXELS: usize = 6;
/// The top of anything seen lower than this is on the floor: tables are higher.
const FLOOR_TOP_M: f64 = 0.3;

/// Something seen at one place, and what it may be.
#[derive(Clone, Debug)]
struct Track {
    x_m: f64,
    y_m: f64,
    /// Its top, above the floor.
    top_m: f64,
    weight: f64,
    time_s: f64,
    /// The log of how likely each kind is, and last something else; the likeliest has 0.
    belief: Vec<f32>,
    /// The kind the robot itself put down there, or measured up close.
    put: Option<usize>,
    /// [`Candidate::longer`] in the map frame, summed over the pixels, and how many those were.
    longer: [f64; 3],
}

/// How much each image counts: one after the other shows much the same.
const EACH_IMAGE: f32 = 0.35;
/// No kind is ruled out more than this.
const LEAST_BELIEF: f32 = -12.0;
/// The longer side is known once it was seen in so many pixels, and if it is this much the longer
/// ([`Candidate::longer`]).
const LONGER_SEEN: f64 = 15.0;
const LONGER: f64 = 0.35;
/// Something else is so much likelier than any kind, before it has been looked at.
const ELSE_FIRST: f32 = 1.5;
/// Likelier than this, it is taken for the kind; and less likely than this, it is not a thing.
const SURE: f32 = 0.6;
const MAYBE: f32 = 0.1;
/// It may be of a kind if that is so likely, seen in so many pixels.
const HINT: f64 = 0.12;
const HINT_PIXELS: f64 = 3.0;
/// Sightings this near to each other are of one thing, further from afar.
const SAME_M: f64 = 0.10;
const SAME_PER_M: f64 = 0.03;
/// Two that differ so much in what they may be are not.
const DIFFER: f32 = 6.0;
/// No two things are this near to each other.
const SAME_PLACE_M: f64 = 0.04;
/// The hand holds what is this near to the point between its fingers.
const IN_HAND_M: f32 = 0.06;
/// What it holds reaches so far up or down at most.
const HELD_LONG_M: f32 = 0.16;
/// And so far to the side; and at least so far down from the fingers' middle.
const HELD_WIDE_M: f32 = 0.13;
const HELD_BELOW_M: f32 = 0.035;
/// Nothing else is this near to the fingers.
const HELD_NEAR_M: f32 = 0.09;
/// A place seen so far beyond has nothing there.
const PAST_M: f32 = 0.08;
const PAST_RANGE_M: f64 = 1.5;
/// Something large this near to a place is what was seen there.
const PART_M: f32 = 0.04;
/// What the robot put down looks like another kind if that is so much likelier.
const CLEARLY: f32 = 6.0;
/// The height of a top is known to within this.
const APART_M: f64 = 0.03;
const MOST_TRACKS: usize = 80;

impl Track {
    /// How likely it is of kind `k`.
    fn chance(&self, k: usize) -> f32 {
        self.belief[k].exp() / self.belief.iter().map(|b| b.exp()).sum::<f32>()
    }

    fn learn(&mut self, scores: &[f32]) {
        for (b, s) in self.belief.iter_mut().zip(scores) {
            *b += EACH_IMAGE * s;
        }
        let best = self.belief.iter().copied().fold(f32::MIN, f32::max);
        for b in &mut self.belief {
            *b = (*b - best).max(LEAST_BELIEF);
        }
    }

    /// Learns from a candidate. That it may be a part of something larger makes it less likely a thing,
    /// but one image after the other says that again: it counts no more than once.
    fn see(&mut self, one: &Candidate) {
        let mut scores = one.scores.clone();
        if one.cut {
            let kinds = scores.len() - 1;
            let other = self.belief[kinds];
            for (s, b) in scores[..kinds].iter_mut().zip(&self.belief) {
                if *b < other - detect::CUT {
                    *s += detect::CUT;
                }
            }
        }
        self.learn(&scores);
    }

    /// Learns which way its longer side points, seen with the base turned by `yaw` in the map.
    fn see_longer(&mut self, one: &Candidate, yaw: f64) {
        if one.longer == [0.0; 2] {
            return;
        }
        let n = one.pixels.len() as f64;
        let (s, c) = (2.0 * yaw).sin_cos();
        let [u, v] = one.longer.map(f64::from);
        self.longer[0] += n * (c * u - s * v);
        self.longer[1] += n * (s * u + c * v);
        self.longer[2] += n;
    }

    /// How much the two disagree about what it is.
    fn differs(&self, scores: &[f32]) -> f32 {
        let best = scores.iter().copied().fold(f32::MIN, f32::max);
        // The kind that both can agree on.
        -(self.belief.iter().zip(scores))
            .map(|(b, s)| b + EACH_IMAGE * (s - best))
            .fold(f32::MIN, f32::max)
    }
}

pub struct Perception {
    pub kinds: Vec<Kind>,
    /// Where each kind is thought to be.
    pub memory: Vec<Option<Sighting>>,
    tracks: Vec<Track>,
    /// The object in the hand, which the cameras see but which is not lying anywhere.
    pub held: Option<usize>,
    /// How far down from the grasp point a held thing other than a cube reaches, metres.
    pub held_below_m: f32,
    /// Whether it is held from the side, not from above.
    pub held_level: bool,
}

impl Perception {
    pub fn new(kinds: Vec<Kind>) -> Self {
        let memory = vec![None; kinds.len()];
        Self {
            kinds,
            memory,
            tracks: Vec::new(),
            held: None,
            held_below_m: 0.0,
            held_level: false,
        }
    }

    pub fn index(&self, name: &str) -> Option<usize> {
        self.kinds.iter().position(|k| k.name == name)
    }

    /// Looks at an image taken at map pose `estimate`, with the closed fingers around base point
    /// `hand`: remembers what it shows, and labels its pixels.
    pub fn look(
        &mut self,
        image: &mut Depth,
        estimate: Pose2d,
        time_s: f64,
        hand: Option<[f32; 3]>,
    ) {
        let models: Vec<Model> = self.kinds.iter().map(|k| k.model.clone()).collect();
        let (found, large) = detect::find(image, &models);
        self.forget_gone(image, &large, estimate);
        let known = self.tracks.len();
        let mut of = Vec::with_capacity(found.len());
        if let Some(h) = hand {
            self.label_held(image, h);
        }
        for one in &found {
            // Or another part of the same, above or below the fingers.
            let part = hand.is_some_and(|h| {
                let off = (one.at[0] - h[0]).hypot(one.at[1] - h[1]);
                off < IN_HAND_M && (one.top - h[2]).abs() < HELD_LONG_M
            });
            let in_hand = part || one.pixels.iter().any(|&i| image.labels[i] == HELD);
            of.push(if in_hand {
                Err(HELD)
            } else if one.far {
                Err(UNSURE)
            } else {
                Ok(self.track(one, image, estimate, time_s, known))
            });
        }
        self.doubt(&found, &of, known, time_s);
        self.assign();
        for (one, track) in found.iter().zip(of) {
            let label = match track {
                Err(label) => label,
                Ok(t) => self.label_of(t),
            };
            for &i in &one.pixels {
                image.labels[i] = label;
            }
        }
        if self.tracks.len() > MOST_TRACKS {
            // What is hardly a thing goes first, then what has not been seen for longest; what it
            // knows for sure stays, however long ago it saw that.
            let other = self.kinds.len();
            let key = |t: &Track| {
                let known = (0..other).any(|k| t.chance(k) > SURE);
                (!known, t.chance(other) > 1.0 - MAYBE, -t.time_s)
            };
            (self.tracks).sort_by(|a, b| key(a).partial_cmp(&key(b)).unwrap());
            self.tracks.truncate(MOST_TRACKS);
        }
    }

    /// Labels what the hand at `h` holds: what is between its fingers and, if the robot took it
    /// itself and so knows how far down it reaches, what is connected with that. An outside
    /// program does not say what it took: what is further from the fingers may be the table.
    fn label_held(&self, image: &mut Depth, h: [f32; 3]) {
        if self.held.is_none() {
            for (p, label) in image.base_points.iter().zip(&mut image.labels) {
                if (p[0] - h[0]).hypot(p[1] - h[1]).hypot(p[2] - h[2]) < IN_HAND_M {
                    *label = HELD;
                }
            }
            return;
        }
        let below = self.held_below_m.max(HELD_BELOW_M) + 0.015;
        let within = |i: usize, wide: f32| {
            let p = image.base_points[i];
            image.hit[i]
                && (p[0] - h[0]).hypot(p[1] - h[1]) < wide
                && (-below..HELD_LONG_M).contains(&(p[2] - h[2]))
        };
        let mut taken = vec![false; image.hit.len()];
        for start in 0..image.hit.len() {
            if taken[start] || !within(start, IN_HAND_M) {
                continue;
            }
            for i in detect::grow(image, start, &mut taken, |_, b| within(b, HELD_WIDE_M)) {
                image.labels[i] = HELD;
            }
        }
        // A pixel or two at its edge, or at the fingers', hang together with nothing.
        for i in 0..image.hit.len() {
            if within(i, HELD_NEAR_M) {
                image.labels[i] = HELD;
            }
        }
    }

    /// Trusts what it knew less where something else is now seen in its place: `of` has the track
    /// of each one `found`.
    fn doubt(&mut self, found: &[Candidate], of: &[Result<usize, u8>], known: usize, now: f64) {
        for (one, track) in found.iter().zip(of) {
            let Ok(track) = *track else { continue };
            let near = one.at[0].hypot(one.at[1]) < PAST_RANGE_M as f32;
            if one.cut || !near {
                continue;
            }
            let (x, y) = (self.tracks[track].x_m, self.tracks[track].y_m);
            let top = f64::from(one.top + BASE_Z);
            let apart: Vec<bool> = (self.tracks[..known].iter())
                .map(|t| self.apart(t, top))
                .collect();
            for (i, t) in self.tracks[..known].iter_mut().enumerate() {
                let here = (t.x_m - x).hypot(t.y_m - y) < SAME_PLACE_M && !apart[i];
                if i != track && here && t.time_s < now {
                    t.weight = 0.7 * t.weight.min(WEIGHT_CAP);
                }
            }
        }
        self.tracks.iter_mut().for_each(|t| {
            if t.weight < 0.5 {
                t.belief.fill(LEAST_BELIEF);
                *t.belief.last_mut().unwrap() = 0.0;
            }
        });
    }

    /// Whether what has its top at `top_m` above the floor is too far below or above `t` to be a part
    /// of it: the edge of the table it stands on, or that table's leg.
    fn apart(&self, t: &Track, top_m: f64) -> bool {
        let high = |k: usize| {
            let poses = self.kinds[k].model.poses.iter();
            f64::from(poses.map(|p| p.high[1]).fold(0.0, f32::max))
        };
        let known = (0..self.kinds.len()).find(|&k| t.chance(k) > SURE);
        let most = known.map_or_else(|| (0..self.kinds.len()).map(high).fold(0.0, f64::max), high);
        (t.top_m - top_m).abs() > most + APART_M
    }

    /// Adds a candidate to what is known of its place, one of the first `known` tracks, or as
    /// something new.
    fn track(
        &mut self,
        one: &Candidate,
        image: &Depth,
        estimate: Pose2d,
        time_s: f64,
        known: usize,
    ) -> usize {
        let at = estimate.transform_point(Vec3::new(one.at[0] as f64, one.at[1] as f64, 0.0));
        let top = (one.top + BASE_Z) as f64;
        let range = image.ranges[one.pixels[0]];
        let near = SAME_M + SAME_PER_M * range as f64;
        let off = |t: &Track| (t.x_m - at.x).hypot(t.y_m - at.y);
        let same = (self.tracks[..known].iter().enumerate())
            .filter(|(_, t)| off(t) < near && t.differs(&one.scores) < DIFFER)
            .filter(|(_, t)| !self.apart(t, top))
            .min_by(|a, b| off(a.1).total_cmp(&off(b.1)))
            .map(|(i, _)| i);
        let n = one.pixels.len() as f64;
        let Some(i) = same else {
            let mut belief = vec![0.0; one.scores.len()];
            belief[self.kinds.len()] = ELSE_FIRST;
            let mut track = Track {
                x_m: at.x,
                y_m: at.y,
                top_m: top,
                weight: if one.cut { 1.0 } else { n },
                time_s,
                belief,
                put: None,
                longer: [0.0; 3],
            };
            track.see(one);
            track.see_longer(one, estimate.yaw_rad);
            self.tracks.push(track);
            return self.tracks.len() - 1;
        };
        let t = &mut self.tracks[i];
        // What it put there itself is still that when it cannot tell what it sees of it, half behind
        // the arm or another thing: standing there it would see that again and again. It learns
        // better when that clearly looks like another kind.
        let likeliest = one.scores.iter().copied().fold(f32::MIN, f32::max);
        let still = t.put.filter(|&k| {
            one.scores.last() == Some(&likeliest) || likeliest - one.scores[k] < CLEARLY
        });
        if let Some(k) = still {
            let mut scores = vec![-3.0; one.scores.len()];
            scores[k] = 0.0;
            t.learn(&scores);
        } else {
            t.see(one);
        }
        t.time_s = time_s;
        t.see_longer(one, estimate.yaw_rad);
        // Of what is cut off by the image's edge the middle is not known.
        let n = if !one.cut {
            n
        } else if t.weight < WEIGHT_CAP {
            0.1 * n
        } else {
            0.0
        };
        let w = t.weight.min(WEIGHT_CAP);
        t.x_m = (t.x_m * w + at.x * n) / (w + n);
        t.y_m = (t.y_m * w + at.y * n) / (w + n);
        // Seen a little beside where it was put, it is not gone.
        t.weight = if still.is_some() { WEIGHT_CAP } else { w + n };
        let share = if top > t.top_m { TOP_RISES } else { TOP_SINKS };
        // The highest of many noisy points is too high from afar.
        let share = share / (1.0 + 100.0 * f64::from(depth_sigma(range)));
        // It has measured what it put there: seen lower, that is only a part of it.
        if still.is_none() || top > t.top_m {
            t.top_m += (top - t.top_m) * share;
        }
        i
    }

    /// Forgets what is not where it was: the camera sees past there. What turns out to belong to
    /// something `large` is not a thing.
    fn forget_gone(&mut self, image: &Depth, large: &[[f32; 3]], estimate: Pose2d) {
        let inverse = estimate.inverse();
        self.tracks.retain_mut(|t| {
            let p = inverse.transform_point(Vec3::new(t.x_m, t.y_m, 0.0));
            let z = (t.top_m - 0.015) as f32 - BASE_Z;
            // From afar it can be a little beside where it is thought to be.
            let near = p.x.hypot(p.y) < PAST_RANGE_M;
            if near && image.sees_past([p.x as f32, p.y as f32, z], PAST_M) {
                t.weight = 0.7 * t.weight.min(WEIGHT_CAP);
                for b in &mut t.belief {
                    *b *= 0.8;
                }
            }
            let part_of = |q: &[f32; 3]| {
                (q[0] - p.x as f32).hypot(q[1] - p.y as f32) < PART_M && (q[2] - z).abs() < PART_M
            };
            if large.iter().any(part_of) {
                let mut scores = vec![-3.0; t.belief.len()];
                scores[t.belief.len() - 1] = 0.0;
                t.learn(&scores);
            }
            t.weight >= 0.5
        });
    }

    /// Remembers that what it takes for `item` was measured up close to be `top_m` high.
    pub fn measured(&mut self, item: usize, top_m: f64) {
        let Some(at) = self.memory[item] else { return };
        for t in &mut self.tracks {
            if t.x_m == at.x_m && t.y_m == at.y_m {
                (t.top_m, t.put) = (top_m, Some(item));
            }
        }
        self.assign();
    }

    /// Takes the likeliest place of each kind for it.
    fn assign(&mut self) {
        for k in 0..self.kinds.len() {
            let put = (self.tracks.iter()).any(|t| t.put == Some(k) && t.chance(k) > SURE);
            let best = (self.tracks.iter())
                .map(|t| (t.chance(k), t))
                .filter(|(chance, _)| *chance > SURE && self.held != Some(k))
                // What the robot put down is where it put it until it is gone from there, whatever
                // else looks like it.
                .filter(|(_, t)| t.put == Some(k) || !put)
                // As good as sure of both, it has been moved: the last one counts.
                .max_by(|(a, s), (b, t)| {
                    (a.min(0.95), s.time_s)
                        .partial_cmp(&(b.min(0.95), t.time_s))
                        .unwrap()
                });
            let half = self.kinds[k].size_m.map_or(0.0, |size| size as f64 / 2.0);
            self.memory[k] = best.map(|(_, t)| Sighting {
                x_m: t.x_m,
                y_m: t.y_m,
                z_m: t.top_m - half,
                weight: t.weight,
                time_s: t.time_s,
            });
        }
    }

    fn label_of(&self, track: usize) -> u8 {
        let t = &self.tracks[track];
        let kinds = self.kinds.len();
        if let Some(k) = (0..kinds).find(|&k| t.chance(k) > SURE) {
            return label(k);
        }
        if t.chance(kinds) < 1.0 - MAYBE {
            UNSURE
        } else {
            0
        }
    }

    /// Where the things it knows of are, map frame, and the height of each one's top.
    pub fn tops(&self) -> impl Iterator<Item = ([f64; 2], f64)> + '_ {
        (self.memory.iter().zip(&self.kinds)).filter_map(|(seen, kind)| {
            let half = kind.size_m.map_or(0.0, |size| size as f64 / 2.0);
            seen.map(|s| ([s.x_m, s.y_m], s.z_m + half))
        })
    }

    /// Where something is that may be of kind `k`, and how likely that is, but it is not sure.
    pub fn maybe(&self, k: usize) -> Vec<([f64; 2], f64)> {
        let clear = |t: &&Track| t.weight >= HINT_PIXELS;
        (self.tracks.iter().filter(clear))
            .map(|t| ([t.x_m, t.y_m], f64::from(t.chance(k))))
            .filter(|(_, chance)| (HINT..=f64::from(SURE)).contains(chance))
            .collect()
    }

    /// How sure the robot is that what it takes for kind `k` is one.
    pub fn sure(&self, k: usize) -> f32 {
        let Some(at) = self.memory[k] else {
            return 0.0;
        };
        (self.tracks.iter())
            .filter(|t| t.x_m == at.x_m && t.y_m == at.y_m)
            .map(|t| t.chance(k))
            .fold(0.0, f32::max)
    }

    /// Which way the longer side of kind `k` points, map frame, if that was seen.
    pub fn longer(&self, k: usize) -> Option<f64> {
        let at = self.memory[k]?;
        let t = (self.tracks.iter()).find(|t| t.x_m == at.x_m && t.y_m == at.y_m)?;
        let [u, v, n] = t.longer;
        (n >= LONGER_SEEN && u.hypot(v) > LONGER * n).then(|| v.atan2(u) / 2.0)
    }

    /// The robot has turned kind `k`: how it was seen to point does not count any more.
    pub fn turned(&mut self, k: usize) {
        let Some(at) = self.memory[k] else {
            return;
        };
        for t in &mut self.tracks {
            if t.x_m == at.x_m && t.y_m == at.y_m {
                t.longer = [0.0; 3];
            }
        }
    }

    /// Where things lie on the floor, map frame.
    pub fn on_floor(&self) -> Vec<[f64; 2]> {
        (self.memory.iter().enumerate())
            .filter(|(k, _)| self.held != Some(*k))
            .filter_map(|(_, seen)| *seen)
            .filter(|seen| seen.z_m < FLOOR_TOP_M)
            .map(|seen| [seen.x_m, seen.y_m])
            .collect()
    }

    /// Puts an object in memory where the robot left it, or measured it up close.
    pub fn put(&mut self, k: usize, x_m: f64, y_m: f64, z_m: f64, time_s: f64) {
        self.forget(k);
        // What it could not name there was this, and may have been seen a little beside.
        let kinds = self.kinds.len();
        self.tracks.retain(|t| {
            let known = (0..kinds).any(|k| t.chance(k) > SURE);
            let off = (t.x_m - x_m).hypot(t.y_m - y_m);
            off >= if known { SAME_M / 2.0 } else { SAME_M }
        });
        let mut belief = vec![LEAST_BELIEF; self.kinds.len() + 1];
        belief[k] = 0.0;
        let half = self.kinds[k].size_m.map_or(0.0, |size| size as f64 / 2.0);
        self.tracks.push(Track {
            x_m,
            y_m,
            top_m: z_m + half,
            weight: WEIGHT_CAP,
            time_s,
            belief,
            put: Some(k),
            longer: [0.0; 3],
        });
        self.assign();
    }

    /// Kind `k` is in the hand now, and no longer where the robot last knew it to be.
    pub fn take(&mut self, k: usize) {
        self.tracks.retain(|t| t.put != Some(k));
        self.held = Some(k);
        self.assign();
    }

    /// Forgets where kind `k` was thought to be.
    pub fn forget(&mut self, k: usize) {
        self.tracks.retain(|t| t.chance(k) <= SURE);
        self.memory[k] = None;
    }
}

/// Fits the top face of the object labelled `label`, with edge `size_m`, in a hand-camera image.
pub fn top_face(image: &Depth, label: u8, size_m: f32) -> Option<TopFace> {
    let points: Vec<[f32; 3]> = image
        .base_points
        .iter()
        .zip(&image.hit)
        .zip(&image.labels)
        .filter(|((_, &hit), &l)| hit && l == label)
        .map(|((p, _), _)| *p)
        .collect();
    let top_z = points.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
    let top: Vec<[f32; 3]> = points
        .into_iter()
        .filter(|p| p[2] > top_z - TOP_BAND_M)
        .collect();
    if top.len() < MIN_TOP_PIXELS {
        return None;
    }
    let n = top.len() as f32;
    let cx = top.iter().map(|p| p[0]).sum::<f32>() / n;
    let cy = top.iter().map(|p| p[1]).sum::<f32>() / n;
    let cz = top.iter().map(|p| p[2]).sum::<f32>() / n;
    Some(TopFace {
        centre: [cx, cy, cz - size_m / 2.0],
        yaw: square_yaw(&top, cx, cy),
        pixels: top.len(),
    })
}

/// The turn in [0, 90°) of the smallest box around the points: a square's sides.
fn square_yaw(points: &[[f32; 3]], cx: f32, cy: f32) -> f32 {
    let mut best = (f32::MAX, 0.0);
    for step in 0..90 {
        let a = (step as f32).to_radians();
        let (s, c) = a.sin_cos();
        let mut lo = [f32::MAX; 2];
        let mut hi = [f32::MIN; 2];
        for p in points {
            let (x, y) = (p[0] - cx, p[1] - cy);
            let u = c * x + s * y;
            let v = -s * x + c * y;
            lo = [lo[0].min(u), lo[1].min(v)];
            hi = [hi[0].max(u), hi[1].max(v)];
        }
        let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        if area < best.0 {
            best = (area, a);
        }
    }
    best.1
}

/// The height of the surface around base-frame point (x, y) in a hand-camera image: the median
/// of the points within `radius_m`, or `None` when too few are seen.
pub fn surface_z(image: &Depth, x: f32, y: f32, radius_m: f32) -> Option<f32> {
    let mut z: Vec<f32> = image
        .base_points
        .iter()
        .zip(&image.hit)
        .filter(|(p, &hit)| hit && (p[0] - x).hypot(p[1] - y) < radius_m)
        .map(|(p, _)| p[2])
        .collect();
    if z.len() < 5 {
        return None;
    }
    z.sort_by(f32::total_cmp);
    Some(z[z.len() / 2])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(cx: f32, cy: f32, yaw: f32, half: f32) -> Vec<[f32; 3]> {
        let mut out = Vec::new();
        let (s, c) = yaw.sin_cos();
        for i in 0..11 {
            for j in 0..11 {
                let u = -half + 2.0 * half * i as f32 / 10.0;
                let v = -half + 2.0 * half * j as f32 / 10.0;
                out.push([cx + c * u - s * v, cy + s * u + c * v, 0.3]);
            }
        }
        out
    }

    #[test]
    fn square_yaw_finds_the_sides() {
        for deg in [0.0f32, 12.0, 37.0, 61.0, 88.0] {
            let pts = square(0.5, 0.1, deg.to_radians(), 0.025);
            let yaw = square_yaw(&pts, 0.5, 0.1).to_degrees();
            let err = ((yaw - deg + 45.0).rem_euclid(90.0) - 45.0).abs();
            assert!(err <= 2.0, "{deg} -> {yaw}");
        }
    }

    #[test]
    fn the_top_face_gives_the_centre() {
        let pts = square(0.6, -0.05, 0.3, 0.025);
        let n = pts.len();
        let image = Depth {
            base_points: pts,
            hit: vec![true; n],
            colors: vec![0; n],
            labels: vec![2; n],
            ranges: vec![0.3; n],
            world_points: Vec::new(),
            origin: [0.6, -0.05, 0.6],
            camera: rapier3d::prelude::Isometry::identity(),
            size: [0, 0],
            tan: [1.0, 1.0],
        };
        let face = top_face(&image, 2, 0.05).unwrap();
        assert!((face.centre[0] - 0.6).abs() < 1e-4);
        assert!((face.centre[1] + 0.05).abs() < 1e-4);
        assert!((face.centre[2] - 0.275).abs() < 1e-4);
        assert!((face.yaw - 0.3).abs() < 0.03);
        assert!(top_face(&image, 1, 0.05).is_none());
    }

    use crate::detect::tests::{from_above, models, GREEN, RED};

    fn knows(colors: &[u32]) -> Perception {
        let kinds = (colors.iter().zip(models(colors)))
            .map(|(&rgb, model)| Kind {
                name: format!("{rgb:06x}"),
                rgb,
                model,
                size_m: None,
            })
            .collect();
        Perception::new(kinds)
    }

    /// Looks `n` times at blocks seen from above; the labels in the last image.
    fn look(p: &mut Perception, blocks: &[([f32; 2], f32, u32)], n: usize) -> Vec<u8> {
        let mut image = from_above(blocks);
        for i in 0..n {
            image.labels.fill(0);
            p.look(&mut image, Pose2d::new(0.0, 0.0, 0.0), i as f64, None);
        }
        image.labels
    }

    #[test]
    fn it_knows_which_way_a_long_thing_points_until_it_turns_it() {
        let two = [0.1, 0.15].map(|y| ([0.7, y], 0.025, RED));
        let seen = |blocks: &[([f32; 2], f32, u32)], yaw: f64| {
            let mut p = knows(&[RED]);
            for i in 0..5 {
                let mut image = from_above(blocks);
                p.look(&mut image, Pose2d::new(1.0, 2.0, yaw), i as f64, None);
            }
            assert!(p.memory[0].is_some());
            p
        };
        // Across the base's way, which is turned in the map.
        let mut p = seen(&two, 0.3);
        let off = p.longer(0).unwrap() - (0.3 - std::f64::consts::FRAC_PI_2);
        assert!(
            (2.0 * off).sin().abs() < 0.1 && (2.0 * off).cos() > 0.0,
            "{off}"
        );
        p.turned(0);
        assert_eq!(p.longer(0), None);
        assert_eq!(seen(&two[..1], 0.3).longer(0), None);
    }

    #[test]
    fn it_remembers_what_it_saw_and_notices_that_it_is_gone() {
        let mut p = knows(&[RED, GREEN]);
        let labels = look(&mut p, &[([0.65, 0.05], 0.025, RED)], 5);
        let seen = p.memory[0].unwrap();
        assert!((seen.x_m - 0.65).hypot(seen.y_m - 0.05) < 0.01);
        assert!((seen.z_m - 0.05).abs() < 0.01);
        assert!(p.sure(0) > 0.9 && p.memory[1].is_none() && p.sure(1) == 0.0);
        assert!(labels.contains(&label(0)) && !labels.contains(&label(1)));
        // Something high, so that the floor is well beyond it.
        p.put(0, 0.65, 0.05, 0.15, 9.0);
        look(&mut p, &[], 20);
        assert!(p.memory[0].is_none());
    }

    #[test]
    fn a_first_mistake_is_put_right_by_looking_on() {
        let mut p = knows(&[RED, GREEN]);
        // In a bad light it looked red.
        look(&mut p, &[([0.65, 0.05], 0.025, RED)], 1);
        let labels = look(&mut p, &[([0.65, 0.05], 0.025, GREEN)], 15);
        assert!(p.memory[0].is_none() && p.sure(1) > 0.9);
        assert!(labels.contains(&label(1)) && !labels.contains(&label(0)));
    }

    #[test]
    fn it_names_from_near_what_it_long_saw_from_afar_as_a_part_of_something() {
        // From afar a cup is a few pixels before a wall of its colour, in every image.
        let unnamed = || Track {
            x_m: 0.0,
            y_m: 0.0,
            top_m: 0.8,
            weight: 1.0,
            time_s: 0.0,
            belief: vec![0.0, ELSE_FIRST],
            put: None,
            longer: [0.0; 3],
        };
        let seen = |score: f32, cut: bool| Candidate {
            pixels: vec![0],
            scores: vec![if cut { score - detect::CUT } else { score }, 0.0],
            at: [0.0; 2],
            top: 0.0,
            cut,
            far: false,
            longer: [0.0; 2],
        };
        let look = |t: &mut Track, one: &Candidate, n: usize| (0..n).for_each(|_| t.see(one));
        let mut cup = unnamed();
        look(&mut cup, &seen(0.0, true), 200);
        assert!(cup.chance(0) < MAYBE, "{}", cup.chance(0));
        look(&mut cup, &seen(4.0, false), 6);
        assert!(cup.chance(0) > SURE, "{}", cup.chance(0));
        // What does not look like one is none, however little of it is seen.
        let mut wall = unnamed();
        look(&mut wall, &seen(-2.0, true), 200);
        look(&mut wall, &seen(4.0, false), 6);
        assert!(wall.chance(0) < MAYBE, "{}", wall.chance(0));
    }

    #[test]
    fn what_the_hand_holds_lies_nowhere() {
        let mut p = knows(&[RED]);
        p.held = Some(0);
        let mut image = from_above(&[([0.6, 0.0], 0.025, RED)]);
        let hand = [0.6, 0.0, 0.03 - BASE_Z];
        p.look(&mut image, Pose2d::new(0.0, 0.0, 0.0), 0.0, Some(hand));
        assert!(image.labels.contains(&HELD) && !image.labels.contains(&label(0)));
        assert!(p.memory[0].is_none());
    }

    #[test]
    fn what_it_knows_is_not_pushed_out_by_what_it_is_not_sure_of() {
        let mut p = knows(&[RED]);
        p.put(0, 3.0, 3.0, 0.025, 1.0);
        for i in 0..2 * MOST_TRACKS {
            p.tracks.push(Track {
                x_m: 5.0 + i as f64,
                y_m: 0.0,
                top_m: 0.1,
                weight: 5.0,
                time_s: 10.0 + i as f64,
                belief: vec![-0.1, 0.0],
                put: None,
                longer: [0.0; 3],
            });
        }
        let mut image = from_above(&[]);
        p.look(&mut image, Pose2d::new(0.0, 0.0, 0.0), 500.0, None);
        assert_eq!(p.tracks.len(), MOST_TRACKS);
        assert!(p.memory[0].is_some());
    }

    #[test]
    fn what_is_below_the_hand_is_not_in_it() {
        // For an outside program, which does not say what it took: the floor is no part of it.
        let mut p = knows(&[RED]);
        let mut image = from_above(&[([0.6, 0.0], 0.025, RED)]);
        let hand = [0.6, 0.0, 0.03 - BASE_Z];
        p.look(&mut image, Pose2d::new(0.0, 0.0, 0.0), 0.0, Some(hand));
        for (at, label) in image.base_points.iter().zip(&image.labels) {
            let floor = at[2] + BASE_Z < 0.01 && at[0].hypot(at[1]) > 0.0;
            let near = (at[0] - 0.6).hypot(at[1]) < IN_HAND_M;
            assert!(!floor || near || *label != HELD, "{at:?}");
        }
        assert!(image.labels.contains(&HELD));
    }

    #[test]
    fn a_pixel_at_the_edge_of_what_it_holds_is_no_obstacle() {
        let mut p = knows(&[RED]);
        p.held = Some(0);
        let mut image = from_above(&[([0.6, 0.0], 0.025, RED)]);
        let hand = [0.6, 0.0, 0.03 - BASE_Z];
        // Nothing around it is as high.
        let floor = |at: &[f32; 3]| at[2] + BASE_Z < 0.01;
        let alone = (image.base_points.iter())
            .position(|at| floor(at) && ((at[0] - 0.6).hypot(at[1]) - 0.07).abs() < 0.01)
            .unwrap();
        image.base_points[alone][2] = hand[2] + 0.05;
        p.look(&mut image, Pose2d::new(0.0, 0.0, 0.0), 0.0, Some(hand));
        assert_eq!(image.labels[alone], HELD);
    }

    #[test]
    fn what_it_put_down_is_where_it_put_it() {
        let mut p = knows(&[RED, GREEN]);
        look(&mut p, &[([0.65, 0.05], 0.025, RED)], 5);
        p.put(0, 2.0, 1.0, 0.05, 9.0);
        let seen = p.memory[0].unwrap();
        assert_eq!((seen.x_m, seen.y_m), (2.0, 1.0));
        assert!(p.sure(0) > 0.99);
        assert_eq!(p.on_floor(), [[2.0, 1.0]]);
    }

    #[test]
    fn what_it_put_down_stays_that_while_it_cannot_tell_what_it_sees() {
        let mut p = knows(&[RED, GREEN]);
        p.put(0, 0.65, 0.05, 0.05, 0.0);
        let image = from_above(&[([0.65, 0.05], 0.025, RED)]);
        let models: Vec<Model> = p.kinds.iter().map(|k| k.model.clone()).collect();
        let mut one = detect::find(&image, &models).0.remove(0);
        // Half behind the arm it looks a little more like something else, again and again.
        let mut see = |scores: [f32; 3], n: usize| {
            one.scores = scores.to_vec();
            for i in 1..=n {
                let known = p.tracks.len();
                p.track(&one, &image, Pose2d::default(), i as f64, known);
            }
            p.assign();
            (p.memory[0].is_some(), p.sure(1))
        };
        assert!(see([-1.0, -3.0, 0.0], 60).0);
        // Or from afar a little more like the other.
        assert!(see([-4.0, 0.0, -3.0], 60).0);
        // But another thing there is another thing.
        let (red, green) = see([-8.0, 0.0, -3.0], 60);
        assert!(!red && green > 0.9, "{red} {green}");
    }

    #[test]
    fn what_it_put_down_gets_no_lower_by_seeing_a_part_of_it() {
        let mut p = knows(&[RED]);
        p.put(0, 0.65, 0.05, 0.10, 0.0);
        look(&mut p, &[([0.65, 0.05], 0.025, RED)], 20);
        assert!(p.memory[0].unwrap().z_m > 0.099, "{:?}", p.memory[0]);
        // Higher than it was put is something it did not know yet.
        p.put(0, 0.65, 0.05, 0.02, 0.0);
        look(&mut p, &[([0.65, 0.05], 0.025, RED)], 20);
        assert!(p.memory[0].unwrap().z_m > 0.04, "{:?}", p.memory[0]);
    }

    #[test]
    fn what_looks_like_it_elsewhere_is_not_what_it_put_down() {
        let mut p = knows(&[RED]);
        p.put(0, 2.0, 1.0, 0.05, 0.0);
        // A part of it, or something else far away, seen last.
        for x in [2.09, 5.0] {
            let mut other = p.tracks[0].clone();
            (other.x_m, other.time_s, other.put) = (x, x, None);
            p.tracks.push(other);
        }
        p.assign();
        assert_eq!(p.memory[0].unwrap().x_m, 2.0);
        // It is, when it is gone from there.
        p.tracks.remove(0);
        p.assign();
        assert_eq!(p.memory[0].unwrap().x_m, 5.0);
    }

    #[test]
    fn what_it_took_is_not_where_it_was_any_more() {
        let mut p = knows(&[RED]);
        p.put(0, 5.0, 1.0, 0.5, 0.0);
        // Lifting it, the robot is not sure of it there any more, but has not seen it gone.
        p.tracks[0].belief = vec![0.0, 0.0];
        p.take(0);
        p.held = None;
        p.put(0, 2.0, 1.0, 0.05, 1.0);
        assert_eq!(p.tracks.len(), 1);
        assert_eq!(p.memory[0].unwrap().x_m, 2.0);
    }

    #[test]
    fn what_it_could_not_name_where_it_put_something_is_that() {
        let mut p = knows(&[RED, GREEN]);
        p.put(1, 2.0, 1.0, 0.05, 0.0);
        let mut unknown = p.tracks[0].clone();
        (unknown.x_m, unknown.put, unknown.belief) = (2.08, None, vec![-12.0, -12.0, 0.0]);
        p.tracks.push(unknown);
        p.put(0, 2.14, 1.0, 0.05, 1.0);
        assert_eq!(p.tracks.len(), 2);
        assert!(p.memory[0].is_some() && p.memory[1].is_some());
    }

    #[test]
    fn what_it_measured_gets_no_lower_by_seeing_a_part_of_it() {
        let mut p = knows(&[RED]);
        let block = [([0.65, 0.05], 0.025, RED)];
        look(&mut p, &block, 5);
        p.measured(0, 0.10);
        look(&mut p, &block, 20);
        assert!(p.memory[0].unwrap().z_m > 0.099, "{:?}", p.memory[0]);
    }

    #[test]
    fn the_edge_of_a_table_is_no_part_of_what_stands_on_it() {
        let mut p = knows(&[RED]);
        let image = from_above(&[([0.65, 0.05], 0.025, RED)]);
        let mut one = detect::find(&image, &[p.kinds[0].model.clone()]).0;
        let (mut one, here) = (one.remove(0), Pose2d::new(0.0, 0.0, 0.0));
        for i in 0..5 {
            p.track(&one, &image, here, i as f64, usize::from(i > 0));
        }
        // Like nothing it knows, right below.
        one.top -= 0.3;
        one.scores = vec![-3.0, 0.0];
        for i in 5..25 {
            let track = p.track(&one, &image, here, i as f64, p.tracks.len());
            p.doubt(
                std::slice::from_ref(&one),
                &[Ok(track)],
                p.tracks.len(),
                i as f64,
            );
        }
        p.assign();
        assert!((p.memory[0].unwrap().z_m - 0.05).abs() < 0.01);
        assert_eq!(p.tracks.len(), 2);
    }
}
