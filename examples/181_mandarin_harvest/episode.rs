//! One take: a grove, its light, and a hand that picks in it.

use crate::arm::{crate_on, Posed, Ride, RIDE_HZ};
use crate::form::Chance;
use crate::grove::{scene, Grove, Seen, Thing};
use crate::hand::GRIP;
use crate::paint::Ground;
use crate::pick::{crate_pose, plan, Moment, Phase, Pick};
use crate::pile::{Lying, Pile};
use crate::weather::Weather;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::Camera;
use rne_render_cpu::{CpuRenderOutput, PathTracer, PathTracerConfig, PreparedScene};

/// Light of a day.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Sky {
    Clear,
    Cloudy,
    Evening,
}

impl Sky {
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Clear => "clear",
            Self::Cloudy => "cloudy",
            Self::Evening => "evening",
        }
    }
}

/// What differs from take to take.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Setting {
    pub(crate) seed: u64,
    pub(crate) ground: Ground,
    pub(crate) sky: Sky,
    pub(crate) weather: Weather,
    /// Toward the sun: above the horizon, and to the right of the viewer's
    /// back.
    pub(crate) sun_up: f64,
    pub(crate) sun_right: f64,
    /// How far leaves swing.
    pub(crate) wind_rad: f64,
    /// What the camera makes of the light.
    pub(crate) exposure: f64,
    /// Fruits in the crate to begin with.
    pub(crate) crated: usize,
    /// Whether the hand is on an arm, which rides on a deck with the crate.
    pub(crate) arm: bool,
}

impl Setting {
    /// Throws the dice for everything.
    pub(crate) fn of(seed: u64) -> Self {
        let mut chance = Chance::new(seed, 9);
        let grounds = [Ground::DryGrass, Ground::WhiteSheet, Ground::Earth];
        let skies = [Sky::Clear, Sky::Cloudy, Sky::Evening];
        let sky = skies[chance.one_of(3)];
        Self {
            seed,
            ground: grounds[chance.one_of(3)],
            sky,
            weather: Weather::Dry,
            sun_up: if sky == Sky::Evening {
                chance.within(0.25, 0.45)
            } else {
                chance.within(0.7, 1.1)
            },
            sun_right: chance.within(-1.1, 1.1),
            wind_rad: chance.within(0.01, 0.07),
            exposure: chance.within(0.85, 1.15),
            crated: 60 + chance.one_of(150),
            arm: false,
        }
    }

    /// The same take in this weather. It neither rains nor snows from a clear sky.
    pub(crate) fn under(self, weather: Weather) -> Self {
        let sky = if weather == Weather::Dry {
            self.sky
        } else {
            Sky::Cloudy
        };
        Self {
            sky,
            weather,
            ..self
        }
    }

    /// The light for the renderer.
    pub(crate) fn light(&self, samples: u32, seed: u64) -> PathTracerConfig {
        let (up, right) = (self.sun_up, self.sun_right);
        let sun = [right.sin() * up.cos(), up.sin(), right.cos() * up.cos()];
        // A camera takes less light where all is white.
        let metered = if self.ground == Ground::WhiteSheet {
            0.72
        } else {
            1.0
        };
        let clear = PathTracerConfig {
            samples,
            sun_direction: sun.map(|x| x as f32),
            sun_rgb: [4.2, 3.8, 3.1],
            sun_radius_rad: 0.006,
            zenith_rgb: [0.16, 0.30, 0.62],
            horizon_rgb: [0.55, 0.68, 0.88],
            exposure: (self.exposure * metered) as f32,
            lens_radius_m: 0.0006,
            focus_m: 0.35,
            seed,
            threads: 1,
            ..PathTracerConfig::default()
        };
        match (self.sky, self.weather) {
            (_, Weather::Rain) => PathTracerConfig {
                sun_rgb: [0.0; 3],
                zenith_rgb: [1.25, 1.33, 1.42],
                horizon_rgb: [0.95, 1.01, 1.07],
                exposure: clear.exposure * 1.35,
                ..clear
            },
            (_, Weather::Snow) => PathTracerConfig {
                sun_rgb: [0.0; 3],
                zenith_rgb: [1.55, 1.62, 1.72],
                horizon_rgb: [1.25, 1.31, 1.38],
                exposure: clear.exposure * 1.25,
                ..clear
            },
            (Sky::Clear, _) => clear,
            (Sky::Cloudy, _) => PathTracerConfig {
                sun_rgb: [0.9, 0.9, 0.9],
                sun_radius_rad: 0.35,
                zenith_rgb: [1.95, 2.02, 2.12],
                horizon_rgb: [1.35, 1.42, 1.50],
                ..clear
            },
            (Sky::Evening, _) => PathTracerConfig {
                sun_rgb: [4.6, 3.0, 1.5],
                zenith_rgb: [0.20, 0.28, 0.48],
                horizon_rgb: [0.85, 0.68, 0.52],
                ..clear
            },
        }
    }
}

/// Everything that moves, at an instant.
#[derive(Clone, Debug)]
pub(crate) struct Frame {
    pub(crate) time_s: f64,
    pub(crate) moment: Moment,
    /// The arm behind the hand.
    pub(crate) arm: Option<Posed>,
    /// The fruit that the hand is after.
    pub(crate) target: usize,
    /// Fruits off the tree, and those of them that the hand put into the crate,
    /// in that order.
    pub(crate) gone: Vec<usize>,
    pub(crate) crated: Vec<usize>,
    /// The fruit in the hand, or that falls, and its pose.
    pub(crate) held: Option<(usize, Transform3)>,
    /// Fruits in the crate; the first `before` were there.
    pub(crate) lying: Vec<Lying>,
    pub(crate) before: usize,
}

/// A take, ready to be rendered.
#[allow(missing_debug_implementations)] // Pictures and meshes.
pub(crate) struct Episode {
    pub(crate) setting: Setting,
    pub(crate) grove: Grove,
    pub(crate) picks: Vec<Pick>,
    pub(crate) frames: Vec<Frame>,
    /// Where a second camera looks from, in place of the one on the hand.
    pub(crate) view: Option<Transform3>,
}

/// A frame as the camera sees it.
#[allow(missing_debug_implementations)] // Mostly pixels.
pub(crate) struct Shot {
    pub(crate) camera: Camera,
    pub(crate) output: CpuRenderOutput,
    /// What moves; the items of the picture begin with what stands still.
    pub(crate) things: Vec<Thing>,
    pub(crate) seen: Vec<Seen>,
}

impl Episode {
    /// Lets the hand pick this many fruits, or as many as it can reach.
    pub(crate) fn act(setting: Setting, count: usize, frames_hz: f64) -> Self {
        let grove = Grove::new(&setting);
        let picks = plan(&grove.tree, count);
        Self::play(setting, grove, picks, frames_hz)
    }

    /// Goes through these picks.
    pub(crate) fn play(setting: Setting, grove: Grove, picks: Vec<Pick>, frames_hz: f64) -> Self {
        let mut pile = Pile::new(setting.seed, setting.crated);
        let before = pile.lying().len();
        let mut frames = Vec::new();
        let (mut gone, mut crated) = (Vec::new(), Vec::new());
        let (mut start_s, mut follow) = (0.0, None);
        for pick in &picks {
            let ride = pick.shoulder(0.0).map(|_| {
                // An arm that cannot go on as it is begins anew.
                Ride::of(pick, follow, pick.long_s)
                    .or_else(|| Ride::of(pick, None, pick.long_s))
                    .expect("the arm follows")
            });
            follow = ride.as_ref().map(|ride| ride.end);
            let cut_off_s = pick.cut_off_s();
            let fruit = &grove.tree.fruits[pick.fruit];
            let hung = Transform3 {
                translation: fruit.at,
                rotation: Quat::from_rotation_y(fruit.turn),
                scale: Vec3::ONE,
            };
            // As it is in the hand from the cut until it is let go.
            let grasp = pick
                .at(cut_off_s)
                .stand
                .pose()
                .inverse()
                .mul_transform(&hung);
            let held_at = |time_s: f64| pick.at(time_s).stand.pose().mul_transform(&grasp);
            let mut let_go = false;
            for k in 0..(pick.long_s * frames_hz).round() as usize {
                let time_s = k as f64 / frames_hz;
                let moment = pick.at(time_s);
                let step = (time_s * RIDE_HZ).round() as usize;
                let arm = ride.as_ref().map(|ride| ride.steps[step]);
                let into = arm
                    .map_or_else(crate_pose, |arm| crate_on(arm.shoulder))
                    .inverse();
                let mut held = None;
                if moment.cut && !pick.holds {
                    if gone.last() != Some(&pick.fruit) {
                        gone.push(pick.fruit);
                    }
                    let mut at = hung;
                    at.translation.y -= 4.905 * (time_s - cut_off_s).powi(2);
                    held = (at.translation.y > fruit.radius_m).then_some((pick.fruit, at));
                } else if moment.cut && !let_go {
                    if gone.last() != Some(&pick.fruit) {
                        gone.push(pick.fruit);
                    }
                    let at = held_at(time_s);
                    if moment.let_go {
                        let before = held_at(time_s - 1.0e-3);
                        let speed = (at.translation - before.translation) / 1.0e-3;
                        let inside = into.mul_transform(&at);
                        pile.put(
                            fruit.radius_m,
                            fruit.tint,
                            inside.translation,
                            inside.rotation,
                            into.rotation * speed,
                        );
                        crated.push(pick.fruit);
                        let_go = true;
                    } else {
                        held = Some((pick.fruit, at));
                    }
                }
                frames.push(Frame {
                    time_s: start_s + time_s,
                    moment,
                    arm,
                    target: pick.fruit,
                    gone: gone.clone(),
                    crated: crated.clone(),
                    held,
                    lying: pile.lying(),
                    before,
                });
                pile.run(1.0 / frames_hz);
            }
            start_s += pick.long_s;
        }
        Self {
            setting,
            grove,
            picks,
            frames,
            view: None,
        }
    }

    /// Takes a picture of a frame, with this many light paths a pixel, on one
    /// thread.
    pub(crate) fn shoot(&self, frame: usize, size: [u32; 2], samples: u32) -> Shot {
        let seed = self.setting.seed ^ (frame as u64) << 20;
        let light = self.setting.light(samples, seed);
        shoot(&self.grove, &self.frames[frame], light, size, self.view)
    }

    /// Keeps this many frames, by chance, most of them from before the cut, and
    /// has the camera stray from its path in those: not every picture is to have
    /// its fruit in the middle.
    pub(crate) fn scatter(&mut self, count: usize) {
        let mut chance = Chance::new(self.setting.seed, 10);
        let all = std::mem::take(&mut self.frames);
        while self.frames.len() < count {
            let mut frame = all[chance.one_of(all.len())].clone();
            let early = matches!(
                frame.moment.phase,
                Phase::Look | Phase::Approach | Phase::Reach
            );
            if !early && chance.is(0.75) {
                continue;
            }
            if early {
                let far = self.off_grip_m(&frame).clamp(0.03, 0.4);
                let stand = &mut frame.moment.stand;
                stand.at += chance.direction() * (0.5 * far * chance.within(0.0, 1.0));
                stand.turn += chance.within(-0.3, 0.3);
                stand.dip += chance.within(-0.25, 0.25);
            }
            self.frames.push(frame);
        }
    }

    /// How far the middle of the target is from where the hand holds it.
    pub(crate) fn off_grip_m(&self, frame: &Frame) -> f64 {
        let grip = frame.moment.stand.pose().transform_point(GRIP);
        (self.grove.tree.fruits[frame.target].at - grip).length()
    }
}

/// Takes a picture of an instant in this light,
/// with the camera on the hand, or another that stands elsewhere.
pub(crate) fn shoot(
    grove: &Grove,
    now: &Frame,
    light: PathTracerConfig,
    size: [u32; 2],
    view: Option<Transform3>,
) -> Shot {
    let eye = view.unwrap_or_else(|| now.moment.stand.pose());
    let (things, seen) = grove.now(now, eye.translation);
    let mut prepared = PreparedScene::upon(grove.prepared.clone(), &scene(&things));
    let first = grove.still.len();
    prepared.shine_through(|item| things[item - first].through);
    let mut camera = Camera::new(size[0], size[1], 60.0_f64.to_radians());
    camera.near_m = 0.01;
    camera.far_m = 60.0;
    let output = PathTracer::new(light).render(&camera, &eye, &prepared);
    Shot {
        camera,
        output,
        things,
        seen,
    }
}
