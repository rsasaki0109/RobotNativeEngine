//! The air a drone flies through: its drag, a steady wind and gusts.
//!
//! The wind is the same everywhere: buildings neither shelter from it nor
//! turn it, and no drone feels its own or another's downwash.

use crate::simulated::gaussian;
use rne_math::Vec3;
use rne_robot::MultirotorAir;
use rne_world::WorldRandom;

/// How long a gust lasts (s): the time in which it falls to 1/e.
const GUST_S: f64 = 4.0;
/// A gust's vertical part against each of its horizontal ones.
const GUST_UP: f64 = 0.5;

/// The air of a flight.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Air {
    /// Deceleration per airspeed (1/s).
    pub(crate) drag_s_inv: f64,
    /// The steady wind, towards +x (m/s).
    pub(crate) wind_m_s: f64,
    /// The standard deviation of the gusts along x and z (m/s).
    pub(crate) gust_m_s: f64,
}

/// The air around one drone. Each has gusts of its own.
pub(crate) struct Gusts {
    air: Air,
    gust: Vec3,
    rng: WorldRandom,
}

impl Gusts {
    pub(crate) fn new(air: Air, seed: u64) -> Self {
        Self {
            air,
            gust: Vec3::ZERO,
            rng: WorldRandom::new(seed),
        }
    }

    /// The air `dt_s` on: the gusts fade and new ones come, as strong on
    /// average whatever the step.
    pub(crate) fn step(&mut self, dt_s: f64) -> MultirotorAir {
        let keeps = (-dt_s / GUST_S).exp();
        let comes = self.air.gust_m_s * (1.0 - keeps * keeps).sqrt();
        let mut n = || comes * gaussian(&mut self.rng);
        self.gust = self.gust * keeps + Vec3::new(n(), GUST_UP * n(), n());
        MultirotorAir {
            linear_drag_s_inv: self.air.drag_s_inv,
            wind_m_s: Vec3::X * self.air.wind_m_s + self.gust,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gusts_are_as_strong_as_asked_and_blow_around_the_wind() {
        let air = Air {
            drag_s_inv: 0.25,
            wind_m_s: 3.0,
            gust_m_s: 1.5,
        };
        for dt_s in [0.05, 0.5] {
            let mut gusts = Gusts::new(air, 7);
            let n = 200_000;
            let (mut sum, mut squares) = (Vec3::ZERO, Vec3::ZERO);
            for _ in 0..n {
                let v = gusts.step(dt_s).wind_m_s - Vec3::X * air.wind_m_s;
                sum += v;
                squares += v * v;
            }
            let (mean, spread) = (sum / f64::from(n), squares / f64::from(n));
            assert!(mean.length() < 0.15, "{mean}");
            for (squared, wanted) in [(spread.x, 1.5_f64), (spread.y, 0.75), (spread.z, 1.5)] {
                assert!((squared.sqrt() - wanted).abs() < 0.1, "{spread}");
            }
        }
    }

    #[test]
    fn still_air_stays_still() {
        let mut gusts = Gusts::new(Air::default(), 7);
        for _ in 0..100 {
            assert_eq!(gusts.step(0.005), MultirotorAir::default());
        }
    }
}
