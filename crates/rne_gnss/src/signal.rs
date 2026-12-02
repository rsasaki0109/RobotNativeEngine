//! Signals and signal-level error models: carrier frequencies, antenna gain,
//! code and carrier tracking noise, and code/carrier multipath.

use crate::atmosphere::GPS_L1_HZ;
use crate::orbit::GnssSystem;
use crate::orbit::SPEED_OF_LIGHT_M_S;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// A simulated ranging signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum SignalKind {
    /// GPS L1 C/A.
    GpsL1Ca,
    /// GPS L2C.
    GpsL2C,
    /// Galileo E1 (B/C).
    GalE1,
    /// Galileo E5a.
    GalE5a,
    /// QZSS L1 C/A.
    QzsL1Ca,
    /// QZSS L2C.
    QzsL2C,
    /// BeiDou B1I.
    BdsB1I,
    /// BeiDou B3I.
    BdsB3I,
}

impl SignalKind {
    /// Every simulated signal.
    pub const ALL: [Self; 8] = [
        Self::GpsL1Ca,
        Self::GpsL2C,
        Self::GalE1,
        Self::GalE5a,
        Self::QzsL1Ca,
        Self::QzsL2C,
        Self::BdsB1I,
        Self::BdsB3I,
    ];

    /// The system transmitting the signal.
    pub fn system(self) -> GnssSystem {
        match self {
            Self::GpsL1Ca | Self::GpsL2C => GnssSystem::Gps,
            Self::GalE1 | Self::GalE5a => GnssSystem::Galileo,
            Self::QzsL1Ca | Self::QzsL2C => GnssSystem::Qzss,
            Self::BdsB1I | Self::BdsB3I => GnssSystem::BeiDou,
        }
    }

    /// Carrier frequency in Hz.
    pub fn frequency_hz(self) -> f64 {
        match self {
            Self::GpsL1Ca | Self::GalE1 | Self::QzsL1Ca => GPS_L1_HZ,
            Self::GpsL2C | Self::QzsL2C => 1_227.60e6,
            Self::GalE5a => 1_176.45e6,
            Self::BdsB1I => 1_561.098e6,
            Self::BdsB3I => 1_268.52e6,
        }
    }

    /// Carrier wavelength in meters.
    pub fn wavelength_m(self) -> f64 {
        SPEED_OF_LIGHT_M_S / self.frequency_hz()
    }

    /// Length of one code chip in meters.
    pub fn chip_length_m(self) -> f64 {
        match self {
            Self::GpsL1Ca | Self::GpsL2C | Self::GalE1 | Self::QzsL1Ca | Self::QzsL2C => {
                SPEED_OF_LIGHT_M_S / 1.023e6
            }
            Self::GalE5a | Self::BdsB3I => SPEED_OF_LIGHT_M_S / 10.23e6,
            Self::BdsB1I => SPEED_OF_LIGHT_M_S / 2.046e6,
        }
    }

    /// Received power relative to L1 C/A in dB.
    pub fn power_offset_db(self) -> f64 {
        match self {
            Self::GpsL1Ca | Self::GalE1 | Self::QzsL1Ca | Self::BdsB1I | Self::BdsB3I => 0.0,
            Self::GpsL2C | Self::QzsL2C => -1.5,
            Self::GalE5a => 1.0,
        }
    }

    /// Whether this is the system's first (L1-band) signal.
    pub fn is_primary(self) -> bool {
        matches!(
            self,
            Self::GpsL1Ca | Self::GalE1 | Self::QzsL1Ca | Self::BdsB1I
        )
    }

    /// Ionospheric delay at this frequency relative to L1.
    pub fn iono_scale(self) -> f64 {
        (GPS_L1_HZ / self.frequency_hz()).powi(2)
    }

    /// RINEX 3 observation code (frequency band and attribute), e.g. `1C`.
    pub fn rinex_code(self) -> &'static str {
        match self {
            Self::GpsL1Ca | Self::GalE1 | Self::QzsL1Ca => "1C",
            Self::GpsL2C | Self::QzsL2C => "2L",
            Self::GalE5a => "5Q",
            Self::BdsB1I => "2I",
            Self::BdsB3I => "6I",
        }
    }
}

/// Antenna pattern and tracking-loop parameters shared by all signals.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SignalConfig {
    /// Early-minus-late correlator spacing in chips.
    pub correlator_spacing_chips: f64,
    /// Delay-lock-loop noise bandwidth in Hz.
    pub dll_bandwidth_hz: f64,
    /// Phase-lock-loop noise bandwidth in Hz.
    pub pll_bandwidth_hz: f64,
    /// Coherent integration time in seconds.
    pub coherent_integration_s: f64,
    /// C/N0 of a direct L1 signal at zenith, in dB-Hz.
    pub cn0_zenith_dbhz: f64,
    /// C/N0 of a direct L1 signal at the horizon, in dB-Hz.
    pub cn0_horizon_dbhz: f64,
    /// Extra antenna loss for signals arriving from below the horizon, in dB.
    pub below_horizon_loss_db: f64,
    /// Minimum C/N0 for code tracking, in dB-Hz.
    pub tracking_threshold_dbhz: f64,
    /// Minimum C/N0 for carrier-phase lock, in dB-Hz.
    pub phase_lock_threshold_dbhz: f64,
    /// Cycle-slip probability per epoch at the phase-lock threshold; it falls
    /// linearly to zero 6 dB above it.
    pub slip_probability_at_threshold: f64,
    /// One-sigma Doppler noise in Hz.
    pub doppler_noise_hz: f64,
    /// Carrier phase outages of a receiver on the move (off by default).
    #[serde(default)]
    pub phase_outage: PhaseOutageConfig,
}

/// Carrier phase outages: the carrier loop of a low-cost receiver on a
/// moving vehicle drops its phase (or reports it with an unresolved
/// half-cycle) for a second or so, again and again, even on strong
/// signals, while the code keeps tracking. Each outage starts a new phase
/// arc with a new ambiguity.
///
/// Per signal, the phase alternates between usable and lost spells. Each
/// spell's length is exponential with a mean drawn when it starts: short
/// or long (the measured lengths are a mixture of the two, with a long
/// tail). Outage means are fixed; usable means are scaled so that the
/// share of the time the phase is lost follows the C/N0 tables
/// (interpolated between standing still and driving by speed).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PhaseOutageConfig {
    /// Share of the time without usable phase standing still:
    /// `(cn0_dbhz, share)` points, interpolated, held beyond the ends.
    pub still_lost_by_cn0: [(f64, f64); 7],
    /// The same at `moving_speed_m_s` or faster.
    pub moving_lost_by_cn0: [(f64, f64); 7],
    /// The speed from which the moving table applies, m/s (linear in
    /// between).
    pub moving_speed_m_s: f64,
    /// Outage lengths: the share of short ones, and the short and long
    /// means, seconds.
    pub outage_mix: (f64, f64, f64),
    /// Usable spell lengths (before scaling to the share): the share of
    /// short ones, and the short and long means, seconds.
    pub usable_mix: (f64, f64, f64),
}

/// The state of one signal's phase in [`PhaseOutageConfig`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PhaseSpell {
    /// Whether the phase is lost.
    pub lost: bool,
    /// Mean length of the current spell, seconds (0: none yet).
    pub mean_s: f64,
}

impl Default for PhaseOutageConfig {
    /// Off.
    fn default() -> Self {
        Self {
            still_lost_by_cn0: [(0.0, 0.0); 7],
            moving_lost_by_cn0: [(0.0, 0.0); 7],
            ..Self::urbannav_ublox()
        }
    }
}

impl PhaseOutageConfig {
    /// As the u-blox F9P of the UrbanNav Tokyo Shinjuku drive (19 December
    /// 2018, on a car roof) reported its GPS, Galileo and QZSS L1 phase at
    /// 5 Hz, counting a phase flagged with an unresolved half-cycle as
    /// lost: standing still it lost 96 % at 25-30 dB-Hz, 41 % at 30-35, 7 %
    /// at 35-40 and almost none above; driving (over 2 m/s) all below
    /// 30 dB-Hz, 95 % at 30-35, 70 % at 35-40, 43 % at 40-45 and 19 % above
    /// 45. Above 40 dB-Hz on the move an outage lasted 1.1 s on average
    /// (median 0.4 s, a tenth over 2.8 s: fitted as 65 % with a 0.4 s mean
    /// and 35 % with 2 s) and the phase between two of them 3.7 s (median
    /// 1.2 s, a tenth over 10.8 s: 60 % with 0.8 s and 40 % with 8 s).
    pub fn urbannav_ublox() -> Self {
        Self {
            still_lost_by_cn0: [
                (22.5, 1.0),
                (27.5, 0.96),
                (32.5, 0.41),
                (37.5, 0.07),
                (42.5, 0.02),
                (47.5, 0.0),
                (52.5, 0.0),
            ],
            moving_lost_by_cn0: [
                (22.5, 1.0),
                (27.5, 1.0),
                (32.5, 0.95),
                (37.5, 0.70),
                (42.5, 0.43),
                (47.5, 0.19),
                (52.5, 0.19),
            ],
            moving_speed_m_s: 2.0,
            outage_mix: (0.65, 0.4, 2.0),
            usable_mix: (0.6, 0.8, 8.0),
        }
    }

    /// Whether the model drops any phase.
    pub fn is_enabled(&self) -> bool {
        self.still_lost_by_cn0
            .iter()
            .chain(&self.moving_lost_by_cn0)
            .any(|(_, p)| *p > 0.0)
    }

    /// Whether the configuration is usable.
    pub fn is_valid(&self) -> bool {
        let table = |t: &[(f64, f64); 7]| {
            t.iter()
                .all(|(c, p)| c.is_finite() && (0.0..=1.0).contains(p))
                && t.windows(2).all(|w| w[0].0 <= w[1].0)
        };
        table(&self.still_lost_by_cn0)
            && table(&self.moving_lost_by_cn0)
            && self.moving_speed_m_s > 0.0
            && [self.outage_mix, self.usable_mix]
                .iter()
                .all(|(a, s1, s2)| (0.0..=1.0).contains(a) && *s1 > 0.0 && *s2 > 0.0)
    }

    /// The share of the time without phase at this C/N0 and speed.
    pub fn lost_share(&self, cn0_dbhz: f64, speed_m_s: f64) -> f64 {
        let interpolate = |t: &[(f64, f64); 7]| {
            if cn0_dbhz <= t[0].0 {
                return t[0].1;
            }
            for w in t.windows(2) {
                if cn0_dbhz <= w[1].0 {
                    let f = (cn0_dbhz - w[0].0) / (w[1].0 - w[0].0).max(1.0e-9);
                    return w[0].1 + f * (w[1].1 - w[0].1);
                }
            }
            t[t.len() - 1].1
        };
        let f = (speed_m_s / self.moving_speed_m_s).clamp(0.0, 1.0);
        (1.0 - f) * interpolate(&self.still_lost_by_cn0) + f * interpolate(&self.moving_lost_by_cn0)
    }

    /// The mean length of an outage, seconds.
    pub fn mean_outage_s(&self) -> f64 {
        let (a, s1, s2) = self.outage_mix;
        a * s1 + (1.0 - a) * s2
    }

    /// The phase `dt_s` after `spell`, given two uniform draws in `0..1`:
    /// `u` decides whether the spell ends, `v` how long the next one is.
    pub fn step(
        &self,
        spell: PhaseSpell,
        cn0_dbhz: f64,
        speed_m_s: f64,
        dt_s: f64,
        u: f64,
        v: f64,
    ) -> PhaseSpell {
        let share = self.lost_share(cn0_dbhz, speed_m_s);
        if share >= 0.999 {
            return PhaseSpell {
                lost: true,
                mean_s: 0.0,
            };
        }
        if share <= 0.0 {
            return PhaseSpell::default();
        }
        let ends = spell.mean_s <= 0.0 || u < 1.0 - (-dt_s.max(0.0) / spell.mean_s).exp();
        if !ends {
            return spell;
        }
        // A fresh signal starts in the state its share makes likelier.
        let lost = if spell.mean_s <= 0.0 {
            v < share
        } else {
            !spell.lost
        };
        let pick = |(a, s1, s2): (f64, f64, f64), w: f64| if w < a { s1 } else { s2 };
        let w = (v * 7919.0).fract();
        let mean_s = if lost {
            pick(self.outage_mix, w)
        } else {
            let (a, s1, s2) = self.usable_mix;
            let scale = self.mean_outage_s() * (1.0 - share) / share / (a * s1 + (1.0 - a) * s2);
            scale * pick(self.usable_mix, w)
        };
        PhaseSpell { lost, mean_s }
    }
}

impl Default for SignalConfig {
    fn default() -> Self {
        Self::gps_l1_ca()
    }
}

impl SignalConfig {
    /// A narrow-correlator geodetic-grade receiver with a patch antenna.
    pub fn gps_l1_ca() -> Self {
        Self {
            correlator_spacing_chips: 0.1,
            dll_bandwidth_hz: 1.0,
            pll_bandwidth_hz: 15.0,
            coherent_integration_s: 0.02,
            cn0_zenith_dbhz: 48.0,
            cn0_horizon_dbhz: 36.0,
            below_horizon_loss_db: 10.0,
            tracking_threshold_dbhz: 28.0,
            phase_lock_threshold_dbhz: 31.0,
            slip_probability_at_threshold: 0.05,
            doppler_noise_hz: 0.05,
            phase_outage: PhaseOutageConfig::default(),
        }
    }

    /// Whether every parameter is finite and in range.
    pub fn is_valid(&self) -> bool {
        self.correlator_spacing_chips > 0.0
            && self.correlator_spacing_chips <= 1.0
            && self.dll_bandwidth_hz > 0.0
            && self.pll_bandwidth_hz > 0.0
            && self.coherent_integration_s > 0.0
            && self.cn0_zenith_dbhz.is_finite()
            && self.cn0_horizon_dbhz.is_finite()
            && self.below_horizon_loss_db.is_finite()
            && self.below_horizon_loss_db >= 0.0
            && self.tracking_threshold_dbhz.is_finite()
            && self.phase_lock_threshold_dbhz.is_finite()
            && (0.0..=1.0).contains(&self.slip_probability_at_threshold)
            && self.doppler_noise_hz >= 0.0
            && self.phase_outage.is_valid()
    }

    /// This configuration with its antenna pattern fitted to measured C/N0:
    /// least squares of `cn0 = horizon + (zenith − horizon)·sin(elevation)`
    /// over `(elevation_rad, cn0_dbhz)` samples of direct signals, for
    /// example a real receiver's S1C against broadcast elevations
    /// (`rne_gnss::rinex_obs`). The samples are taken as GPS L1 C/A (the
    /// pattern's reference signal). `None` with fewer than two distinct
    /// elevations or non-finite values.
    pub fn fitted_to_cn0(&self, samples: &[(f64, f64)]) -> Option<Self> {
        let n = samples.len() as f64;
        if samples.len() < 2
            || samples
                .iter()
                .any(|(e, c)| !e.is_finite() || !c.is_finite())
        {
            return None;
        }
        let (sx, sy) = samples
            .iter()
            .fold((0.0, 0.0), |(a, b), (e, c)| (a + e.sin(), b + c));
        let (mx, my) = (sx / n, sy / n);
        let (sxy, sxx) = samples.iter().fold((0.0, 0.0), |(a, b), (e, c)| {
            let x = e.sin() - mx;
            (a + x * (c - my), b + x * x)
        });
        if sxx < 1e-12 {
            return None;
        }
        let slope = sxy / sxx;
        let horizon = my - slope * mx;
        Some(Self {
            cn0_horizon_dbhz: horizon,
            cn0_zenith_dbhz: horizon + slope,
            ..*self
        })
    }

    /// C/N0 of an unattenuated signal arriving at `elevation_rad` (antenna
    /// pattern only).
    pub fn antenna_cn0_dbhz(&self, signal: SignalKind, elevation_rad: f64) -> f64 {
        let pattern = if elevation_rad >= 0.0 {
            self.cn0_horizon_dbhz
                + (self.cn0_zenith_dbhz - self.cn0_horizon_dbhz) * elevation_rad.sin()
        } else {
            self.cn0_horizon_dbhz - self.below_horizon_loss_db
        };
        pattern + signal.power_offset_db()
    }

    /// One-sigma code tracking noise of an early-minus-late power DLL, meters.
    pub fn dll_noise_std_m(&self, signal: SignalKind, cn0_dbhz: f64) -> f64 {
        let cn0 = 10.0_f64.powf(cn0_dbhz / 10.0);
        let d = self.correlator_spacing_chips;
        let variance_chips2 = self.dll_bandwidth_hz * d / (2.0 * cn0)
            * (1.0 + 2.0 / ((2.0 - d) * self.coherent_integration_s * cn0));
        signal.chip_length_m() * variance_chips2.sqrt()
    }

    /// One-sigma carrier tracking noise of a Costas PLL, in cycles.
    pub fn pll_noise_std_cycles(&self, cn0_dbhz: f64) -> f64 {
        let cn0 = 10.0_f64.powf(cn0_dbhz / 10.0);
        let variance_rad2 =
            self.pll_bandwidth_hz / cn0 * (1.0 + 1.0 / (2.0 * self.coherent_integration_s * cn0));
        variance_rad2.sqrt() / TAU
    }

    /// Code-phase error in meters from one replica with `relative_amplitude`
    /// (to the tracked signal) delayed by `excess_delay_m`: the narrow
    /// correlator multipath envelope at the geometric carrier phase.
    pub fn multipath_code_error_m(
        &self,
        signal: SignalKind,
        relative_amplitude: f64,
        excess_delay_m: f64,
    ) -> f64 {
        let chip = signal.chip_length_m();
        let tau = excess_delay_m / chip;
        let half = 0.5 * self.correlator_spacing_chips;
        if !(0.0..1.0 + half).contains(&tau) {
            return 0.0;
        }
        let phase = TAU * excess_delay_m / signal.wavelength_m();
        let in_phase = relative_amplitude * phase.cos();
        let denominator = (1.0 + in_phase).max(0.05);
        let lever_chips = if tau < half {
            tau
        } else if tau < 1.0 - half {
            half
        } else {
            0.5 * (1.0 + half - tau)
        };
        chip * in_phase * lever_chips / denominator
    }

    /// Carrier-phase error in meters from replicas `(relative amplitude,
    /// excess delay)` within one chip of the tracked signal.
    pub fn multipath_phase_error_m(&self, signal: SignalKind, replicas: &[(f64, f64)]) -> f64 {
        let (re, im) = composite(signal, replicas);
        im.atan2(re) / TAU * signal.wavelength_m()
    }

    /// Power change in dB when replicas interfere with the tracked signal.
    pub fn multipath_fading_db(&self, signal: SignalKind, replicas: &[(f64, f64)]) -> f64 {
        let (re, im) = composite(signal, replicas);
        10.0 * (re * re + im * im).max(1.0e-3).log10()
    }
}

/// Phasor sum of the tracked signal and the replicas that share its
/// correlation peak.
fn composite(signal: SignalKind, replicas: &[(f64, f64)]) -> (f64, f64) {
    let (mut re, mut im) = (1.0, 0.0);
    for &(amplitude, delay_m) in replicas {
        if !(0.0..signal.chip_length_m()).contains(&delay_m) {
            continue;
        }
        let phase = TAU * delay_m / signal.wavelength_m();
        re += amplitude * phase.cos();
        im += amplitude * phase.sin();
    }
    (re, im)
}

#[cfg(test)]
mod tests {

    #[test]
    fn phase_outages_follow_the_measured_shares_and_durations() {
        let off = PhaseOutageConfig::default();
        assert!(off.is_valid() && !off.is_enabled());
        assert!(
            !off.step(PhaseSpell::default(), 45.0, 10.0, 0.2, 0.0, 0.5)
                .lost
        );
        let config = PhaseOutageConfig::urbannav_ublox();
        assert!(config.is_valid() && config.is_enabled());
        assert!((config.lost_share(42.5, 0.0) - 0.02).abs() < 1.0e-9);
        assert!((config.lost_share(42.5, 5.0) - 0.43).abs() < 1.0e-9);
        assert!((config.lost_share(42.5, 1.0) - 0.225).abs() < 1.0e-9);
        // A long run at 5 Hz, driving at 42.5 dB-Hz.
        let mut rng = rne_core::DeterministicRng::new(7);
        let mut spell = PhaseSpell::default();
        let (mut lost_epochs, mut usable_runs, mut run) = (0, Vec::new(), 0);
        let n = 400_000;
        for _ in 0..n {
            let (u, v) = (rng.uniform_f64(0.0, 1.0), rng.uniform_f64(0.0, 1.0));
            let next = config.step(spell, 42.5, 10.0, 0.2, u, v);
            if next.lost {
                lost_epochs += 1;
                if run > 0 {
                    usable_runs.push(run);
                }
                run = 0;
            } else {
                run += 1;
            }
            spell = next;
        }
        let share = f64::from(lost_epochs) / f64::from(n);
        assert!((share - 0.43).abs() < 0.03, "{share}");
        // Usable spells have a long tail: the mean well above the median.
        usable_runs.sort_unstable();
        let mean = usable_runs.iter().sum::<u32>() as f64 / usable_runs.len() as f64;
        let median = f64::from(usable_runs[usable_runs.len() / 2]);
        assert!(mean > 1.8 * median, "{mean} {median}");
    }

    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn signal_constants() {
        assert_relative_eq!(
            SignalKind::GpsL1Ca.wavelength_m(),
            0.190_294,
            epsilon = 1e-5
        );
        assert_relative_eq!(SignalKind::GpsL2C.wavelength_m(), 0.244_210, epsilon = 1e-5);
        assert_relative_eq!(SignalKind::GalE5a.chip_length_m(), 29.305, epsilon = 1e-3);
        assert_relative_eq!(SignalKind::GpsL2C.iono_scale(), 1.6469, epsilon = 1e-3);
    }

    #[test]
    fn tracking_noise_falls_with_cn0() {
        let config = SignalConfig::default();
        let strong = config.dll_noise_std_m(SignalKind::GpsL1Ca, 48.0);
        let weak = config.dll_noise_std_m(SignalKind::GpsL1Ca, 30.0);
        assert!(strong < 0.3, "{strong}");
        assert!(weak > 4.0 * strong);
        // E5a's ten times faster chipping gives ten times lower code noise.
        assert_relative_eq!(
            config.dll_noise_std_m(SignalKind::GalE5a, 48.0) * 10.0,
            config.dll_noise_std_m(SignalKind::GalE1, 48.0),
            epsilon = 1e-9
        );
        // Millimetre-level carrier noise at 48 dB-Hz.
        let phase_m = config.pll_noise_std_cycles(48.0) * SignalKind::GpsL1Ca.wavelength_m();
        assert!(phase_m < 0.002, "{phase_m}");
    }

    #[test]
    fn multipath_error_is_bounded_and_vanishes_past_one_chip() {
        let config = SignalConfig::default();
        let signal = SignalKind::GpsL1Ca;
        let half = 0.5 * config.correlator_spacing_chips * signal.chip_length_m();
        for step in 0..400 {
            let error = config.multipath_code_error_m(signal, 0.5, step as f64);
            assert!(error.abs() <= half + 1e-9, "delay {step}: {error}");
        }
        assert_eq!(
            config.multipath_code_error_m(signal, 0.5, 1.1 * signal.chip_length_m()),
            0.0
        );
        // In phase: the linear part of the envelope.
        let delay = 10.0 * signal.wavelength_m();
        assert_relative_eq!(
            config.multipath_code_error_m(signal, 0.3, delay),
            0.3 * delay / 1.3,
            epsilon = 1e-9
        );
    }

    #[test]
    fn carrier_multipath_is_at_most_a_quarter_wavelength() {
        let config = SignalConfig::default();
        let signal = SignalKind::GpsL1Ca;
        let lambda = signal.wavelength_m();
        let mut worst: f64 = 0.0;
        for step in 0..200 {
            let delay = step as f64 * lambda / 50.0;
            worst = worst.max(
                config
                    .multipath_phase_error_m(signal, &[(0.9, delay)])
                    .abs(),
            );
        }
        assert!(
            worst < 0.25 * lambda + 1e-9 && worst > 0.15 * lambda,
            "{worst}"
        );
        assert!(config.multipath_fading_db(signal, &[(0.5, 0.5 * lambda)]) < -5.0);
    }

    #[test]
    fn cn0_fit_recovers_a_known_pattern() {
        let truth = SignalConfig {
            cn0_horizon_dbhz: 31.0,
            cn0_zenith_dbhz: 52.0,
            ..SignalConfig::default()
        };
        let samples: Vec<(f64, f64)> = (10..90)
            .step_by(5)
            .map(|d| {
                let e = f64::from(d).to_radians();
                (e, truth.antenna_cn0_dbhz(SignalKind::GpsL1Ca, e))
            })
            .collect();
        let fitted = SignalConfig::default().fitted_to_cn0(&samples).unwrap();
        assert!((fitted.cn0_horizon_dbhz - 31.0).abs() < 1e-9);
        assert!((fitted.cn0_zenith_dbhz - 52.0).abs() < 1e-9);
        assert!(SignalConfig::default()
            .fitted_to_cn0(&[(0.3, 40.0)])
            .is_none());
        assert!(SignalConfig::default()
            .fitted_to_cn0(&[(0.3, 40.0), (0.3, 41.0)])
            .is_none());
    }
}
