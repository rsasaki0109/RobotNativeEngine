//! How a cherry tomato crop grows from day to day: nodes, leaf area and dry
//! weight after the reduced TOMGRO model (Jones, Kenig and Vallejos 1999, with
//! the photosynthesis of Jones et al. 1991), and when trusses flower, how long
//! fruits need and how fast each can grow after de Koning (1994).
//!
//! Chosen and not from there: that a cherry tomato weighs 14 g when it has all it can
//! use and holds half more dry matter than a round one, flowers open 16 h apart on a
//! truss, a truss follows every third leaf from the ninth on and flowers six nodes below
//! the tip, a leaf spreads over twelve nodes, and growers take off the leaves below the
//! truss that turns red. So the leaf area is less than in the model, which keeps them.

use crate::form::Chance;

/// Plants on a square meter of ground.
pub(crate) const PLANTS_M2: f64 = 2.5;
/// Nodes in a day where it is best for them.
const NODES_DAY: f64 = 0.5;
/// Leaf area on the ground: by node, how soon, and from which node on.
const LEAF_M2: f64 = 0.038;
const LEAF_RISE: f64 = 0.169;
const LEAF_FROM: f64 = 16.0;
/// A leaf spreads until this many nodes are above it.
const SPREADS: f64 = 12.0;
/// Dry weight of a new node with its leaf, and what goes with a leaf that is taken off.
const NODE_G: f64 = 8.0;
const LOST_G: f64 = 2.0;
/// Light: use of carbon dioxide, grams of sugar in an hour from a micromole in a
/// second, shade, what passes a leaf, yield.
const TAU: f64 = 0.0693;
const GRAMS: f64 = 30.0e-6 * 3600.0;
const SHADE: f64 = 0.58;
const PASSES: f64 = 0.1;
const QUANTUM: f64 = 0.0645;
const CO2_PPM: f64 = 400.0;
/// Respiration at 20 degrees, and its rise with ten more.
const BREATH: f64 = 0.016;
const BREATH_RISE: f64 = 1.4;
/// Dry weight from a gram of sugar.
const BUILDS: f64 = 0.7;
const TO_FRUIT: f64 = 0.8;
const TURNS: f64 = 0.135;
const TOO_HOT: f64 = 24.4;

/// The first truss is above this leaf, and one follows every third.
pub(crate) const FIRST_TRUSS: usize = 9;
pub(crate) const LEAVES_A_TRUSS: usize = 3;
/// A truss flowers when this many nodes are above it.
const ABOVE_FLOWER: f64 = 6.0;
pub(crate) const FLOWERS: usize = 18;
const FLOWER_EVERY_D: f64 = 0.67;
/// Share of the flowers that become fruits.
const SETS: f64 = 0.93;
/// From here on a fruit loses its green.
pub(crate) const TURNS_RED: f64 = 0.86;
/// Fresh weight of a fruit that lacks nothing, and its dry part when ripe and when set.
const FRUIT_G: f64 = 14.0;
const DRY: [f64; 2] = [0.102, 0.084];

/// A day in the house.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Day {
    /// Sunlight on the crop.
    pub(crate) sun_mj_m2: f64,
    pub(crate) hours: f64,
    /// By day and by night.
    pub(crate) warm_c: [f64; 2],
}

impl Day {
    pub(crate) fn mean_c(&self) -> f64 {
        (self.warm_c[0] * self.hours + self.warm_c[1] * (24.0 - self.hours)) / 24.0
    }
}

/// A fruit, from its flower on.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fruit {
    pub(crate) truss: usize,
    pub(crate) place: usize,
    /// From 0 when it flowers to 1 when it is ripe.
    pub(crate) ripe: f64,
    age_d: f64,
    dry_g: f64,
}

impl Fruit {
    /// Whether it is still a flower.
    pub(crate) fn flowers(&self) -> bool {
        self.ripe < 0.07
    }

    pub(crate) fn fresh_g(&self) -> f64 {
        let s = self.ripe.min(1.0);
        self.dry_g / (DRY[0] + (DRY[1] - DRY[0]) * (2.0 * s - s * s))
    }

    /// The width of its ball, in water.
    pub(crate) fn radius_m(&self) -> f64 {
        (self.fresh_g() * 1.0e-6 * 3.0 / (4.0 * std::f64::consts::PI)).cbrt()
    }

    /// What it would grow in a day if it lacked nothing.
    fn wants_g(&self, ripens: f64) -> f64 {
        let most = 1.082 * FRUIT_G * DRY[1];
        let middle = 0.396 / ripens * (1.0 + 0.446 * (-0.219 * (self.truss + 1) as f64).exp());
        let steep = 1.0 / (2.44 + 0.403 * middle);
        let e = (-steep * (self.age_d - middle)).exp();
        most * (-e).exp() * steep * e
    }
}

/// A plant, in a crop of its like.
#[derive(Clone, Debug)]
pub(crate) struct Plant {
    pub(crate) day: usize,
    pub(crate) nodes: f64,
    /// Area of each leaf from below, zero for those taken off.
    pub(crate) leaves_m2: Vec<f64>,
    /// Trusses that have been picked.
    pub(crate) picked: usize,
    /// On a square meter: all above ground, and what was picked.
    pub(crate) dry_g_m2: f64,
    pub(crate) fruits: Vec<Fruit>,
    pub(crate) picked_g_m2: f64,
    /// Nobody picks: ripe trusses stay where they are.
    pub(crate) left_alone: bool,
    /// Flowers that have opened on each truss.
    flowered: Vec<usize>,
    /// Light of the last days, for how fast fruits ripen.
    sun: Vec<f64>,
}

/// How much faster or slower nodes come at this warmth.
fn nodes_by(c: f64) -> f64 {
    (0.25 + 0.025 * c).min(1.0).min((2.5 - 0.05 * c).max(0.0))
}

/// Sugar that a square meter makes in an hour.
fn sugar(ppfd: f64, lai: f64) -> f64 {
    let gas = (1.0 - PASSES) * TAU * CO2_PPM;
    let light = QUANTUM * SHADE * ppfd;
    GRAMS * TAU * CO2_PPM / SHADE * ((gas + light) / (gas + light * (-SHADE * lai).exp())).ln()
}

impl Plant {
    /// Just set out, a little ahead of others or behind.
    pub(crate) fn young(chance: &mut Chance) -> Self {
        let nodes = 7.0 + chance.within(-0.8, 0.8);
        let mut plant = Self {
            day: 0,
            nodes,
            leaves_m2: Vec::new(),
            picked: 0,
            dry_g_m2: PLANTS_M2 * 3.0,
            fruits: Vec::new(),
            picked_g_m2: 0.0,
            left_alone: false,
            flowered: Vec::new(),
            sun: Vec::new(),
        };
        plant.spread(LEAF_M2 / LEAF_RISE * (1.0 + (LEAF_RISE * (nodes - LEAF_FROM)).exp()).ln());
        plant
    }

    /// Leaf area on the same area of ground.
    pub(crate) fn lai(&self) -> f64 {
        PLANTS_M2 * self.leaves_m2.iter().sum::<f64>()
    }

    /// The lowest leaf that is still there.
    pub(crate) fn first_leaf(&self) -> usize {
        self.leaves_m2
            .iter()
            .take_while(|area| **area == 0.0)
            .count()
    }

    /// Gives this much area to the leaves that still spread.
    fn spread(&mut self, area_m2: f64) {
        self.leaves_m2.resize(self.nodes as usize, 0.0);
        let first = self.first_leaf();
        let shares: Vec<f64> = (0..self.leaves_m2.len())
            .map(|k| {
                let above = self.nodes - k as f64;
                let there = k >= first || self.day == 0;
                if there {
                    (above * (SPREADS - above)).max(0.0)
                } else {
                    0.0
                }
            })
            .collect();
        let all: f64 = shares.iter().sum();
        for (leaf, share) in self.leaves_m2.iter_mut().zip(shares) {
            *leaf += area_m2 * share / all;
        }
    }

    /// Trusses that have flowered, counted from below, with a part of the next.
    pub(crate) fn trusses(&self) -> f64 {
        let above = self.nodes - ABOVE_FLOWER - FIRST_TRUSS as f64;
        (above / LEAVES_A_TRUSS as f64).max(0.0)
    }

    /// Share of its way to ripeness that a fruit goes in a day.
    fn ripens(&self, c: f64, truss: usize) -> f64 {
        let last = &self.sun[self.sun.len().saturating_sub(21)..];
        let sun = last.iter().sum::<f64>() / last.len() as f64;
        0.0165 + 0.0012 * sun.max(0.5).ln() - 0.00005 * (truss + 1) as f64
            + 0.021_31 * (c / 20.0).ln()
    }

    /// Lets a day go by.
    pub(crate) fn live(&mut self, day: &Day, chance: &mut Chance) {
        self.sun.push(day.sun_mj_m2);
        let (c, before) = (day.mean_c(), self.nodes);
        let by = (0..24).map(|h| nodes_by(day.warm_c[usize::from(f64::from(h) >= day.hours)]));
        let new = NODES_DAY * by.sum::<f64>() / 24.0;
        let bent = (LEAF_RISE * (before - LEAF_FROM)).exp();
        let spread = LEAF_M2 * bent / (1.0 + bent) * new;
        // Sugar over the day, which is as long as half a wave.
        let most = day.sun_mj_m2 * 2.15e6 * std::f64::consts::PI / 2.0 / (day.hours * 3600.0);
        let (steps, lai) = (24, self.lai());
        let made: f64 = (0..steps)
            .map(|k| {
                let part = (f64::from(k) + 0.5) / f64::from(steps);
                sugar(most * (std::f64::consts::PI * part).sin(), lai)
            })
            .sum::<f64>()
            * day.hours
            / f64::from(steps);
        let breath = BREATH * BREATH_RISE.powf((c - 20.0) / 10.0) * (self.dry_g_m2);
        let roots = (0.18 - 0.0032 * before).max(0.02);
        let grown = (BUILDS * (made - breath) * (1.0 - roots)).max(0.0);
        // Fruits take what they can use, at most their share.
        let ripens: Vec<f64> = self
            .fruits
            .iter()
            .map(|f| self.ripens(c, f.truss))
            .collect();
        let wants: Vec<f64> = self
            .fruits
            .iter()
            .zip(&ripens)
            .map(|(f, r)| f.wants_g(*r))
            .collect();
        let wanted = PLANTS_M2 * wants.iter().sum::<f64>();
        let hot = (1.0 - 0.154 * (day.warm_c[0] - TOO_HOT)).clamp(0.0, 1.0);
        let cold = (0.0625 * (c - 8.5)).clamp(0.0, 1.0);
        let first = FIRST_TRUSS as f64 + ABOVE_FLOWER;
        let share = TO_FRUIT * cold * hot * (1.0 - (-TURNS * (before - first).max(0.0)).exp());
        let given = if wanted > 0.0 {
            (grown * share / wanted).min(1.0)
        } else {
            0.0
        };
        for ((fruit, want), ripens) in self.fruits.iter_mut().zip(&wants).zip(&ripens) {
            fruit.dry_g += given * want;
            fruit.ripe += ripens;
            fruit.age_d += 1.0;
        }
        let to_fruit = given * wanted;
        let to_leaves = (grown - to_fruit).min(NODE_G * PLANTS_M2 * new);
        self.dry_g_m2 += to_fruit + to_leaves;
        self.nodes += new;
        self.spread(spread);
        self.day += 1;
        self.flower(chance);
        self.tend();
    }

    fn flower(&mut self, chance: &mut Chance) {
        let trusses = self.trusses();
        // Days from one truss to the next at twenty degrees.
        let day = LEAVES_A_TRUSS as f64 / (NODES_DAY * nodes_by(20.0));
        for truss in self.picked..trusses.ceil() as usize {
            let open = ((trusses - truss as f64) * day / FLOWER_EVERY_D) as usize;
            let open = open.min(FLOWERS);
            let there = self.flowered.get(truss).copied().unwrap_or(0);
            for place in there..open {
                // Some flowers set no fruit.
                if chance.is(SETS) {
                    self.fruits.push(Fruit {
                        truss,
                        place,
                        ripe: 0.0,
                        age_d: 0.0,
                        dry_g: 0.002,
                    });
                }
            }
            self.flowered.resize(self.flowered.len().max(truss + 1), 0);
            self.flowered[truss] = open.max(there);
        }
    }

    /// Picks the lowest truss when all its fruits are ripe, and takes off the leaves
    /// below the one that turns red.
    fn tend(&mut self) {
        let low = self.picked;
        let on = || self.fruits.iter().filter(|f| f.truss == low);
        let all_ripe = self.flowered.get(low) == Some(&FLOWERS) && on().all(|f| f.ripe >= 1.0);
        if all_ripe && !self.left_alone {
            self.picked_g_m2 += PLANTS_M2 * on().map(Fruit::fresh_g).sum::<f64>();
            self.dry_g_m2 -= PLANTS_M2 * on().map(|f| f.dry_g).sum::<f64>();
            self.fruits.retain(|f| f.truss != low);
            self.picked += 1;
        }
        let turns = self
            .fruits
            .iter()
            .filter(|f| f.ripe > TURNS_RED)
            .map(|f| f.truss)
            .max();
        let bare = turns.map_or(0, leaf_below);
        for leaf in self
            .leaves_m2
            .iter_mut()
            .take(bare)
            .filter(|leaf| **leaf > 0.0)
        {
            *leaf = 0.0;
            self.dry_g_m2 -= PLANTS_M2 * LOST_G;
        }
    }
}

/// How many leaves are below this truss.
pub(crate) fn leaf_below(truss: usize) -> usize {
    FIRST_TRUSS + LEAVES_A_TRUSS * truss
}

/// The days of a spring in a heated house, by chance.
pub(crate) fn spring(chance: &mut Chance, days: usize) -> Vec<Day> {
    let mut clear = 0.55;
    (0..days)
        .map(|k| {
            clear = (0.5 * clear + 0.5 * chance.within(0.15, 0.95_f64)).clamp(0.15, 0.85);
            // From the first of March at 35 degrees north: what reaches the ground below
            // a clear sky rises, and the glass lets 65 percent of it in.
            let late = (k as f64 / 112.0).min(1.0);
            let sun = 0.65 * (20.0 + 9.0 * late) * (0.25 + 0.85 * clear);
            Day {
                sun_mj_m2: sun,
                hours: 11.4 + 3.1 * late,
                warm_c: [19.5 + 0.35 * sun, 17.0],
            }
        })
        .collect()
}
