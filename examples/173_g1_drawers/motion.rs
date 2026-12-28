//! Motions that flow into each other: the next one begins while the last one
//! still comes to rest, and the two add up.

/// What a motion moves at once for each hand, its place, pitch, turn and the
/// joints of its fingers, and in all: where the waist faces and leans to comes
/// last.
pub(crate) const PER_HAND: usize = 12;
pub(crate) const MOVED: usize = 2 * PER_HAND + 2;
/// The part of a motion's time at its end that the next one shares.
const SHARED: f64 = 0.25;

/// One motion under way: how far it goes, and the steps done and to do.
#[derive(Clone, Copy, Debug)]
struct Leg {
    by: [f64; MOVED],
    done: usize,
    steps: usize,
}

/// All motions under way, and where they end.
#[derive(Clone, Debug)]
pub(crate) struct Motion {
    pub(crate) to: [f64; MOVED],
    legs: Vec<Leg>,
}

impl Motion {
    /// At rest.
    pub(crate) fn at(to: [f64; MOVED]) -> Self {
        Self {
            to,
            legs: Vec::new(),
        }
    }

    /// Goes elsewhere from now on, in so many steps, and tells after how many
    /// of them the next motion may begin. What `stays` must be over by then.
    pub(crate) fn aim(&mut self, to: [f64; MOVED], steps: usize, stays: bool) -> usize {
        let by = std::array::from_fn(|k| to[k] - self.to[k]);
        self.legs.push(Leg { by, done: 0, steps });
        self.to = to;
        if stays {
            steps
        } else {
            steps - (SHARED * steps as f64) as usize
        }
    }

    /// Where it is a step later.
    pub(crate) fn next(&mut self) -> [f64; MOVED] {
        let mut now = self.to;
        for leg in &mut self.legs {
            leg.done += 1;
            let part = (leg.done as f64 / leg.steps as f64).min(1.0);
            let left = 1.0 - part * part * (3.0 - 2.0 * part);
            for (now, by) in now.iter_mut().zip(leg.by) {
                *now -= by * left;
            }
        }
        self.legs.retain(|leg| leg.done < leg.steps);
        now
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motions_flow_into_each_other_and_end_where_they_should() {
        let mut motion = Motion::at([0.0; MOVED]);
        let mut path = vec![0.0];
        for to in [1.0, 2.0] {
            for _ in 0..motion.aim([to; MOVED], 100, to == 2.0) {
                path.push(motion.next()[0]);
            }
        }
        assert_eq!(path.len(), 176);
        assert_eq!(path.last(), Some(&2.0));
        let speeds: Vec<f64> = path.windows(2).map(|pair| pair[1] - pair[0]).collect();
        // It does not stop on the way, and nowhere jumps.
        assert!(speeds[5..170].iter().all(|speed| *speed > 0.001));
        assert!(speeds
            .windows(2)
            .all(|two| (two[1] - two[0]).abs() < 0.0015));
    }
}
