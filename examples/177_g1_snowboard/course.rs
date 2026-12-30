//! The slope: turns first, then two jumps.

use rne_math::Vec3;

/// The surface from a place on, down the slope: a parabola.
#[derive(Clone, Copy, Debug)]
struct Piece {
    from_m: f64,
    height_m: f64,
    grade: f64,
    /// Of the grade, per meter.
    bend: f64,
}

/// A slope that is the same all across.
#[derive(Clone, Debug)]
pub(crate) struct Course {
    pieces: Vec<Piece>,
    /// Where the snow ends in the air.
    pub(crate) lips_m: Vec<f64>,
    /// Which of them is for a flip.
    pub(crate) flip: usize,
}

impl Course {
    /// From stretches: how long each is and its grade at the end; a stretch
    /// without length is a step to another grade, that much lower.
    pub(crate) fn new(grade: f64, stretches: &[(f64, f64, f64)]) -> Self {
        let (mut from_m, mut height_m, mut grade) = (-20.0, -20.0 * grade, grade);
        let mut course = Self {
            pieces: Vec::new(),
            lips_m: Vec::new(),
            flip: 1,
        };
        course.pieces.push(Piece {
            from_m,
            height_m,
            grade,
            bend: 0.0,
        });
        height_m += 20.0 * grade;
        from_m = 0.0;
        for (long, to, down) in stretches {
            if *long == 0.0 {
                course.lips_m.push(from_m);
                height_m -= down;
                grade = *to;
                continue;
            }
            let bend = (to - grade) / long;
            course.pieces.push(Piece {
                from_m,
                height_m,
                grade,
                bend,
            });
            height_m += grade * long + 0.5 * bend * long * long;
            from_m += long;
            grade = *to;
        }
        course.pieces.push(Piece {
            from_m,
            height_m,
            grade,
            bend: 0.0,
        });
        course
    }

    /// Down in turns, over a kicker for a straight jump, and over a steeper
    /// one for a flip, after a rise that takes some speed.
    pub(crate) fn whole() -> Self {
        Self::new(
            -0.14,
            &[
                (120.0, -0.14, 0.0),
                (12.0, -0.10, 0.0),
                (24.0, 0.0, 0.0),
                (3.0, 0.15, 0.0),
                (2.5, 0.15, 0.0),
                (0.0, -0.15, 0.3),
                (2.0, -0.15, 0.0),
                (6.0, -0.70, 0.0),
                (5.0, -0.70, 0.0),
                (30.0, -0.05, 0.0),
                (30.0, 0.06, 0.0),
                (5.0, 0.45, 0.0),
                (0.0, -0.15, 0.3),
                (5.0, -0.15, 0.0),
                (6.0, -0.85, 0.0),
                (2.0, -0.85, 0.0),
                (30.0, 0.05, 0.0),
            ],
        )
    }

    fn piece(&self, x: f64) -> (Piece, f64) {
        let last = self.pieces.iter().rev().find(|piece| piece.from_m <= x);
        let piece = *last.unwrap_or(&self.pieces[0]);
        (piece, x - piece.from_m)
    }

    pub(crate) fn height(&self, x: f64) -> f64 {
        let (piece, on) = self.piece(x);
        piece.height_m + piece.grade * on + 0.5 * piece.bend * on * on
    }

    pub(crate) fn normal(&self, x: f64) -> Vec3 {
        let (piece, on) = self.piece(x);
        Vec3::new(-(piece.grade + piece.bend * on), 1.0, 0.0).normalize()
    }

    /// How much the surface curves up, in 1/m.
    pub(crate) fn curve(&self, x: f64) -> f64 {
        let (piece, on) = self.piece(x);
        piece.bend / (1.0 + (piece.grade + piece.bend * on).powi(2)).powf(1.5)
    }

    /// Whether that is just past a lip.
    pub(crate) fn past_lip(&self, x: f64, by_m: f64) -> bool {
        self.lips_m
            .iter()
            .any(|lip| (0.0..by_m).contains(&(x - lip)))
    }

    /// Of the way to the next lip.
    pub(crate) fn to_lip(&self, x: f64) -> Option<(usize, f64)> {
        let next = self.lips_m.iter().position(|lip| *lip >= x)?;
        Some((next, self.lips_m[next] - x))
    }
}
