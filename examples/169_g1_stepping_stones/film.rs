//! What a film shows beside the robot: the stones as they are, and over them
//! the robot's own map and the places it means to step on.

use crate::eyes::{Eyes, CELL_M, SOLE_HALF_M};
use crate::field::{Field, DECK_M};
use g1_parkour::stage::{block_items, tiles, Block};
use g1_parkour::walk::Foothold;
use rne_math::{Transform3, Vec3};
use rne_nav::GridCoord;
use rne_render::RenderSceneItem;

/// Eye and focus from the robot.
pub(crate) const SHOT: (Vec3, Vec3) = (Vec3::new(-0.9, 1.05, 2.15), Vec3::new(0.75, -0.45, 0.0));

/// Colors of the map from low to high.
const COLOURS: [[f32; 3]; 5] = [
    [0.10, 0.20, 1.0],
    [0.0, 0.65, 0.95],
    [0.10, 0.90, 0.35],
    [0.95, 0.85, 0.10],
    [1.0, 0.25, 0.05],
];
/// Heights over the decks of the lowest and highest color, and the lowest
/// drawn.
const HEIGHTS_M: [f64; 3] = [-0.12, 0.12, -0.25];

/// The stones and decks.
pub(crate) fn field_items(field: &Field) -> Vec<RenderSceneItem> {
    let mut items = Vec::new();
    for stone in &field.stones {
        let turn = stone.rotation();
        let block = Block {
            name: stone.name.clone(),
            top: stone.top,
            size: stone.size,
            look: stone.look,
        };
        // Drawn upright, then turned about the middle of the top.
        let turned = Transform3::from_translation_rotation(stone.top - turn * stone.top, turn);
        items.extend(block_items(&block).into_iter().map(|item| RenderSceneItem {
            transform: turned,
            ..item
        }));
    }
    items
}

/// The map as drawn last.
#[derive(Debug, Default)]
pub(crate) struct Overlay {
    map: Vec<RenderSceneItem>,
    /// Whether the robot has seen more since.
    pub(crate) stale: bool,
}

impl Overlay {
    /// The map, and the places of the feet: where they are or are going, and
    /// the steps `meant` to follow.
    pub(crate) fn items(
        &mut self,
        eyes: &Eyes,
        stance: &[Foothold; 2],
        meant: &[(usize, Foothold)],
    ) -> Vec<RenderSceneItem> {
        if self.stale || self.map.is_empty() {
            self.map = map_items(eyes);
            self.stale = false;
        }
        let size = SOLE_HALF_M.map(|half| 2.0 * half + 0.03);
        let mut items = self.map.clone();
        let over = |foot: &Foothold, up: f64| foot.sole + Vec3::Y * up;
        items.push(tiles(
            stance.iter().map(|foot| over(foot, 0.012)),
            size,
            [1.0, 1.0, 1.0],
            0.9,
        ));
        for (side, colour) in [[1.0, 0.1, 0.75], [0.1, 1.0, 1.0]].into_iter().enumerate() {
            let places: Vec<Vec3> = meant
                .iter()
                .filter(|(foot, _)| *foot == side)
                .map(|(_, foot)| over(foot, 0.014))
                .collect();
            if !places.is_empty() {
                items.push(tiles(places, size, colour, 1.6));
            }
        }
        items
    }
}

fn map_items(eyes: &Eyes) -> Vec<RenderSceneItem> {
    let origin = eyes.map.origin();
    let mut middles: Vec<Vec<Vec3>> = vec![Vec::new(); COLOURS.len()];
    for y in 0..eyes.map.height() as isize {
        for x in 0..eyes.map.width() as isize {
            let Some(cell) = eyes.map.cell(GridCoord { x, y }) else {
                continue;
            };
            let up = cell.mean_y_m - DECK_M;
            if !cell.is_known() || up < HEIGHTS_M[2] {
                continue;
            }
            let share = (up - HEIGHTS_M[0]) / (HEIGHTS_M[1] - HEIGHTS_M[0]);
            let colour = (share * COLOURS.len() as f64).clamp(0.0, COLOURS.len() as f64 - 1.0);
            middles[colour as usize].push(Vec3::new(
                origin.x_m + CELL_M * (x as f64 + 0.5),
                cell.mean_y_m + 0.008,
                origin.y_m + CELL_M * (y as f64 + 0.5),
            ));
        }
    }
    middles
        .into_iter()
        .zip(COLOURS)
        .filter(|(middles, _)| !middles.is_empty())
        .map(|(middles, colour)| tiles(middles, [0.5 * CELL_M; 2], colour, 0.8))
        .collect()
}
