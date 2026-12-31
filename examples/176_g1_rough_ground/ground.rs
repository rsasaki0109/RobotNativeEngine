//! Ground that is neither flat nor known to the robot: bumps from a seed, a
//! ramp up, a flat top and a ramp down.

use g1_parkour::plant::Plant;
use g1_rough_ground::walk_over::{self, LOW_M};
use rne_ecs::Name;
use rne_math::{Quat, Vec3};
use rne_physics::{
    height_field_surface, Collider, ColliderShape, FractalTerrain, PhysicsMaterial, RigidBody,
    RigidBodyType,
};
use rne_render::{RenderScene, RenderSceneItem, TriangleMesh};
use std::sync::Arc;

const FROM_M: f64 = -1.2;
const LENGTH_M: f64 = 13.0;
const WIDTH_M: f64 = 3.6;
const GRID_M: f64 = 0.05;
/// Where the bumps start and end, coming and going over half a meter.
const BUMPS_M: [f64; 2] = [0.5, 11.0];
/// Where the ramps start and end.
const UP_M: [f64; 2] = [4.6, 6.6];
const DOWN_M: [f64; 2] = [7.6, 9.6];
/// How round the ends of the ramps are.
const ROUND_M: f64 = 0.15;

/// How rough and how steep.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Kind {
    pub(crate) seed: u64,
    /// The bumps lie within this much of the ramps, up or down.
    pub(crate) bumps_m: f64,
    /// Rise of the ramps over their length.
    pub(crate) slope: f64,
}

/// The ground as laid.
#[derive(Clone, Debug)]
pub(crate) struct Ground {
    seed: u64,
    shape: ColliderShape,
}

fn smooth(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// How far `x` is along a ramp.
fn along(x: f64, [from, to]: [f64; 2]) -> f64 {
    let past = |x: f64| 0.5 * (x + (x * x + ROUND_M * ROUND_M).sqrt());
    past(x - from) - past(x - to)
}

impl Ground {
    pub(crate) fn new(kind: Kind) -> Self {
        let noise = FractalTerrain {
            size_x_m: LENGTH_M,
            size_z_m: WIDTH_M,
            columns: (LENGTH_M / GRID_M) as u32 + 1,
            rows: (WIDTH_M / GRID_M) as u32 + 1,
            frequency_per_m: 1.3,
            amplitude_m: 1.0,
            octaves: 2,
            ..FractalTerrain::default()
        };
        let mut heights = noise.heights_m(kind.seed).expect("bumps");
        for (k, height) in heights.iter_mut().enumerate() {
            let x = FROM_M + GRID_M * (k % noise.columns as usize) as f64;
            let ramps = kind.slope * (along(x, UP_M) - along(x, DOWN_M));
            let bumpy = smooth((x - BUMPS_M[0]) / 0.5) * smooth((BUMPS_M[1] - x) / 0.5);
            *height = ramps + kind.bumps_m * bumpy * *height;
        }
        Self {
            seed: kind.seed,
            shape: ColliderShape::HeightField {
                nrows: noise.rows,
                ncols: noise.columns,
                heights_m: Arc::from(heights),
                scale: Vec3::new(LENGTH_M, 1.0, WIDTH_M),
            },
        }
    }

    fn middle() -> Vec3 {
        Vec3::new(FROM_M + 0.5 * LENGTH_M, LOW_M, 0.0)
    }

    /// The ground as a grid of squares, light and dark by turns, for its shape
    /// to show, and the sides it stands on.
    pub(crate) fn drawn(&self) -> Vec<RenderSceneItem> {
        const SQUARE: usize = 5;
        const COLOURS: [[f32; 4]; 3] = [
            [0.13, 0.17, 0.22, 1.0],
            [0.045, 0.06, 0.085, 1.0],
            [0.02, 0.025, 0.035, 1.0],
        ];
        let columns = (LENGTH_M / GRID_M).round() as usize;
        let rows = (WIDTH_M / GRID_M).round() as usize;
        let corner = |column: usize, row: usize| {
            let inside = |k: usize, size_m: f64| (GRID_M * k as f64).clamp(1e-6, size_m - 1e-6);
            let x = FROM_M + inside(column, LENGTH_M);
            let z = -0.5 * WIDTH_M + inside(row, WIDTH_M);
            walk_over::Ground::at(self, x, z).expect("on the ground")
        };
        let mut meshes = COLOURS.map(|_| empty());
        for column in 0..columns {
            for row in 0..rows {
                let mesh = &mut meshes[(column / SQUARE + row / SQUARE) % 2];
                quad(
                    mesh,
                    [(0, 0), (0, 1), (1, 1), (1, 0)].map(|(c, r)| corner(column + c, row + r)),
                );
            }
        }
        // Around the edge, the ends of each piece so that it faces outward.
        let sides = (0..columns)
            .flat_map(|c| [([c, rows], [c + 1, rows]), ([c + 1, 0], [c, 0])])
            .chain(
                (0..rows).flat_map(|r| [([0, r], [0, r + 1]), ([columns, r + 1], [columns, r])]),
            );
        for (from, to) in sides {
            let [from, to] = [from, to].map(|[column, row]| corner(column, row).0);
            let foot = |at: Vec3| Vec3::new(at.x, 0.0, at.z);
            let out = (to - from).cross(Vec3::Y).normalize();
            quad(
                &mut meshes[2],
                [foot(from), foot(to), to, from].map(|at| (at, out)),
            );
        }
        meshes
            .into_iter()
            .zip(COLOURS)
            .map(|(mesh, colour)| RenderScene::item_from_dynamic_mesh(mesh, colour))
            .collect()
    }
}

impl walk_over::Ground for Ground {
    fn seed(&self) -> u64 {
        self.seed
    }

    fn told_m(&self) -> f64 {
        0.7
    }

    fn at(&self, x: f64, z: f64) -> Option<(Vec3, Vec3)> {
        height_field_surface(&self.shape, x - Self::middle().x, z)
            .map(|surface| (Vec3::new(x, LOW_M + surface.height_m, z), surface.normal))
    }

    fn lay(&self, plant: &mut Plant) {
        plant.sim.world_mut().spawn((
            Name("ground".into()),
            rne_world::Transform3::from_translation_rotation(Self::middle(), Quat::IDENTITY),
            RigidBody {
                body_type: RigidBodyType::Fixed,
                ..RigidBody::default()
            },
            Collider {
                shape: self.shape.clone(),
                material: PhysicsMaterial {
                    friction: 1.0,
                    restitution: 0.0,
                },
                ..Collider::default()
            },
        ));
    }
}

fn empty() -> TriangleMesh {
    TriangleMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        texcoords: Vec::new(),
        indices: Vec::new(),
        skinning: None,
    }
}

/// Adds a quad, its corners counterclockwise as seen from outside.
fn quad(mesh: &mut TriangleMesh, corners: [(Vec3, Vec3); 4]) {
    let first = mesh.positions.len() as u32;
    for (at, up) in corners {
        mesh.positions.push(at.to_array().map(|v| v as f32));
        mesh.normals.push(up.to_array().map(|v| v as f32));
        mesh.texcoords.push([0.0; 2]);
    }
    mesh.indices
        .extend([0, 1, 2, 0, 2, 3].map(|index| first + index));
}
