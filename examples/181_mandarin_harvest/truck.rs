//! The deck that carries the arm and its crate: it drives on four wheels and
//! lifts on scissors. Here it is only drawn.

use crate::arm::{links, mount, Posed, DECK_M, WRIST};
use crate::form::Form;
use rne_math::{Transform3, Vec3};
use rne_render::{load_mesh_parts, TriangleMesh};
use std::path::Path;
use std::sync::Arc;

/// Height of what the scissors stand on, and how long their arms are.
const FRAME_M: f64 = 0.21;
const SCISSOR_M: f64 = 0.62;

/// The links of the arm as the maker draws them, with their colors.
#[derive(Clone, Debug)]
pub(crate) struct Model(Vec<(usize, Arc<TriangleMesh>, [f32; 3])>);

impl Model {
    /// Reads the base and links 1 to 6.
    ///
    /// # Panics
    ///
    /// When the files are not there.
    pub(crate) fn load() -> Self {
        let folder = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/robots/openarm_description/assets/robot/openarm_v2.0/meshes/arm");
        let mut parts = Vec::new();
        for k in 0..7 {
            let name = if k == 0 {
                String::from("base_link.glb")
            } else {
                format!("link{k}.glb")
            };
            let file = folder.join("visual").join(name);
            for part in load_mesh_parts(&file).expect("a link of the arm") {
                let [r, g, b, _] = part.base_color_rgba.unwrap_or([0.5; 4]);
                // Painted metal throws back less than these files say.
                parts.push((k, Arc::new(part.mesh), [r, g, b].map(|c| 0.75 * c * c)));
            }
        }
        Self(parts)
    }

    /// Every part where it is, with its color.
    pub(crate) fn placed(
        &self,
        arm: &Posed,
    ) -> impl Iterator<Item = (Arc<TriangleMesh>, Transform3, [f32; 3])> + '_ {
        let places = links(arm.shoulder, &arm.joints);
        self.0
            .iter()
            .map(move |(k, mesh, color)| (mesh.clone(), places[*k], *color))
    }
}

/// What joins the hand to the last link, and the camera's housing, from the camera.
pub(crate) fn neck() -> TriangleMesh {
    let mut form = Form::default();
    let front = Vec3::new(0.0, WRIST.y, 0.005);
    form.tube(
        &[
            (front, 0.027),
            (WRIST - Vec3::Z * 0.030, 0.027),
            (WRIST - Vec3::Z * 0.020, 0.018),
        ],
        20,
    );
    form.block(
        Vec3::new(-0.022, -0.016, 0.004),
        Vec3::new(0.022, 0.016, 0.034),
    );
    form.block(
        Vec3::new(-0.008, -0.060, 0.006),
        Vec3::new(0.008, -0.010, 0.014),
    );
    form.finish()
}

/// Deck, post and frame in one color, scissors in another, and the wheels, from
/// the ground below the shoulder, with the shoulder this high.
pub(crate) fn truck(high_m: f64) -> [TriangleMesh; 3] {
    let [mut frame, mut steel, mut wheels] = [Form::default(), Form::default(), Form::default()];
    let top = high_m - DECK_M;
    let (left, right, front, rear) = (-0.27, 0.61, -0.25, 0.50);
    frame.block(
        Vec3::new(left, top - 0.03, front),
        Vec3::new(right, top, rear),
    );
    let post = mount() * Vec3::new(0.0, 0.168, 0.0);
    let (w, foot) = (0.045, 0.09);
    frame.block(
        Vec3::new(post.x - w, top, post.z - w),
        Vec3::new(post.x + w, high_m + 0.05, post.z + w),
    );
    frame.block(
        Vec3::new(post.x - foot, top, post.z - foot),
        Vec3::new(post.x + foot, top + 0.012, post.z + foot),
    );
    frame.block(
        Vec3::new(left, FRAME_M - 0.09, front),
        Vec3::new(right, FRAME_M, rear),
    );
    // Two pairs of crossed arms on each side.
    let rise = 0.5 * (top - 0.03 - FRAME_M);
    let reach = (SCISSOR_M * SCISSOR_M - rise * rise).max(0.01).sqrt();
    let middle = 0.5 * (front + rear);
    for x in [left + 0.05, right - 0.05] {
        for k in 0..2 {
            let low = FRAME_M + rise * f64::from(k);
            for (side, end) in [(0.0, -1.0), (0.022, 1.0)] {
                let at = |t: f64, y: f64| Vec3::new(x + side, y, middle + t * end * 0.5 * reach);
                steel.tube(&[(at(-1.0, low), 0.014), (at(1.0, low + rise), 0.014)], 8);
            }
        }
    }
    for x in [left - 0.05, right + 0.05] {
        for z in [front + 0.10, rear - 0.10] {
            let at = |t: f64| Vec3::new(x + t, 0.13, z);
            wheels.tube(
                &[
                    (at(-0.04), 0.01),
                    (at(-0.04), 0.11),
                    (at(-0.02), 0.13),
                    (at(0.02), 0.13),
                    (at(0.04), 0.11),
                    (at(0.04), 0.01),
                ],
                24,
            );
        }
    }
    [frame, steel, wheels].map(Form::finish)
}
