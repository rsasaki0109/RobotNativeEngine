//! What the robots stand on and what stands around them, as things to draw,
//! and recording it. Drawing itself is in `stage`, or in a browser.

use crate::plant::{Plant, CONTROL_HZ};
use rne_ai::build_visual_render_scene;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{MeshRenderCache, PbrMaterial, RenderSceneItem, TriangleMesh, VisualShape};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Frames a second, of recording and of film.
pub const FILM_HZ: f64 = 25.0;

/// What a block is, for its colors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Look {
    /// A platform on legs.
    Deck,
    /// A post for one foot.
    Post,
    /// A beam to balance on.
    Beam,
    /// A solid block.
    Island,
    /// What a button is mounted on.
    Pedestal,
    /// A wall in the way.
    Gate,
}

/// A box, by the middle of its top and its size.
#[derive(Clone, Debug)]
pub struct Block {
    /// Name of the object in the scene.
    pub name: String,
    /// Middle of the top.
    pub top: Vec3,
    /// Size along x, y and z.
    pub size: Vec3,
    /// What it is.
    pub look: Look,
}

impl Block {
    /// A block over `x`, its top at height `top` around `z`, this thick and
    /// wide.
    pub fn new(
        name: impl Into<String>,
        look: Look,
        x: [f64; 2],
        z: f64,
        top: f64,
        [thick, width]: [f64; 2],
    ) -> Self {
        Self {
            name: name.into(),
            top: Vec3::new(0.5 * (x[0] + x[1]), top, z),
            size: Vec3::new(x[1] - x[0], thick, width),
            look,
        }
    }

    /// Whether the point at height zero under or over `(x, z)` is on it, at
    /// least `margin_m` from its edges.
    pub fn holds(&self, x: f64, z: f64, margin_m: f64) -> bool {
        (x - self.top.x).abs() + margin_m <= 0.5 * self.size.x
            && (z - self.top.z).abs() + margin_m <= 0.5 * self.size.z
    }
}

/// The blocks as objects of a scene file.
pub fn objects_toml(blocks: &[Block]) -> String {
    use std::fmt::Write as _;
    let mut text = String::new();
    for block in blocks {
        let middle = block.top - Vec3::Y * (0.5 * block.size.y);
        let size = block.size;
        let shape = format!(
            "{{ shape = \"box\", size_m = [{:.3}, {:.3}, {:.3}]",
            size.x, size.y, size.z
        );
        write!(
            text,
            "\n[[objects]]\nname = \"{}\"\ntranslation_m = [{:.3}, {:.3}, {:.3}]\n\
             visual = {shape}, color_rgba = [0.8, 0.8, 0.8, 1.0] }}\ncollision = {shape} }}\nfriction = 1.0\n",
            block.name, middle.x, middle.y, middle.z
        )
        .expect("write to a string");
    }
    text
}

/// One instant of a film.
#[derive(Clone, Debug)]
pub struct Moment {
    /// The robots, and whatever else moves.
    pub items: Vec<RenderSceneItem>,
    /// What the camera follows.
    pub follow: Vec3,
    /// Eye and focus from there; they glide from one shot to the next.
    pub shot: (Vec3, Vec3),
}

/// Records moments of a simulation, when a film is wanted.
#[derive(Debug)]
pub struct Recorder {
    wanted: bool,
    ticks: u64,
    meshes: MeshRenderCache,
    /// What has been recorded.
    pub moments: Vec<Moment>,
}

impl Recorder {
    /// A recorder that records only if `wanted`.
    pub fn new(wanted: bool) -> Self {
        Self {
            wanted,
            ticks: 0,
            meshes: MeshRenderCache::new(),
            moments: Vec::new(),
        }
    }

    /// Call at every control step; `more` adds what moves beside the robots.
    pub fn record(
        &mut self,
        plant: &Plant,
        follow: Vec3,
        shot: (Vec3, Vec3),
        more: impl FnOnce() -> Vec<RenderSceneItem>,
    ) {
        let every = (CONTROL_HZ / FILM_HZ) as u64;
        self.ticks += 1;
        if !self.wanted || !(self.ticks - 1).is_multiple_of(every) {
            return;
        }
        let mut scene = build_visual_render_scene(plant.sim.world());
        scene
            .items
            .retain(|item| matches!(item.shape, VisualShape::Mesh { .. }));
        // A scene from memory names the robot's meshes only by their place in
        // its description.
        let described =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/g1_description");
        let roots: Vec<&Path> = plant
            .sim
            .mesh_package_roots()
            .iter()
            .chain([&described])
            .map(PathBuf::as_path)
            .collect();
        self.meshes
            .resolve_scene(&mut scene, &roots)
            .expect("the robots' meshes");
        scene.items.extend(more());
        self.moments.push(Moment {
            items: scene.items,
            follow,
            shot,
        });
    }
}

fn boxes(places: impl IntoIterator<Item = (Vec3, Vec3)>, finish: Finish) -> RenderSceneItem {
    let mut mesh = Mesh::default();
    for (middle, size) in places {
        mesh.cuboid(middle, Quat::IDENTITY, size * 0.5);
    }
    mesh.item(finish)
}

/// A block as drawn: a solid of its true size, a band around its lip, and
/// legs under what would otherwise hang in the air.
pub fn block_items(block: &Block) -> Vec<RenderSceneItem> {
    let (colour, edge) = match block.look {
        Look::Deck => ([0.09, 0.10, 0.13], [0.95, 0.16, 0.10]),
        Look::Post => ([0.95, 0.42, 0.03], [0.95, 0.90, 0.80]),
        Look::Beam => ([0.88, 0.70, 0.10], [0.05, 0.05, 0.06]),
        Look::Island => ([0.04, 0.24, 0.72], [0.95, 0.90, 0.80]),
        Look::Pedestal => ([0.75, 0.76, 0.80], [0.90, 0.10, 0.08]),
        Look::Gate => ([0.70, 0.04, 0.06], [0.95, 0.90, 0.80]),
    };
    let middle = block.top - Vec3::Y * (0.5 * block.size.y);
    let band = Vec3::new(block.size.x + 0.012, 0.035, block.size.z + 0.012);
    let mut items = vec![
        boxes([(middle, block.size)], Finish::gloss(colour)),
        boxes(
            [(block.top - Vec3::Y * 0.022, band)],
            Finish::light(edge, 0.25),
        ),
    ];
    let under = block.top.y - block.size.y;
    if matches!(block.look, Look::Deck | Look::Beam) && under > 0.1 {
        let half = block.size * 0.5;
        let mut legs = Vec::new();
        for x in [-1.0, 1.0] {
            for z in [-1.0, 1.0] {
                legs.push((
                    Vec3::new(
                        block.top.x + x * (half.x - 0.06),
                        0.5 * under,
                        block.top.z + z * (half.z - 0.06).max(0.02),
                    ),
                    Vec3::new(0.05, under, 0.05),
                ));
            }
        }
        items.push(boxes(legs, Finish::gloss([0.35, 0.36, 0.40])));
    }
    items
}

/// All that stands in the arena: water, the blocks, stands with a crowd, lamps.
pub fn arena(blocks: &[Block]) -> Vec<RenderSceneItem> {
    let mut items = Vec::new();
    // Water, a hand below nothing at all: the pool's bottom is the ground.
    items.push(boxes(
        [(Vec3::new(4.0, 0.04, 0.0), Vec3::new(60.0, 0.02, 40.0))],
        Finish {
            colour: [0.004, 0.025, 0.05],
            roughness: 0.32,
            metallic: 0.1,
            emissive: [0.0, 0.004, 0.010],
        },
    ));
    items.extend(blocks.iter().flat_map(block_items));
    // Stands across the water, their crowd waving light sticks.
    let mut dice = Dice(0x2f6e_2b1d);
    let mut rows = Vec::new();
    let mut people = Vec::new();
    let mut sticks: Vec<Vec<(Vec3, Vec3)>> = vec![Vec::new(); 4];
    for row in 0..7 {
        let (y, z) = (0.9 + 0.55 * f64::from(row), -7.0 - 0.9 * f64::from(row));
        rows.push((Vec3::new(4.0, 0.5 * y, z), Vec3::new(34.0, y, 0.9)));
        for seat in 0..58 {
            let x = -12.7 + 0.58 * f64::from(seat) + 0.2 * dice.unit();
            let tall = 0.62 + 0.18 * dice.unit();
            people.push((Vec3::new(x, y + 0.5 * tall, z), Vec3::new(0.36, tall, 0.24)));
            people.push((
                Vec3::new(x, y + tall + 0.13, z),
                Vec3::new(0.18, 0.22, 0.18),
            ));
            let colour = (dice.unit() * 4.0) as usize % 4;
            sticks[colour].push((
                Vec3::new(x + 0.24, y + tall + 0.16 + 0.2 * dice.unit(), z + 0.2),
                Vec3::new(0.035, 0.26, 0.035),
            ));
        }
    }
    items.push(boxes(rows, Finish::matte([0.03, 0.03, 0.045])));
    items.push(boxes(people, Finish::matte([0.05, 0.045, 0.06])));
    let colours = [
        [1.0, 0.25, 0.45],
        [0.25, 0.65, 1.0],
        [0.35, 1.0, 0.45],
        [1.0, 0.75, 0.2],
    ];
    for (places, colour) in sticks.into_iter().zip(colours) {
        items.push(boxes(places, Finish::light(colour, 3.0)));
    }
    // Trusses with lamps, over the course.
    let mut steel = Vec::new();
    let mut lamps = Vec::new();
    for gate in 0..5 {
        let x = -1.3 + 2.75 * f64::from(gate);
        for z in [-2.6, -2.35] {
            steel.push((Vec3::new(x, 2.1, z), Vec3::new(0.06, 4.2, 0.06)));
        }
        for rung in 0..9 {
            steel.push((
                Vec3::new(x, 0.3 + 0.46 * f64::from(rung), -2.475),
                Vec3::new(0.035, 0.035, 0.25),
            ));
        }
        lamps.push((Vec3::new(x, 4.1, -2.3), Vec3::new(0.5, 0.2, 0.08)));
    }
    steel.push((Vec3::new(4.2, 4.25, -2.475), Vec3::new(11.4, 0.08, 0.25)));
    items.push(boxes(steel, Finish::gloss([0.30, 0.31, 0.34])));
    items.push(boxes(lamps, Finish::light([1.0, 0.95, 0.85], 3.0)));
    items
}

/// A square button lying at `top`, this wide: red, and green and flat once
/// `pressed`.
pub fn button(top: Vec3, width_m: f64, pressed: bool) -> RenderSceneItem {
    let (colour, height, strength) = if pressed {
        ([0.10, 1.0, 0.30], 0.02, 2.5)
    } else {
        ([1.0, 0.06, 0.04], 0.045, 0.5)
    };
    boxes(
        [(
            top + Vec3::Y * (0.5 * height),
            Vec3::new(width_m, height, width_m),
        )],
        Finish::light(colour, strength),
    )
}

/// Glowing tiles this wide lying around their middles, in one color.
pub fn tiles(
    middles: impl IntoIterator<Item = Vec3>,
    [along, aside]: [f64; 2],
    colour: [f32; 3],
    strength: f32,
) -> RenderSceneItem {
    let mut mesh = Mesh::default();
    let (x, z) = (Vec3::X * (0.5 * along), Vec3::Z * (0.5 * aside));
    for middle in middles {
        let corners = [-x - z, x - z, x + z, z - x].map(|corner| middle + corner);
        mesh.quad(corners, Vec3::Y, [[0.0; 2]; 4]);
    }
    mesh.item(Finish::light(colour, strength))
}

/// A small deterministic random stream.
struct Dice(u32);

impl Dice {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        f64::from(self.0) / f64::from(u32::MAX)
    }
}

/// How a surface looks.
#[derive(Clone, Copy, Debug)]
pub struct Finish {
    colour: [f32; 3],
    roughness: f32,
    metallic: f32,
    emissive: [f32; 3],
}

impl Finish {
    /// Dull.
    pub const fn matte(colour: [f32; 3]) -> Self {
        Self {
            colour,
            roughness: 0.8,
            metallic: 0.0,
            emissive: [0.0; 3],
        }
    }
    /// Shiny.
    pub const fn gloss(colour: [f32; 3]) -> Self {
        Self {
            colour,
            roughness: 0.22,
            metallic: 0.25,
            emissive: [0.0; 3],
        }
    }
    const fn glowing(mut self, emissive: [f32; 3]) -> Self {
        self.emissive = emissive;
        self
    }
    /// Dull, and shining by itself.
    pub fn light(colour: [f32; 3], strength: f32) -> Self {
        Self::matte(colour).glowing(colour.map(|c| c * strength))
    }
    fn material(self) -> PbrMaterial {
        let [r, g, b] = self.colour;
        PbrMaterial::new([r, g, b, 1.0], self.roughness, self.metallic, self.emissive)
    }
}

/// Triangles, as they are put together.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    texcoords: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl Mesh {
    fn vertex(&mut self, position: Vec3, normal: Vec3, uv: [f32; 2]) {
        self.positions.push(position.to_array().map(|v| v as f32));
        self.normals.push(normal.to_array().map(|v| v as f32));
        self.texcoords.push(uv);
    }

    /// A flat quad with corners in order around its edge, facing `normal`.
    pub fn quad(&mut self, corners: [Vec3; 4], normal: Vec3, uv: [[f32; 2]; 4]) {
        let base = self.positions.len() as u32;
        for (corner, uv) in corners.into_iter().zip(uv) {
            self.vertex(corner, normal, uv);
        }
        let wound = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        let order = if wound.dot(normal) > 0.0 {
            [0, 1, 2, 0, 2, 3]
        } else {
            [0, 2, 1, 0, 3, 2]
        };
        self.indices.extend(order.map(|i| base + i));
    }

    /// An axis-aligned box in the frame `(position, rotation)`.
    pub fn cuboid(&mut self, position: Vec3, rotation: Quat, half: Vec3) {
        let axes = [Vec3::X * half.x, Vec3::Y * half.y, Vec3::Z * half.z];
        for i in 0..3 {
            let (u, v) = (axes[(i + 1) % 3], axes[(i + 2) % 3]);
            for sign in [-1.0, 1.0] {
                let out = axes[i] * sign;
                let corners =
                    [-u - v, u - v, u + v, v - u].map(|c| position + rotation * (out + c));
                self.quad(corners, rotation * out.normalize(), [[0.0; 2]; 4]);
            }
        }
    }

    /// All of it as one thing to draw.
    pub fn item(self, finish: Finish) -> RenderSceneItem {
        let material = finish.material();
        let [r, g, b] = finish.colour;
        RenderSceneItem {
            transform: Transform3 {
                translation: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                scale: Vec3::ONE,
            },
            shape: VisualShape::DynamicMesh,
            color_rgba: [r, g, b, 1.0],
            mesh: Some(Arc::new(TriangleMesh {
                positions: self.positions,
                normals: self.normals,
                texcoords: self.texcoords,
                indices: self.indices,
                skinning: None,
            })),
            base_color_texture: None,
            material,
        }
    }
}
