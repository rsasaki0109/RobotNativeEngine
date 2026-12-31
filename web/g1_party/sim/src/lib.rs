//! Humanoid Party for the browser: a match, played by whoever holds the
//! phone or by the coach, and what is to be drawn of it.

#![deny(missing_docs)]

use humanoid_party::games::layout;
use humanoid_party::look::Scenery;
use humanoid_party::play::{Action, Event, Match, Outcome};
use humanoid_party::players::{Coach, Player};
use rne_ai::build_visual_render_scene;
use rne_render::{RenderSceneItem, VisualShape};
use serde_json::json;
use wasm_bindgen::prelude::*;

/// A match and what has been cheered at in it.
#[wasm_bindgen]
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub struct Party {
    game: Match,
    coach: Coach,
    events: Vec<Event>,
    score: f64,
}

/// Things to draw, one after the other. Each is 20 numbers (place 3, turn as a
/// quaternion 4, scale 3, color 3, roughness, metallic, glow 3, then how many
/// corners and how many triangles it has), its corners, their normals, and its
/// triangles.
fn pack(items: &[RenderSceneItem]) -> Vec<f32> {
    let mut packed = Vec::new();
    for item in items {
        let Some(mesh) = &item.mesh else { continue };
        let at = &item.transform;
        packed.extend(at.translation.to_array().map(|v| v as f32));
        packed.extend(at.rotation.to_array().map(|v| v as f32));
        packed.extend(at.scale.to_array().map(|v| v as f32));
        packed.extend_from_slice(&item.color_rgba[..3]);
        let material = &item.material;
        packed.extend([material.roughness, material.metallic]);
        packed.extend(material.emissive_rgb);
        packed.extend([mesh.positions.len() as f32, (mesh.indices.len() / 3) as f32]);
        packed.extend(mesh.positions.iter().flatten());
        packed.extend(mesh.normals.iter().flatten());
        packed.extend(mesh.indices.iter().map(|index| *index as f32));
    }
    packed
}

#[wasm_bindgen]
impl Party {
    /// Lays out a game of `examples/179_humanoid_party` for a seed.
    ///
    /// # Errors
    ///
    /// When there is no such game.
    #[wasm_bindgen(constructor)]
    pub fn new(name: &str, seed: u32) -> Result<Party, String> {
        let layout = layout(name).ok_or_else(|| format!("no game {name}"))?;
        let game = Match::new(layout, u64::from(seed));
        let mut coach = Coach::default();
        coach.begin(game.spec());
        Ok(Self {
            game,
            coach,
            events: Vec::new(),
            score: 0.0,
        })
    }

    /// What the game is, as JSON.
    pub fn spec(&self) -> String {
        serde_json::to_string(self.game.spec()).unwrap_or_default()
    }

    /// Plays on for 1/50 s with the numbers of the game's skill; with none the
    /// coach plays. Whether the game goes on.
    ///
    /// # Errors
    ///
    /// When there are not as many numbers as the skill has.
    pub fn play(&mut self, skill: &[f64]) -> Result<bool, String> {
        let action = if skill.is_empty() {
            self.coach.act(&self.game.see())
        } else if skill.len() == self.game.spec().skill.len() {
            Action::Skill(skill.to_vec())
        } else {
            return Err(format!("{} numbers for the skill", skill.len()));
        };
        let turn = self.game.play(&action);
        self.score = turn.score;
        self.events.extend(turn.events);
        Ok(turn.outcome == Outcome::Playing)
    }

    /// How it stands, as JSON; hands over the events since the last call.
    pub fn status(&mut self) -> String {
        let scenery = self.game.rules().scenery();
        let see = self.game.see();
        let seen: serde_json::Map<String, serde_json::Value> = self
            .game
            .spec()
            .observation
            .iter()
            .zip(&see)
            .skip(9 + 2 * self.game.spec().joints.len())
            .map(|(channel, value)| (channel.name.clone(), json!(value)))
            .collect();
        json!({
            "time_s": self.game.time_s(),
            "score": self.score,
            "outcome": self.game.outcome(),
            "events": std::mem::take(&mut self.events),
            "seen": seen,
            "follow": scenery.follow.to_array(),
            "eye": scenery.shot.0.to_array(),
            "focus": scenery.shot.1.to_array(),
            "snow": scenery.slope.is_some(),
        })
        .to_string()
    }

    /// File names of the robot's meshes, as a JSON list.
    pub fn meshes(&self) -> String {
        let names: Vec<String> = self
            .robot()
            .iter()
            .filter_map(|item| match &item.shape {
                VisualShape::Mesh { path, .. } => path.rsplit('/').next().map(Into::into),
                _ => None,
            })
            .collect();
        json!(names).to_string()
    }

    /// Place (3), turn as a quaternion (4) and scale (3) of each of the meshes.
    pub fn poses(&self) -> Vec<f32> {
        self.robot()
            .iter()
            .flat_map(|item| {
                let at = &item.transform;
                let mut pose = at.translation.to_array().to_vec();
                pose.extend(at.rotation.to_array());
                pose.extend(at.scale.to_array());
                pose
            })
            .map(|v| v as f32)
            .collect()
    }

    /// What stays in place: the slope or the arena, and what stands on it.
    pub fn still(&self) -> Vec<f32> {
        let Scenery {
            blocks,
            mut still,
            slope,
            ..
        } = self.game.rules().scenery();
        still.extend(match slope {
            Some(course) => g1_snowboard::look::slope(&course),
            None => g1_parkour::scene::arena(&blocks),
        });
        pack(&still)
    }

    /// Height of the snow so far down the slope; zero where there is none.
    pub fn height(&self, x: f64) -> f64 {
        let slope = self.game.rules().scenery().slope;
        slope.map_or(0.0, |course| course.height(x))
    }

    /// What moves beside the robot.
    pub fn moving(&self) -> Vec<f32> {
        pack(&self.game.rules().scenery().moving)
    }
}

impl Party {
    fn robot(&self) -> Vec<RenderSceneItem> {
        let mut scene = build_visual_render_scene(self.game.rules().plant().sim.world());
        scene
            .items
            .retain(|item| matches!(item.shape, VisualShape::Mesh { .. }));
        scene.items
    }
}

/// Tells the console why it stopped, once.
#[wasm_bindgen(start)]
pub fn begin() {
    #[cfg(target_arch = "wasm32")]
    std::panic::set_hook(Box::new(|info| tell(&info.to_string())));
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = console, js_name = error)]
    fn tell(text: &str);
}
