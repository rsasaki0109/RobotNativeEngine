//! Finds keys in asset files that nothing reads.
//!
//! Scene and robot files accept unknown keys, so a misspelt one is ignored
//! without a word. The formats are spread over several structs, some of them
//! private, so instead of keeping a list of names each key is tried: a key that
//! some struct reads makes parsing fail when its value has an impossible type.

use crate::robot::RobotAssetExtensions;
use crate::scene::SceneExtensions;
use crate::{AssetError, RobotAsset, SceneAsset};
use serde::de::DeserializeOwned;
use std::path::Path;
use toml::Value;

/// Names the keys of a scene file that have no effect, such as misspelt ones.
///
/// Entries of a list are named by their `name`, or else counted from 1:
/// `objects[box].mass`, `robots[2].paht`. Keys inside a shape are not looked at.
///
/// ```
/// let text = "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\n[ground]\nenabeld = false\n";
/// let unused = rne_assets::unused_scene_keys(text, "a.rne.scene.toml".as_ref())?;
/// assert_eq!(unused, ["ground.enabeld"]);
/// # Ok::<_, rne_assets::AssetError>(())
/// ```
pub fn unused_scene_keys(text: &str, path: &Path) -> Result<Vec<String>, AssetError> {
    unused_keys(text, path, |document| {
        parses::<SceneAsset>(document) && parses::<SceneExtensions>(document)
    })
}

/// Names the keys of a robot file that have no effect, such as misspelt ones.
///
/// The names are written as in [`unused_scene_keys`].
pub fn unused_robot_keys(text: &str, path: &Path) -> Result<Vec<String>, AssetError> {
    unused_keys(text, path, |document| {
        parses::<RobotAsset>(document) && parses::<RobotAssetExtensions>(document)
    })
}

fn parses<T: DeserializeOwned>(document: &Value) -> bool {
    T::deserialize(document.clone()).is_ok()
}

/// One step from a value to one inside it.
#[derive(Clone)]
enum Step {
    Key(String),
    Index(usize),
}

fn unused_keys(
    text: &str,
    path: &Path,
    parses: impl Fn(&Value) -> bool,
) -> Result<Vec<String>, AssetError> {
    let invalid = |message: String| AssetError::invalid(path.display().to_string(), message);
    let mut document: Value = toml::from_str(text).map_err(|error| invalid(error.to_string()))?;
    if !parses(&document) {
        return Err(invalid("the file does not have the expected format".into()));
    }
    let mut unused = Vec::new();
    visit(&mut document, &mut Vec::new(), "", &parses, &mut unused);
    Ok(unused)
}

fn visit(
    document: &mut Value,
    steps: &mut Vec<Step>,
    shown: &str,
    parses: &impl Fn(&Value) -> bool,
    unused: &mut Vec<String>,
) {
    let Some(value) = at(document, steps) else {
        return;
    };
    let inner: Vec<(Step, String)> = match value {
        Value::Table(table) => table
            .keys()
            .map(|key| {
                let dot = if shown.is_empty() { "" } else { "." };
                (Step::Key(key.clone()), format!("{shown}{dot}{key}"))
            })
            .collect(),
        Value::Array(items) => items
            .iter()
            .enumerate()
            .filter(|(_, item)| item.is_table())
            .map(|(index, item)| {
                let name = item.get("name").and_then(Value::as_str);
                let name = name.map_or_else(|| (index + 1).to_string(), str::to_owned);
                (Step::Index(index), format!("{shown}[{name}]"))
            })
            .collect(),
        _ => return,
    };
    for (step, shown) in inner {
        let is_key = matches!(step, Step::Key(_));
        steps.push(step);
        if !is_key || is_read(document, steps, parses) {
            visit(document, steps, &shown, parses, unused);
        } else {
            unused.push(shown);
        }
        steps.pop();
    }
}

/// Whether giving the value a type it cannot have stops the file from parsing.
fn is_read(document: &mut Value, steps: &[Step], parses: &impl Fn(&Value) -> bool) -> bool {
    let Some(value) = at(document, steps) else {
        return false;
    };
    // Structs also parse from arrays, and floats from integers.
    let impossible = match value {
        Value::Table(_) | Value::Array(_) => Value::Integer(0),
        _ => Value::Array(Vec::new()),
    };
    let original = std::mem::replace(value, impossible);
    let read = !parses(document);
    if let Some(value) = at(document, steps) {
        *value = original;
    }
    read
}

fn at<'a>(document: &'a mut Value, steps: &[Step]) -> Option<&'a mut Value> {
    steps.iter().try_fold(document, |value, step| match step {
        Step::Key(key) => value.get_mut(key.as_str()),
        Step::Index(index) => value.get_mut(*index),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn misspelt_keys_and_sections_are_named() {
        let text = r#"
[world]
gravity_m_s2 = [0.0, -9.81, 0.0]
sede = 3

[grond]
enabled = true

[[objects]]
name = "box"
mass = 0.2
mesh_collision = false
visual = { shape = "box", size_m = [0.2, 0.2, 0.2], color_rgba = [0.9, 0.5, 0.15, 1.0] }
"#;
        let mut unused =
            unused_scene_keys(text, Path::new("a.rne.scene.toml")).expect("valid scene");
        unused.sort();
        assert_eq!(unused, ["grond", "objects[box].mass", "world.sede"]);

        let text = r#"
kind = "urdf"
model_name = "a"
[urdf]
path = "a.urdf"
preserve_collision_parts = true
multi_body = true
[lidar]
ray_count = 8
chanel_count = 4
channel_count = 4
"#;
        let mut unused =
            unused_robot_keys(text, Path::new("a.rne.robot.toml")).expect("valid robot");
        unused.sort();
        assert_eq!(unused, ["lidar.chanel_count", "urdf.multi_body"]);
    }

    /// The repository's own files use every part of the formats.
    #[test]
    fn repository_assets_have_no_unused_keys() {
        let mut pending = vec![PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets")];
        let (mut files, mut found) = (0, Vec::new());
        while let Some(directory) = pending.pop() {
            for entry in std::fs::read_dir(directory).expect("read assets") {
                let path = entry.expect("asset entry").path();
                let name = path.to_string_lossy().into_owned();
                let unused = if path.is_dir() {
                    pending.push(path);
                    continue;
                } else if name.ends_with(".rne.scene.toml") {
                    unused_scene_keys(&std::fs::read_to_string(&path).expect("scene"), &path)
                } else if name.ends_with(".rne.robot.toml") {
                    unused_robot_keys(&std::fs::read_to_string(&path).expect("robot"), &path)
                } else {
                    continue;
                };
                files += 1;
                match unused {
                    Ok(unused) => found.extend(unused.iter().map(|key| format!("{name}: {key}"))),
                    Err(error) => found.push(error.to_string()),
                }
            }
        }
        found.sort();
        assert!(files > 20, "only {files} files checked");
        assert!(found.is_empty(), "{}", found.join("\n"));
    }
}
