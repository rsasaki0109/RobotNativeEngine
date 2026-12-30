//! Copies a URDF and the meshes it names into a self-contained project.
//!
//! The engine resolves mesh paths against the URDF's own directory, reads STL,
//! OBJ, glTF and COLLADA, and builds colliders from STL only. ROS packages rarely
//! fit that as they are (`package://` paths next to `urdf/`, COLLADA collisions,
//! textures elsewhere), so the import settles it once and says what it changed.

use anyhow::{bail, ensure, Context as _, Result};
use rne_render::{load_mesh, read_collada_info, resolve_package_uri, TriangleMesh};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::ops::Range;
use std::path::{Component, Path, PathBuf};

/// Mesh formats the renderer reads.
pub(super) const MESH_EXTENSIONS: [&str; 5] = ["stl", "obj", "gltf", "glb", "dae"];
/// An extent no single robot link reaches; past it the mesh is in millimetres.
const SUSPICIOUS_LINK_EXTENT_M: f64 = 20.0;

/// A URDF rewritten to use the project's own copies of its meshes.
pub(super) struct ImportedUrdf {
    /// Rewritten URDF text.
    pub(super) xml: String,
    /// Number of mesh files written into the project.
    pub(super) mesh_count: usize,
    /// Changes and gaps the user should know about.
    pub(super) warnings: Vec<String>,
}

/// Reads `source`, rejecting the formats that are commonly mistaken for URDF.
pub(super) fn read_urdf_source(source: &Path) -> Result<String> {
    let text = fs::read_to_string(source)
        .with_context(|| format!("read robot model {}", source.display()))?;
    let is_xacro = source.extension().is_some_and(|ext| ext == "xacro")
        || text.contains("<xacro:")
        || text.contains("${");
    ensure!(
        !is_xacro,
        "{0} is a xacro template, not a URDF. Expand it first, then pass the result:\n  \
         xacro {0} > robot.urdf",
        source.display()
    );
    let document = roxmltree::Document::parse(&text)
        .with_context(|| format!("{} is not valid XML", source.display()))?;
    match document.root_element().tag_name().name() {
        "robot" => Ok(text),
        "mujoco" => bail!(
            "{0} is an MJCF model; `new` takes URDF. The robot workbench opens MJCF directly:\n  \
             cargo run --release -p robot_workbench -- --robot {0}",
            source.display()
        ),
        other => bail!(
            "{} has the root element <{other}>; a URDF starts with <robot>",
            source.display()
        ),
    }
}

/// Copies every mesh `text` names into `robot_dir` and returns the rewritten URDF.
pub(super) fn import_urdf(
    text: &str,
    source: &Path,
    package_roots: &[PathBuf],
    robot_dir: &Path,
) -> Result<ImportedUrdf> {
    let urdf_dir = source.parent().unwrap_or_else(|| Path::new("."));
    let document = roxmltree::Document::parse(text)?;
    let mut copier = MeshCopier::new(robot_dir);
    let mut edits: Vec<(Range<usize>, String)> = Vec::new();
    let mut missing = Vec::new();
    // Reason to the meshes left out for it, and links that lost a visual.
    let mut left_out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut undrawn: BTreeMap<usize, Vec<Range<usize>>> = BTreeMap::new();
    for mesh in document
        .descendants()
        .filter(|node| node.has_tag_name("mesh"))
    {
        let Some(element) = mesh
            .ancestors()
            .find(|node| node.has_tag_name("visual") || node.has_tag_name("collision"))
        else {
            continue;
        };
        let (Some(filename), Some(link)) = (mesh.attribute_node("filename"), element.parent())
        else {
            continue;
        };
        let collision = element.has_tag_name("collision");
        let uri = filename.value();
        let Some(path) = find_mesh(uri, urdf_dir, package_roots) else {
            let name = link.attribute("name").unwrap_or("?");
            missing.push(format!("  {uri}  (link `{name}`)"));
            continue;
        };
        match copier.copy(&path, collision) {
            Ok((relative, geometry)) => {
                copier.warn_if_millimetres(uri, &geometry, mesh.attribute("scale"));
                edits.push((filename.range_value(), relative));
            }
            Err(error) => {
                left_out
                    .entry(format!("{error:#}"))
                    .or_default()
                    .insert(safe_file_name(&path));
                if collision {
                    edits.push((element.range(), String::new()));
                } else {
                    undrawn
                        .entry(link.range().start)
                        .or_default()
                        .push(element.range());
                }
            }
        }
    }
    for (reason, files) in &left_out {
        let shown = files.iter().take(4).cloned().collect::<Vec<_>>().join(", ");
        let more = if files.len() > 4 { ", ..." } else { "" };
        copier.warnings.push(format!(
            "left out {} mesh file(s): {reason}: {shown}{more}. Links whose visual mesh is \
             missing are drawn as their collision shape. To get the look back, convert the files \
             to STL, OBJ or glTF (Blender does) and point the URDF at them.",
            files.len(),
        ));
    }
    for (link_start, visuals) in undrawn {
        let link = document
            .descendants()
            .find(|node| node.has_tag_name("link") && node.range().start == link_start);
        let stand_in = link.map_or_else(String::new, |link| collisions_as_visuals(link, &edits));
        for (index, range) in visuals.into_iter().enumerate() {
            let text = if index == 0 {
                stand_in.clone()
            } else {
                String::new()
            };
            edits.push((range, text));
        }
    }
    if !missing.is_empty() {
        missing.sort();
        missing.dedup();
        bail!(
            "{} mesh file(s) named by the URDF were not found:\n{}\n\
             Pass the directory that holds the ROS package with --package-root <DIR> \
             (repeatable).",
            missing.len(),
            missing.join("\n")
        );
    }
    let mut xml = text.to_owned();
    edits.sort_by_key(|(range, _)| std::cmp::Reverse(range.start));
    for (range, replacement) in edits {
        xml.replace_range(range, &replacement);
    }
    copier.warnings.dedup();
    Ok(ImportedUrdf {
        xml,
        mesh_count: copier.copied.len(),
        warnings: copier.warnings,
    })
}

/// The link's `<collision>` elements, with `edits` applied, as `<visual>` ones.
fn collisions_as_visuals(
    link: roxmltree::Node<'_, '_>,
    edits: &[(Range<usize>, String)],
) -> String {
    let source = link.document().input_text();
    link.children()
        .filter(|node| node.has_tag_name("collision"))
        // An element that was itself left out has an edit covering all of it.
        .filter(|node| !edits.iter().any(|(range, _)| *range == node.range()))
        .map(|collision| {
            let children: String = collision
                .children()
                .filter(|node| node.has_tag_name("origin") || node.has_tag_name("geometry"))
                .map(|node| {
                    let outer = node.range();
                    let mut inner: Vec<_> = edits
                        .iter()
                        .filter(|(range, _)| outer.start <= range.start && range.end <= outer.end)
                        .collect();
                    inner.sort_by_key(|(range, _)| std::cmp::Reverse(range.start));
                    let mut text = source[outer.clone()].to_owned();
                    for (range, replacement) in inner {
                        text.replace_range(
                            range.start - outer.start..range.end - outer.start,
                            replacement,
                        );
                    }
                    text
                })
                .collect();
            format!("<visual>{children}</visual>")
        })
        .collect()
}

/// Finds a mesh the way ROS tools do: in the named package wherever it sits
/// above the URDF, and in each `--package-root`.
fn find_mesh(uri: &str, urdf_dir: &Path, package_roots: &[PathBuf]) -> Option<PathBuf> {
    let uri = uri.strip_prefix("file://").unwrap_or(uri);
    let direct = resolve_package_uri(uri, urdf_dir);
    if direct.is_file() {
        return Some(direct);
    }
    let packaged = uri
        .strip_prefix("package://")
        .or_else(|| uri.strip_prefix("model://"));
    let (package, relative) = match packaged {
        Some(rest) => rest.split_once('/')?,
        None => ("", uri),
    };
    let absolute_dir = urdf_dir.canonicalize().ok()?;
    package_roots
        .iter()
        .map(PathBuf::as_path)
        .chain(absolute_dir.ancestors())
        .flat_map(|root| [root.join(package).join(relative), root.join(relative)])
        .find(|candidate| candidate.is_file())
}

/// Copies one mesh and the material and texture files it names into `directory`.
///
/// Used where the format the file came in is kept.
pub(super) fn copy_mesh_file(source: &Path, directory: &Path) -> Result<CopiedMesh> {
    ensure_supported(source)?;
    fs::create_dir_all(directory)?;
    let target = directory.join(safe_file_name(source));
    fs::copy(source, &target)
        .with_context(|| format!("copy {} to {}", source.display(), target.display()))?;
    let source_dir = source.parent().unwrap_or_else(|| Path::new("."));
    for sidecar in sidecar_files(source)? {
        // A sidecar outside the mesh's own directory would land outside the
        // project copy, so it stays behind and loading reports it.
        let inside = Path::new(&sidecar)
            .components()
            .all(|component| matches!(component, Component::Normal(_) | Component::CurDir));
        let from = source_dir.join(&sidecar);
        if !inside || !from.is_file() {
            continue;
        }
        let to = directory.join(&sidecar);
        if let Some(parent) = to.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::copy(&from, &to).with_context(|| format!("copy {}", from.display()))?;
    }
    let warnings = if has_extension(source, "dae") {
        copy_collada_textures(source, directory)?
    } else {
        Vec::new()
    };
    let mesh = load_mesh(&target)?;
    Ok(CopiedMesh {
        path: target,
        mesh,
        warnings,
    })
}

/// A mesh file copied into a project.
pub(super) struct CopiedMesh {
    /// Where the copy is.
    pub(super) path: PathBuf,
    /// Its geometry.
    pub(super) mesh: TriangleMesh,
    /// What the copy lacks.
    pub(super) warnings: Vec<String>,
}

/// Puts the textures of a COLLADA file next to its copy, where loading looks
/// after the place the file names, and returns what went wrong.
fn copy_collada_textures(source: &Path, directory: &Path) -> Result<Vec<String>> {
    let mut warnings = Vec::new();
    let mut taken = BTreeSet::new();
    let mesh_name = safe_file_name(source);
    for texture in read_collada_info(source)?.textures {
        let reference = texture.reference;
        let Some((path, name)) = texture
            .path
            .and_then(|path| path.file_name().map(ToOwned::to_owned).map(|n| (path, n)))
        else {
            warnings.push(format!(
                "{mesh_name}: texture {reference} was not found; its surfaces are plain"
            ));
            continue;
        };
        if !taken.insert(name.clone()) {
            warnings.push(format!(
                "{mesh_name}: texture {reference} has the same file name as another one, which \
                 is used in its place; give them different names"
            ));
            continue;
        }
        fs::copy(&path, directory.join(name))
            .with_context(|| format!("copy {}", path.display()))?;
    }
    Ok(warnings)
}

struct MeshCopier<'a> {
    robot_dir: &'a Path,
    /// Source path and use to the path relative to the URDF.
    copied: BTreeMap<(PathBuf, bool), (String, TriangleMesh)>,
    warnings: Vec<String>,
}

impl<'a> MeshCopier<'a> {
    fn new(robot_dir: &'a Path) -> Self {
        Self {
            robot_dir,
            copied: BTreeMap::new(),
            warnings: Vec::new(),
        }
    }

    fn copy(&mut self, source: &Path, collision: bool) -> Result<(String, TriangleMesh)> {
        let key = (source.to_path_buf(), collision);
        if let Some(copied) = self.copied.get(&key) {
            return Ok(copied.clone());
        }
        // One directory per file: links often reuse names such as `base.stl`
        // or `material.mtl` for different contents.
        let stem = safe_stem(source);
        let directory = format!("meshes/{:03}_{stem}", self.copied.len());
        let target_dir = self.robot_dir.join(&directory);
        let result = if collision && !has_extension(source, "stl") {
            self.convert_to_stl(source, &target_dir, &stem)
        } else {
            copy_mesh_file(source, &target_dir).map(|copied| {
                self.warnings.extend(copied.warnings);
                (safe_file_name(&copied.path), copied.mesh)
            })
        };
        match result {
            Ok((name, mesh)) => {
                let copied = (format!("{directory}/{name}"), mesh);
                self.copied.insert(key, copied.clone());
                Ok(copied)
            }
            Err(error) => {
                let _ = fs::remove_dir_all(&target_dir);
                Err(error)
            }
        }
    }

    /// The collider importer reads STL only, so other formats are converted.
    fn convert_to_stl(
        &self,
        source: &Path,
        target_dir: &Path,
        stem: &str,
    ) -> Result<(String, TriangleMesh)> {
        ensure_supported(source)?;
        let mesh = load_mesh(source)?;
        fs::create_dir_all(target_dir)?;
        let name = format!("{stem}.stl");
        fs::write(target_dir.join(&name), binary_stl(&mesh))?;
        Ok((name, mesh))
    }

    fn warn_if_millimetres(&mut self, uri: &str, mesh: &TriangleMesh, scale: Option<&str>) {
        let scale = scale
            .and_then(|text| {
                text.split_whitespace()
                    .map(|value| value.parse::<f64>().ok().map(f64::abs))
                    .collect::<Option<Vec<_>>>()
            })
            .and_then(|values| values.into_iter().reduce(f64::max))
            .unwrap_or(1.0);
        let extent_m = mesh_extent(mesh) * scale;
        if extent_m > SUSPICIOUS_LINK_EXTENT_M {
            let mut warning = String::new();
            let _ = write!(
                warning,
                "{uri} is {extent_m:.0} m across; it is probably in millimetres. \
                 Add scale=\"0.001 0.001 0.001\" to its <mesh>."
            );
            self.warnings.push(warning);
        }
    }
}

fn ensure_supported(source: &Path) -> Result<()> {
    ensure!(
        MESH_EXTENSIONS.iter().any(|ext| has_extension(source, ext)),
        "unsupported mesh format `{}` (supported: {})",
        source
            .extension()
            .map_or_else(String::new, |ext| ext.to_string_lossy().into_owned()),
        MESH_EXTENSIONS.join(", ")
    );
    Ok(())
}

pub(super) fn has_extension(path: &Path, extension: &str) -> bool {
    path.extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case(extension))
}

/// Largest side of the mesh's bounding box, in the file's own units.
fn mesh_extent(mesh: &TriangleMesh) -> f64 {
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for position in &mesh.positions {
        for axis in 0..3 {
            min[axis] = min[axis].min(position[axis]);
            max[axis] = max[axis].max(position[axis]);
        }
    }
    (0..3)
        .map(|axis| f64::from(max[axis] - min[axis]))
        .fold(0.0, f64::max)
}

/// Relative paths of the files an OBJ or glTF file needs next to it.
fn sidecar_files(source: &Path) -> Result<Vec<String>> {
    let mut files = Vec::new();
    if has_extension(source, "obj") {
        let text = String::from_utf8_lossy(&fs::read(source)?).into_owned();
        for library in directive_values(&text, "mtllib") {
            let path = source.with_file_name(&library);
            if let Ok(bytes) = fs::read(&path) {
                let materials = String::from_utf8_lossy(&bytes).into_owned();
                for line in materials.lines() {
                    let line = line.trim();
                    if line.starts_with("map_") || line.starts_with("bump ") {
                        // Options such as `-bm 1.0` come before the file name.
                        files.extend(line.split_whitespace().last().map(str::to_owned));
                    }
                }
            }
            files.push(library);
        }
    } else if has_extension(source, "gltf") {
        let document: serde_json::Value = serde_json::from_slice(&fs::read(source)?)
            .with_context(|| format!("parse {}", source.display()))?;
        for section in ["buffers", "images"] {
            let entries = document[section].as_array().into_iter().flatten();
            files.extend(
                entries
                    .filter_map(|entry| entry["uri"].as_str())
                    .filter(|uri| !uri.starts_with("data:"))
                    .map(str::to_owned),
            );
        }
    }
    Ok(files)
}

fn directive_values(text: &str, directive: &str) -> Vec<String> {
    text.lines()
        .filter_map(|line| line.trim().strip_prefix(directive))
        .filter(|rest| rest.starts_with(char::is_whitespace))
        .map(|rest| rest.trim().to_owned())
        .collect()
}

pub(super) fn safe_name(name: &str) -> String {
    let safe: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if safe.is_empty() {
        "model".into()
    } else {
        safe
    }
}

fn safe_stem(path: &Path) -> String {
    safe_name(&path.file_stem().unwrap_or_default().to_string_lossy())
}

fn safe_file_name(path: &Path) -> String {
    let extension = path.extension().unwrap_or_default().to_string_lossy();
    format!("{}.{}", safe_stem(path), extension.to_ascii_lowercase())
}

/// Encodes a mesh as binary STL.
fn binary_stl(mesh: &TriangleMesh) -> Vec<u8> {
    let mut bytes = vec![0_u8; 80];
    let triangles = u32::try_from(mesh.triangle_count()).unwrap_or(u32::MAX);
    bytes.extend(triangles.to_le_bytes());
    for face in mesh.indices.chunks_exact(3) {
        let corners = [face[0], face[1], face[2]].map(|index| mesh.positions[index as usize]);
        let edge = |a: [f32; 3], b: [f32; 3]| [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let (u, v) = (edge(corners[0], corners[1]), edge(corners[0], corners[2]));
        let normal = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let length = normal.iter().map(|n| n * n).sum::<f32>().sqrt();
        let unit = normal.map(|n| if length > 0.0 { n / length } else { 0.0 });
        for value in unit.iter().chain(corners.iter().flatten()) {
            bytes.extend(value.to_le_bytes());
        }
        bytes.extend([0_u8; 2]);
    }
    bytes
}
