//! COLLADA (`.dae`) mesh loading.
//!
//! Reads what robot descriptions and CAD exports use: polygon geometry placed by
//! a node tree, with a colour or a texture per material. Animation, skinning,
//! lights and cameras are not read. Coordinates come out in metres and keep the
//! file's own axes, as RViz does for the meshes of a URDF.

use crate::mesh::{
    cross, invalid_mesh, length_squared, mesh_with_flat_normals, subtract, validate_triangle_mesh,
    LoadedMeshPart, MeshLoadError, TriangleMesh,
};
use crate::{ImageFrame, PbrMaterial};
use rne_math::{Mat4, Vec3};
use roxmltree::{Document, Node, NodeId};
use std::cell::RefCell;
use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// Nodes may instance other nodes, so files can be deep or refer to themselves.
const MAX_NODE_DEPTH: usize = 64;
const MAX_INSTANCES: usize = 100_000;

/// Axis that points up in a COLLADA file.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ColladaUpAxis {
    /// `X_UP`.
    X,
    /// `Y_UP`, also when the file does not say.
    #[default]
    Y,
    /// `Z_UP`.
    Z,
}

/// What a COLLADA file says about itself besides its geometry.
#[derive(Clone, Debug, PartialEq)]
pub struct ColladaInfo {
    /// Axis that points up. Loading the mesh leaves it as it is.
    pub up_axis: ColladaUpAxis,
    /// The texture files the materials use.
    pub textures: Vec<ColladaTexture>,
}

/// A texture file that a COLLADA file names.
#[derive(Clone, Debug, PartialEq)]
pub struct ColladaTexture {
    /// The name as the file gives it.
    pub reference: String,
    /// Where it was found: where the file says, or else next to the file. A
    /// texture that was not found leaves its material without one.
    pub path: Option<PathBuf>,
}

/// Reads a COLLADA file's up axis and the textures its materials use.
pub fn read_collada_info(path: &Path) -> Result<ColladaInfo, MeshLoadError> {
    let text = read_text(path)?;
    let document = parse(path, &text)?;
    let up_axis = document
        .descendants()
        .find(|node| node.has_tag_name("up_axis"));
    let file = ColladaFile::new(path, &document);
    let mut textures: Vec<ColladaTexture> = Vec::new();
    for effect in document
        .descendants()
        .filter(|node| node.has_tag_name("effect"))
    {
        let Some(reference) = file.diffuse_texture(effect) else {
            continue;
        };
        if textures.iter().all(|known| known.reference != reference) {
            textures.push(ColladaTexture {
                path: find_texture(path, &reference),
                reference,
            });
        }
    }
    Ok(ColladaInfo {
        up_axis: match up_axis.map(text_of) {
            Some("X_UP") => ColladaUpAxis::X,
            Some("Z_UP") => ColladaUpAxis::Z,
            _ => ColladaUpAxis::Y,
        },
        textures,
    })
}

/// Loads one part per material and instance.
pub(crate) fn load_collada_parts(path: &Path) -> Result<Vec<LoadedMeshPart>, MeshLoadError> {
    let text = read_text(path)?;
    let document = parse(path, &text)?;
    let mut file = ColladaFile::new(path, &document);
    let metres = document
        .descendants()
        .find(|node| node.has_tag_name("unit"))
        .and_then(|unit| unit.attribute("meter"))
        .map_or(Some(1.0), |value| value.trim().parse::<f64>().ok())
        .filter(|metres| metres.is_finite() && *metres > 0.0)
        .ok_or_else(|| file.invalid("the unit is not a positive number of metres"))?;
    let to_metres = Mat4::from_scale(Vec3::splat(metres));
    let scene = document
        .descendants()
        .find(|node| node.has_tag_name("instance_visual_scene"))
        .and_then(|instance| file.target(instance))
        .or_else(|| {
            document
                .descendants()
                .find(|node| node.has_tag_name("visual_scene"))
        });
    if let Some(scene) = scene {
        for node in children(scene, "node") {
            file.add_node(node, to_metres, 0)?;
        }
    } else {
        // Without a scene the file is a library; take all of it.
        for geometry in document
            .descendants()
            .filter(|node| node.has_tag_name("geometry"))
        {
            file.add_geometry(geometry, None, to_metres)?;
        }
    }
    if file.parts.is_empty() {
        return Err(file.invalid("COLLADA file shows no triangles"));
    }
    Ok(file.parts)
}

fn read_text(path: &Path) -> Result<String, MeshLoadError> {
    let bytes = fs::read(path).map_err(|error| MeshLoadError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    // Older exporters write names in other encodings; the numbers are ASCII.
    let text = String::from_utf8_lossy(&bytes);
    Ok(text.trim_start_matches('\u{feff}').to_owned())
}

fn parse<'a>(path: &Path, text: &'a str) -> Result<Document<'a>, MeshLoadError> {
    let document = Document::parse(text).map_err(|error| {
        invalid_mesh(
            &path.display().to_string(),
            format!("not valid XML: {error}"),
        )
    })?;
    if !document.root_element().has_tag_name("COLLADA") {
        return Err(invalid_mesh(
            &path.display().to_string(),
            "the root element is not <COLLADA>",
        ));
    }
    Ok(document)
}

fn child<'a, 'input>(node: Node<'a, 'input>, tag: &str) -> Option<Node<'a, 'input>> {
    node.children().find(|child| child.has_tag_name(tag))
}

fn children<'a, 'input: 'a>(
    node: Node<'a, 'input>,
    tag: &'a str,
) -> impl Iterator<Item = Node<'a, 'input>> + 'a {
    node.children().filter(move |child| child.has_tag_name(tag))
}

fn text_of<'a>(node: Node<'a, '_>) -> &'a str {
    node.text().unwrap_or_default().trim()
}

/// Looks where the file says, then for the bare file name next to the mesh, where
/// exporters that wrote another computer's path usually left it.
fn find_texture(mesh: &Path, reference: &str) -> Option<PathBuf> {
    let directory = mesh.parent().unwrap_or_else(|| Path::new("."));
    let name = reference.strip_prefix("file://").unwrap_or(reference);
    let name = percent_decoded(name).replace('\\', "/");
    let base = name.rsplit('/').next()?;
    [directory.join(&name), directory.join(base)]
        .into_iter()
        .find(|path| path.is_file())
}

fn percent_decoded(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut decoded = Vec::with_capacity(bytes.len());
    let mut index = 0;
    while index < bytes.len() {
        let code = (bytes[index] == b'%')
            .then(|| text.get(index + 1..index + 3))
            .flatten()
            .and_then(|digits| u8::from_str_radix(digits, 16).ok());
        decoded.push(code.unwrap_or(bytes[index]));
        index += if code.is_some() { 3 } else { 1 };
    }
    String::from_utf8_lossy(&decoded).into_owned()
}

/// Numbers of a `<source>`, `stride` of them per element.
struct Source {
    values: Vec<f64>,
    offset: usize,
    stride: usize,
}

impl Source {
    fn get<const N: usize>(&self, index: usize) -> Option<[f64; N]> {
        if self.stride < N {
            return None;
        }
        let start = index.checked_mul(self.stride)?.checked_add(self.offset)?;
        self.values
            .get(start..start.checked_add(N)?)?
            .try_into()
            .ok()
    }
}

/// One `<input>` of a primitive that is read: its data and place in the index list.
struct Input {
    source: Rc<Source>,
    offset: usize,
}

#[derive(Clone)]
struct Material {
    color: Option<[f32; 4]>,
    texture: Option<ImageFrame>,
    pbr: PbrMaterial,
}

struct ColladaFile<'a, 'input> {
    path: &'a Path,
    by_id: HashMap<&'a str, Node<'a, 'input>>,
    materials: HashMap<&'a str, Material>,
    /// Sources already read; a mesh's primitives share them.
    sources: RefCell<HashMap<NodeId, Rc<Source>>>,
    parts: Vec<LoadedMeshPart>,
    instances: usize,
}

impl<'a, 'input: 'a> ColladaFile<'a, 'input> {
    fn new(path: &'a Path, document: &'a Document<'input>) -> Self {
        let mut by_id = HashMap::new();
        for node in document.descendants() {
            if let Some(id) = node.attribute("id") {
                by_id.entry(id).or_insert(node);
            }
        }
        Self {
            path,
            by_id,
            materials: HashMap::new(),
            sources: RefCell::default(),
            parts: Vec::new(),
            instances: 0,
        }
    }

    fn invalid(&self, message: impl Into<String>) -> MeshLoadError {
        invalid_mesh(&self.path.display().to_string(), message)
    }

    /// Element that an instance's `url` or an input's `source` points at.
    fn target(&self, node: Node<'a, 'input>) -> Option<Node<'a, 'input>> {
        let url = node.attribute("url").or_else(|| node.attribute("source"))?;
        self.by_id.get(url.trim().trim_start_matches('#')).copied()
    }

    fn required_target(&self, node: Node<'a, 'input>) -> Result<Node<'a, 'input>, MeshLoadError> {
        self.target(node).ok_or_else(|| {
            self.invalid(format!(
                "<{}> points at something that is not in the file",
                node.tag_name().name()
            ))
        })
    }

    fn numbers(&self, node: Node<'a, 'input>) -> Result<Vec<f64>, MeshLoadError> {
        text_of(node)
            .split_ascii_whitespace()
            .map(|word| word.parse::<f64>().ok().filter(|value| value.is_finite()))
            .collect::<Option<_>>()
            .ok_or_else(|| {
                self.invalid(format!(
                    "<{}> holds something other than numbers",
                    node.tag_name().name()
                ))
            })
    }

    fn indices(&self, node: Node<'a, 'input>) -> Result<Vec<usize>, MeshLoadError> {
        text_of(node)
            .split_ascii_whitespace()
            .map(|word| word.parse().ok())
            .collect::<Option<_>>()
            .ok_or_else(|| {
                self.invalid(format!(
                    "<{}> holds something other than indices",
                    node.tag_name().name()
                ))
            })
    }

    fn add_node(
        &mut self,
        node: Node<'a, 'input>,
        parent: Mat4,
        depth: usize,
    ) -> Result<(), MeshLoadError> {
        if depth > MAX_NODE_DEPTH {
            return Err(self.invalid("the nodes are nested too deeply or in a circle"));
        }
        self.instances += 1;
        if self.instances > MAX_INSTANCES {
            return Err(self.invalid(format!("the scene has more than {MAX_INSTANCES} nodes")));
        }
        let mut transform = parent;
        for element in node.children().filter(Node::is_element) {
            transform *= match element.tag_name().name() {
                "matrix" => {
                    let values: [f64; 16] = self.exactly(element)?;
                    Mat4::from_cols_array(&values).transpose()
                }
                "translate" => Mat4::from_translation(Vec3::from(self.exactly::<3>(element)?)),
                "scale" => Mat4::from_scale(Vec3::from(self.exactly::<3>(element)?)),
                "rotate" => {
                    let [x, y, z, angle_deg] = self.exactly(element)?;
                    let axis = Vec3::new(x, y, z).normalize_or_zero();
                    if axis == Vec3::ZERO {
                        Mat4::IDENTITY
                    } else {
                        Mat4::from_axis_angle(axis, angle_deg.to_radians())
                    }
                }
                other @ ("skew" | "lookat") => {
                    return Err(self.invalid(format!("<{other}> is not supported")));
                }
                _ => continue,
            };
        }
        for element in node.children().filter(Node::is_element) {
            match element.tag_name().name() {
                "node" => self.add_node(element, transform, depth + 1)?,
                "instance_node" => {
                    self.add_node(self.required_target(element)?, transform, depth + 1)?;
                }
                "instance_geometry" => {
                    self.add_geometry(self.required_target(element)?, Some(element), transform)?;
                }
                "instance_controller" => {
                    return Err(self.invalid(
                        "the mesh is skinned to a skeleton, which is not supported; export it \
                         without its armature",
                    ));
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn exactly<const N: usize>(&self, node: Node<'a, 'input>) -> Result<[f64; N], MeshLoadError> {
        self.numbers(node)?.try_into().map_err(|values: Vec<f64>| {
            self.invalid(format!(
                "<{}> has {} numbers instead of {N}",
                node.tag_name().name(),
                values.len()
            ))
        })
    }

    fn add_geometry(
        &mut self,
        geometry: Node<'a, 'input>,
        instance: Option<Node<'a, 'input>>,
        transform: Mat4,
    ) -> Result<(), MeshLoadError> {
        let Some(mesh) = child(geometry, "mesh") else {
            // Splines have no surface.
            return Ok(());
        };
        for primitive in mesh.children().filter(Node::is_element) {
            let polygons = self.polygons(primitive)?;
            if polygons.is_empty() {
                continue;
            }
            let mesh = self.triangles(primitive, &polygons, transform)?;
            let Some(mesh) = mesh else { continue };
            validate_triangle_mesh(self.path, &mesh)?;
            let material = self.material(primitive, instance)?;
            self.parts.push(LoadedMeshPart {
                mesh,
                base_color_texture: material.texture,
                base_color_rgba: material.color,
                material: material.pbr,
            });
        }
        Ok(())
    }

    /// Splits a primitive's index list into convex polygons, in corners: each is
    /// a range of the list in units of its stride.
    fn polygons(&self, primitive: Node<'a, 'input>) -> Result<Vec<Polygon>, MeshLoadError> {
        let stride = index_stride(primitive);
        let mut polygons = Vec::new();
        let kind = primitive.tag_name().name();
        match kind {
            "triangles" | "polylist" | "polygons" | "trifans" | "tristrips" => {}
            _ => return Ok(polygons),
        }
        if children(primitive, "ph").next().is_some() {
            return Err(self.invalid("polygons with holes are not supported; triangulate the mesh"));
        }
        let mut sizes = match child(primitive, "vcount") {
            Some(node) if kind == "polylist" => self.indices(node)?.into_iter(),
            _ => Vec::new().into_iter(),
        };
        for list in children(primitive, "p") {
            let indices = self.indices(list)?;
            if !indices.len().is_multiple_of(stride) {
                return Err(self.invalid("an index list ends in the middle of a corner"));
            }
            let mut corners = indices.chunks_exact(stride).map(<[usize]>::to_vec);
            match kind {
                "triangles" => loop {
                    let triangle: Vec<_> = corners.by_ref().take(3).collect();
                    match triangle.len() {
                        0 => break,
                        3 => polygons.push(triangle),
                        _ => return Err(self.invalid("a triangle has fewer than three corners")),
                    }
                },
                "polylist" => {
                    for size in sizes.by_ref() {
                        let polygon: Vec<_> = corners.by_ref().take(size).collect();
                        if polygon.len() != size {
                            return Err(self.invalid("<vcount> asks for more corners than <p> has"));
                        }
                        polygons.push(polygon);
                    }
                }
                "tristrips" => {
                    let strip: Vec<_> = corners.collect();
                    for (index, triangle) in strip.windows(3).enumerate() {
                        let mut triangle = triangle.to_vec();
                        if index % 2 == 1 {
                            triangle.swap(0, 1);
                        }
                        polygons.push(triangle);
                    }
                }
                _ => polygons.push(corners.collect()),
            }
        }
        polygons.retain(|polygon| polygon.len() >= 3);
        Ok(polygons)
    }

    /// Finds an `<input>` by meaning, also among those of `<vertices>`.
    fn input(
        &self,
        primitive: Node<'a, 'input>,
        semantic: &str,
    ) -> Result<Option<Input>, MeshLoadError> {
        let named = |node: Node<'a, 'input>, semantic: &str| {
            children(node, "input")
                .filter(|input| input.attribute("semantic") == Some(semantic))
                .min_by_key(|input| attribute_number(*input, "set"))
        };
        if let Some(input) = named(primitive, semantic) {
            return Ok(Some(Input {
                source: self.source(self.required_target(input)?)?,
                offset: attribute_number(input, "offset"),
            }));
        }
        let Some(vertex) = named(primitive, "VERTEX") else {
            return Ok(None);
        };
        let Some(input) = named(self.required_target(vertex)?, semantic) else {
            return Ok(None);
        };
        Ok(Some(Input {
            source: self.source(self.required_target(input)?)?,
            offset: attribute_number(vertex, "offset"),
        }))
    }

    fn source(&self, source: Node<'a, 'input>) -> Result<Rc<Source>, MeshLoadError> {
        if let Some(known) = self.sources.borrow().get(&source.id()) {
            return Ok(Rc::clone(known));
        }
        let accessor = source
            .descendants()
            .find(|node| node.has_tag_name("accessor"))
            .ok_or_else(|| self.invalid("a <source> has no <accessor>"))?;
        let array = self
            .target(accessor)
            .or_else(|| child(source, "float_array"))
            .ok_or_else(|| self.invalid("a <source> has no <float_array>"))?;
        let stride = match accessor.attribute("stride") {
            Some(_) => attribute_number(accessor, "stride").max(1),
            None => 1,
        };
        let loaded = Rc::new(Source {
            values: self.numbers(array)?,
            offset: attribute_number(accessor, "offset"),
            stride,
        });
        self.sources
            .borrow_mut()
            .insert(source.id(), Rc::clone(&loaded));
        Ok(loaded)
    }

    fn triangles(
        &self,
        primitive: Node<'a, 'input>,
        polygons: &[Polygon],
        transform: Mat4,
    ) -> Result<Option<TriangleMesh>, MeshLoadError> {
        let positions = self
            .input(primitive, "POSITION")?
            .ok_or_else(|| self.invalid("a primitive has no positions"))?;
        let normals = self.input(primitive, "NORMAL")?;
        let texcoords = self.input(primitive, "TEXCOORD")?;
        let missing = || self.invalid("an index is beyond the end of its data");

        let normal_transform = transform.inverse().transpose();
        // A mirroring transform turns every triangle inside out.
        let mirrored = transform.determinant() < 0.0;
        let mut mesh = TriangleMesh {
            positions: Vec::new(),
            normals: Vec::new(),
            texcoords: Vec::new(),
            indices: Vec::new(),
            skinning: None,
        };
        let mut known: HashMap<[usize; 3], u32> = HashMap::new();
        for polygon in polygons {
            let mut corners = Vec::with_capacity(polygon.len());
            for corner in polygon {
                let at =
                    |input: &Option<Input>| input.as_ref().map_or(0, |input| corner[input.offset]);
                let key = [corner[positions.offset], at(&normals), at(&texcoords)];
                if let Some(index) = known.get(&key) {
                    corners.push(*index);
                    continue;
                }
                let position = positions.source.get::<3>(key[0]).ok_or_else(missing)?;
                let position = transform.transform_point3(Vec3::from(position));
                let normal = match &normals {
                    Some(input) => {
                        let normal = input.source.get::<3>(key[1]).ok_or_else(missing)?;
                        normal_transform
                            .transform_vector3(Vec3::from(normal))
                            .normalize_or_zero()
                    }
                    None => Vec3::ZERO,
                };
                let texcoord = match &texcoords {
                    Some(input) => input.source.get::<2>(key[2]).ok_or_else(missing)?,
                    None => [0.0; 2],
                };
                let index = u32::try_from(mesh.positions.len())
                    .map_err(|_| self.invalid("the mesh has too many vertices"))?;
                mesh.positions
                    .push(position.to_array().map(|value| value as f32));
                mesh.normals
                    .push(normal.to_array().map(|value| value as f32));
                mesh.texcoords.push(texcoord.map(|value| value as f32));
                known.insert(key, index);
                corners.push(index);
            }
            for pair in corners[1..].windows(2) {
                let (second, third) = if mirrored {
                    (pair[1], pair[0])
                } else {
                    (pair[0], pair[1])
                };
                mesh.indices.extend([corners[0], second, third]);
            }
        }
        if mesh.indices.is_empty() {
            return Ok(None);
        }
        if normals.is_none() {
            return Ok(Some(mesh_with_flat_normals(
                &mesh.positions,
                &mesh.texcoords,
                &mesh.indices,
            )));
        }
        fill_missing_normals(&mut mesh);
        Ok(Some(mesh))
    }

    /// The material that an instance binds to a primitive's symbol.
    fn material(
        &mut self,
        primitive: Node<'a, 'input>,
        instance: Option<Node<'a, 'input>>,
    ) -> Result<Material, MeshLoadError> {
        let symbol = primitive.attribute("material").unwrap_or_default();
        let bound = instance.and_then(|instance| {
            instance
                .descendants()
                .filter(|node| node.has_tag_name("instance_material"))
                .find(|node| node.attribute("symbol") == Some(symbol))
                .and_then(|node| node.attribute("target"))
        });
        let id = bound.unwrap_or(symbol).trim_start_matches('#');
        if let Some(material) = self.materials.get(id) {
            return Ok(material.clone());
        }
        let effect = self
            .by_id
            .get(id)
            .and_then(|material| child(*material, "instance_effect"))
            .and_then(|instance| self.target(instance));
        let mut material = Material {
            color: None,
            texture: None,
            pbr: PbrMaterial::default(),
        };
        if let Some(effect) = effect {
            material = self.effect(effect)?;
        }
        self.materials.insert(id, material.clone());
        Ok(material)
    }

    fn effect(&self, effect: Node<'a, 'input>) -> Result<Material, MeshLoadError> {
        let color = |name: &str| -> Result<Option<[f32; 3]>, MeshLoadError> {
            let Some(node) = shading(effect, name).and_then(|node| child(node, "color")) else {
                return Ok(None);
            };
            let values = self.numbers(node)?;
            Ok(values
                .first_chunk::<3>()
                .map(|rgb| rgb.map(|value| value.clamp(0.0, 1.0) as f32)))
        };
        let texture = self
            .diffuse_texture(effect)
            .and_then(|reference| find_texture(self.path, &reference))
            .map(|file| {
                let decoded = image::open(&file).map_err(|error| {
                    invalid_mesh(
                        &file.display().to_string(),
                        format!("could not decode material texture: {error}"),
                    )
                })?;
                let rgba8 = decoded.to_rgba8();
                Ok(ImageFrame::from_rgba8(
                    rgba8.width(),
                    rgba8.height(),
                    rgba8.into_raw(),
                ))
            })
            .transpose()?;
        // Exporters disagree on what <transparent> means, so parts are opaque.
        let base = if texture.is_some() {
            Some([1.0; 3])
        } else {
            color("diffuse")?
        };
        let base = base.map(|[r, g, b]| [r, g, b, 1.0]);
        let shininess = shading(effect, "shininess")
            .and_then(|node| child(node, "float"))
            .and_then(|node| text_of(node).parse::<f32>().ok())
            .filter(|value| value.is_finite());
        let roughness = shininess.map_or(PbrMaterial::default().roughness, |shininess| {
            (2.0 / (shininess.max(0.0) + 2.0)).sqrt()
        });
        Ok(Material {
            color: base,
            texture,
            pbr: PbrMaterial::new(
                base.unwrap_or([1.0; 4]),
                roughness,
                0.0,
                color("emission")?.unwrap_or([0.0; 3]),
            ),
        })
    }

    /// File name of an effect's diffuse texture, through the sampler and surface
    /// parameters that COLLADA 1.4 puts between them.
    fn diffuse_texture(&self, effect: Node<'a, 'input>) -> Option<String> {
        let texture = child(shading(effect, "diffuse")?, "texture")?;
        let parameter = |sid: &str| {
            effect
                .descendants()
                .find(|node| node.has_tag_name("newparam") && node.attribute("sid") == Some(sid))
        };
        let sampler = texture.attribute("texture")?;
        let mut image = sampler;
        if let Some(sampler) = parameter(sampler).and_then(|node| child(node, "sampler2D")) {
            if let Some(instance) = child(sampler, "instance_image") {
                image = instance.attribute("url")?.trim_start_matches('#');
            } else {
                let surface = parameter(text_of(child(sampler, "source")?))?;
                image = text_of(child(child(surface, "surface")?, "init_from")?);
            }
        }
        let file = child(*self.by_id.get(image)?, "init_from")?;
        let name = child(file, "ref").map_or_else(|| text_of(file), text_of);
        (!name.is_empty()).then(|| name.to_owned())
    }
}

/// The corners of a polygon, each with one index per input offset.
type Polygon = Vec<Vec<usize>>;

fn index_stride(primitive: Node<'_, '_>) -> usize {
    primitive
        .children()
        .filter(|node| node.has_tag_name("input"))
        .map(|input| attribute_number(input, "offset") + 1)
        .max()
        .unwrap_or(1)
}

fn attribute_number(node: Node<'_, '_>, name: &str) -> usize {
    node.attribute(name)
        .and_then(|value| value.trim().parse::<u32>().ok())
        .unwrap_or(0) as usize
}

/// A channel such as `diffuse` of an effect's shading model.
fn shading<'a, 'input>(effect: Node<'a, 'input>, channel: &str) -> Option<Node<'a, 'input>> {
    effect
        .descendants()
        .find(|node| {
            ["phong", "lambert", "blinn", "constant"]
                .iter()
                .any(|model| node.has_tag_name(*model))
        })
        .and_then(|model| child(model, channel))
}

/// Gives corners without a usable normal that of their triangle.
fn fill_missing_normals(mesh: &mut TriangleMesh) {
    for triangle in mesh.indices.chunks_exact(3) {
        let corners = [triangle[0], triangle[1], triangle[2]].map(|index| index as usize);
        if corners
            .iter()
            .all(|corner| mesh.normals[*corner] != [0.0; 3])
        {
            continue;
        }
        let [a, b, c] = corners.map(|corner| mesh.positions[corner]);
        let normal = cross(subtract(b, a), subtract(c, a));
        let length = length_squared(normal).sqrt();
        let normal = if length > 0.0 {
            normal.map(|value| value / length)
        } else {
            [0.0, 0.0, 1.0]
        };
        for corner in corners {
            if mesh.normals[corner] == [0.0; 3] {
                mesh.normals[corner] = normal;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{load_mesh, load_mesh_parts};

    /// A unit square in the XY plane with `primitive` and `nodes` filled in.
    fn file(unit: &str, primitive: &str, nodes: &str) -> String {
        format!(
            r##"<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>{unit}<up_axis>Z_UP</up_axis></asset>
  <library_images><image id="img"><init_from>../textures/my%20wood.png</init_from></image></library_images>
  <library_effects>
    <effect id="red-fx"><profile_COMMON><technique sid="common"><phong>
      <diffuse><color>0.8 0.1 0.2 1</color></diffuse><shininess><float>6</float></shininess>
    </phong></technique></profile_COMMON></effect>
    <effect id="wood-fx"><profile_COMMON>
      <newparam sid="surface"><surface type="2D"><init_from>img</init_from></surface></newparam>
      <newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>
      <technique sid="common"><lambert><diffuse><texture texture="sampler" texcoord="UV"/></diffuse></lambert></technique>
    </profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="red"><instance_effect url="#red-fx"/></material>
    <material id="wood"><instance_effect url="#wood-fx"/></material>
  </library_materials>
  <library_geometries><geometry id="square"><mesh>
    <source id="pos"><float_array id="pos-a" count="12">0 0 0 1 0 0 1 1 0 0 1 0</float_array>
      <technique_common><accessor source="#pos-a" count="4" stride="3"/></technique_common></source>
    <source id="nrm"><float_array id="nrm-a" count="3">0 0 1</float_array>
      <technique_common><accessor source="#nrm-a" count="1" stride="3"/></technique_common></source>
    <source id="uv"><float_array id="uv-a" count="8">0 0 1 0 1 1 0 1</float_array>
      <technique_common><accessor source="#uv-a" count="4" stride="2"/></technique_common></source>
    <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
    {primitive}
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene">{nodes}</visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>"##
        )
    }

    const VERTEX: &str = r##"<input semantic="VERTEX" source="#vtx" offset="0"/>"##;
    const NODE: &str = r##"<node><instance_geometry url="#square"/></node>"##;

    fn write(text: &str) -> (tempfile::TempDir, PathBuf) {
        let directory = tempfile::tempdir().unwrap();
        fs::create_dir(directory.path().join("meshes")).unwrap();
        let path = directory.path().join("meshes/part.DAE");
        fs::write(&path, text).unwrap();
        (directory, path)
    }

    fn bounds(mesh: &TriangleMesh) -> [[f32; 3]; 2] {
        let extreme = |pick: fn(f32, f32) -> f32| {
            mesh.positions
                .iter()
                .copied()
                .reduce(|a, b| [0, 1, 2].map(|axis| pick(a[axis], b[axis])))
                .unwrap()
        };
        [extreme(f32::min), extreme(f32::max)]
    }

    /// Whether each triangle's winding agrees with its stored normals.
    fn winding_matches_normals(mesh: &TriangleMesh) -> bool {
        mesh.indices.chunks_exact(3).all(|triangle| {
            let [a, b, c] = [0, 1, 2].map(|i| mesh.positions[triangle[i] as usize]);
            let normal = cross(subtract(b, a), subtract(c, a));
            let stored = mesh.normals[triangle[0] as usize];
            normal.iter().zip(stored).map(|(x, y)| x * y).sum::<f32>() > 0.0
        })
    }

    #[test]
    fn node_transforms_and_units_place_the_geometry() {
        let square = format!(
            r##"<polylist count="1">{VERTEX}<input semantic="NORMAL" source="#nrm" offset="1"/><vcount>4</vcount><p>0 0 1 0 2 0 3 0</p></polylist>"##
        );
        // Doubled along x, a quarter turn about z, then moved: x is -20..-10 cm.
        let nodes = r##"<node><translate>-10 0 5</translate><rotate>0 0 1 90</rotate>
            <node><scale>20 10 1</scale><instance_node url="#shared"/></node></node>
            <node><matrix>-1 0 0 0  0 1 0 0  0 0 1 0  0 0 0 1</matrix>
              <node id="shared"><instance_geometry url="#square"/></node></node>"##;
        let (_directory, path) = write(&file(
            r#"<unit name="centimeter" meter="0.01"/>"#,
            &square,
            nodes,
        ));
        let parts = load_mesh_parts(&path).unwrap();
        assert_eq!(parts.len(), 2);
        let expected = [
            [[-0.2, 0.0, 0.05], [-0.1, 0.2, 0.05]],
            // Mirrored in x, but still facing the way its normals do.
            [[-0.01, 0.0, 0.0], [0.0, 0.01, 0.0]],
        ];
        for (part, expected) in parts.iter().zip(expected) {
            assert_eq!(part.mesh.triangle_count(), 2);
            for (a, b) in bounds(&part.mesh)
                .iter()
                .flatten()
                .zip(expected.iter().flatten())
            {
                assert!((a - b).abs() < 1.0e-6, "{:?}", bounds(&part.mesh));
            }
            assert!(winding_matches_normals(&part.mesh));
        }
        assert_eq!(read_collada_info(&path).unwrap().up_axis, ColladaUpAxis::Z);
    }

    #[test]
    fn every_kind_of_polygon_covers_the_square() {
        let kinds = [
            ("triangles", "<p>0 1 2 0 2 3</p>"),
            ("polylist", "<vcount>3 3</vcount><p>0 1 2 0 2 3</p>"),
            ("polygons", "<p>0 1 2 3</p>"),
            ("trifans", "<p>0 1 2 3</p>"),
            ("tristrips", "<p>0 1 3 2</p>"),
        ];
        for (kind, indices) in kinds {
            let primitive = format!("<{kind} count=\"1\">{VERTEX}{indices}</{kind}>");
            let (_directory, path) = write(&file("", &primitive, NODE));
            let mesh = load_mesh(&path).unwrap();
            let area: f32 = mesh
                .indices
                .chunks_exact(3)
                .map(|triangle| {
                    let [a, b, c] = [0, 1, 2].map(|i| mesh.positions[triangle[i] as usize]);
                    // Signed: a triangle facing the wrong way takes away.
                    cross(subtract(b, a), subtract(c, a))[2] / 2.0
                })
                .sum();
            assert!((area - 1.0).abs() < 1.0e-6, "{kind}: {area}");
            // The file has no normals for these, so they come from the faces.
            assert!(mesh.normals.iter().all(|normal| *normal == [0.0, 0.0, 1.0]));
        }
    }

    #[test]
    fn materials_are_bound_by_symbol_and_textures_found() {
        let primitives = format!(
            r##"<triangles material="paint" count="1">{VERTEX}<p>0 1 2</p></triangles>
            <triangles material="wood" count="1">{VERTEX}<input semantic="TEXCOORD" source="#uv" offset="1" set="0"/><p>0 0 2 2 3 3</p></triangles>
            <lines count="1">{VERTEX}<p>0 1</p></lines>"##
        );
        let nodes = r##"<node><instance_geometry url="#square"><bind_material><technique_common>
            <instance_material symbol="paint" target="#red"/></technique_common></bind_material>
            </instance_geometry></node>"##;
        let (directory, path) = write(&file("", &primitives, nodes));
        let parts = load_mesh_parts(&path).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0].base_color_rgba, Some([0.8, 0.1, 0.2, 1.0]));
        assert!((parts[0].material.roughness - 0.5).abs() < 1.0e-6);
        assert_eq!(parts[1].mesh.texcoords[1], [1.0, 1.0]);
        // The texture is missing, which costs its look and nothing else.
        assert_eq!(parts[1].base_color_texture, None);
        let textures = read_collada_info(&path).unwrap().textures;
        assert_eq!(textures.len(), 1);
        assert_eq!(textures[0].reference, "../textures/my%20wood.png");
        assert_eq!(textures[0].path, None);

        for place in ["meshes/my wood.png", "textures/my wood.png"] {
            let image = directory.path().join(place);
            fs::create_dir_all(image.parent().unwrap()).unwrap();
            image::RgbaImage::from_pixel(2, 1, image::Rgba([9, 8, 7, 255]))
                .save(&image)
                .unwrap();
            let found = read_collada_info(&path).unwrap().textures[0].path.clone();
            assert_eq!(
                found.unwrap().canonicalize().unwrap(),
                image.canonicalize().unwrap()
            );
            let texture = load_mesh_parts(&path).unwrap()[1]
                .base_color_texture
                .clone();
            assert_eq!(texture.unwrap().rgba8[..4], [9, 8, 7, 255]);
        }
    }

    #[test]
    fn broken_files_are_errors_and_not_panics() {
        let triangles = |indices: &str| format!("<triangles>{VERTEX}<p>{indices}</p></triangles>");
        let cases = [
            ("not xml".to_owned(), "not valid XML"),
            ("<robot/>".to_owned(), "<COLLADA>"),
            (file("", &triangles("0 1 9"), NODE), "beyond the end"),
            (file("", &triangles("0 1"), NODE), "three corners"),
            (file("", &triangles("0 1 -2"), NODE), "indices"),
            (
                file(r#"<unit meter="0"/>"#, &triangles("0 1 2"), NODE),
                "metres",
            ),
            (file("", &triangles("0 1 2"), ""), "no triangles"),
            (
                file(
                    "",
                    &triangles("0 1 2"),
                    r##"<node id="n"><instance_node url="#n"/></node>"##,
                ),
                "circle",
            ),
            (
                file(
                    "",
                    &triangles("0 1 2"),
                    r##"<node><instance_controller url="#c"/></node>"##,
                ),
                "skeleton",
            ),
            (
                file(
                    "",
                    &triangles("0 1 2"),
                    r##"<node><instance_geometry url="#x"/></node>"##,
                ),
                "not in the file",
            ),
            (
                file(
                    "",
                    &format!(
                        "<polylist>{VERTEX}<vcount>9999999999</vcount><p>0 1 2</p></polylist>"
                    ),
                    NODE,
                ),
                "<vcount>",
            ),
        ];
        for (text, hint) in cases {
            let (_directory, path) = write(&text);
            let error = load_mesh_parts(&path).unwrap_err().to_string();
            assert!(error.contains(hint), "{hint}: {error}");
        }
    }
}
