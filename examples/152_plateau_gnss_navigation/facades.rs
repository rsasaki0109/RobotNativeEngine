//! Procedural facades for the buildings PLATEAU has no photos of: storeys,
//! windows and wall finishes drawn into repeating textures, picked per
//! building by its height and material, and laid on the walls in metres
//! from the building's foot so the floors line up around it.
//!
//! The render only: the GNSS ray tracing and the LiDAR use the mesh as it is.

use crate::plateau::Building;
use crate::render::{linear, SolidMesh};
use crate::streets::{hash, noise, to_srgb};
use rne_render::{ImageFrame, RenderSceneItem};
use std::sync::Arc;

/// Texture size, pixels; one tile holds [`BAYS`] bays by [`STOREYS`] storeys.
const SIZE: u32 = 512;
const BAYS: u32 = 4;
const STOREYS: u32 = 4;
/// Bays and storeys of one texture tile.
pub(crate) const TILE: (f64, f64) = (BAYS as f64, STOREYS as f64);
/// One tile of the blank wall texture spans this, metres.
const WALL_TILE_M: f32 = 4.0;

/// How a facade looks: the wall, its windows and its storey height.
#[derive(Clone, Copy)]
pub(crate) struct Style {
    /// Storey height and bay width, metres.
    pub(crate) storey_m: f64,
    pub(crate) bay_m: f64,
    /// Wall colour (sRGB) and its tile-to-tile variation.
    wall: [f64; 3],
    /// The windows' share of a bay's width and of a storey's height, and
    /// how far above the floor they start (share of the storey).
    pub(crate) window_w: f64,
    pub(crate) window_h: f64,
    pub(crate) sill: f64,
    pub(crate) pattern: Pattern,
    roughness: f32,
    metallic: f32,
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Pattern {
    /// Glass from floor to floor between thin mullions, a dark spandrel at
    /// each slab.
    Curtain,
    /// One window per bay in a solid wall.
    Punched,
    /// A continuous window band along each storey.
    Ribbon,
    /// Punched windows behind a balcony slab and railing on every storey.
    Balconies,
    /// Small windows in a tiled wall (older mid-rise buildings).
    Tiled,
}

pub(crate) const STYLES: [Style; 9] = [
    // 0, 1: glass towers.
    Style {
        storey_m: 4.0,
        bay_m: 1.6,
        wall: [112.0, 142.0, 164.0],
        window_w: 0.94,
        window_h: 0.82,
        sill: 0.12,
        pattern: Pattern::Curtain,
        roughness: 0.2,
        metallic: 0.7,
    },
    Style {
        storey_m: 4.2,
        bay_m: 1.8,
        wall: [136.0, 154.0, 156.0],
        window_w: 0.95,
        window_h: 0.78,
        sill: 0.14,
        pattern: Pattern::Curtain,
        roughness: 0.22,
        metallic: 0.65,
    },
    // 2, 3: offices.
    Style {
        storey_m: 3.8,
        bay_m: 3.2,
        wall: [196.0, 192.0, 182.0],
        window_w: 1.0,
        window_h: 0.45,
        sill: 0.3,
        pattern: Pattern::Ribbon,
        roughness: 0.6,
        metallic: 0.1,
    },
    Style {
        storey_m: 3.6,
        bay_m: 2.4,
        wall: [184.0, 170.0, 150.0],
        window_w: 0.6,
        window_h: 0.5,
        sill: 0.28,
        pattern: Pattern::Punched,
        roughness: 0.7,
        metallic: 0.05,
    },
    // 4, 5, 6: flats.
    Style {
        storey_m: 2.9,
        bay_m: 3.6,
        wall: [214.0, 208.0, 196.0],
        window_w: 0.55,
        window_h: 0.6,
        sill: 0.15,
        pattern: Pattern::Balconies,
        roughness: 0.8,
        metallic: 0.0,
    },
    Style {
        storey_m: 2.9,
        bay_m: 3.4,
        wall: [176.0, 160.0, 140.0],
        window_w: 0.5,
        window_h: 0.6,
        sill: 0.15,
        pattern: Pattern::Balconies,
        roughness: 0.8,
        metallic: 0.0,
    },
    Style {
        storey_m: 3.0,
        bay_m: 2.6,
        wall: [146.0, 120.0, 104.0],
        window_w: 0.42,
        window_h: 0.42,
        sill: 0.3,
        pattern: Pattern::Tiled,
        roughness: 0.75,
        metallic: 0.0,
    },
    // 7, 8: small buildings and shops.
    Style {
        storey_m: 3.2,
        bay_m: 2.8,
        wall: [168.0, 166.0, 160.0],
        window_w: 0.5,
        window_h: 0.45,
        sill: 0.3,
        pattern: Pattern::Punched,
        roughness: 0.85,
        metallic: 0.0,
    },
    Style {
        storey_m: 3.2,
        bay_m: 2.6,
        wall: [196.0, 180.0, 156.0],
        window_w: 0.45,
        window_h: 0.45,
        sill: 0.3,
        pattern: Pattern::Tiled,
        roughness: 0.8,
        metallic: 0.0,
    },
];

/// The style of a building's walls: glass walls curtain glass; the rest
/// by height (offices above 30 m, flats and offices from 12 m, small
/// buildings below), varied by the building's index.
pub(crate) fn style_of(building: &Building, index: usize, glass: bool) -> usize {
    let pick = |choices: &[usize]| {
        choices[(hash(index as i64, 7, 41) * choices.len() as f64) as usize % choices.len()]
    };
    let height = building.z_range.1 - building.z_range.0;
    if glass {
        pick(&[0, 1])
    } else if height > 30.0 {
        pick(&[2, 3, 3, 1])
    } else if height > 12.0 {
        pick(&[3, 4, 5, 6, 2])
    } else {
        pick(&[7, 8, 4, 6])
    }
}

/// The wall colour (sRGB) of a building's procedural facade.
pub(crate) fn wall_colour(building: &Building, index: usize, glass: bool) -> [u8; 3] {
    STYLES[style_of(building, index, glass)]
        .wall
        .map(|c| c as u8)
}

/// A style's repeating texture: [`BAYS`] by [`STOREYS`] windows, each window
/// a little lighter or darker (curtains, lights, reflections), the wall
/// weathered by broad noise.
fn texture(style: &Style, seed: u64) -> ImageFrame {
    let mut rgba = Vec::with_capacity((SIZE * SIZE * 4) as usize);
    let glass_dark = [38.0, 48.0, 58.0];
    for y in 0..SIZE {
        for x in 0..SIZE {
            let (u, v) = (
                f64::from(x) / f64::from(SIZE),
                f64::from(y) / f64::from(SIZE),
            );
            let (bx, by) = (u * f64::from(BAYS), v * f64::from(STOREYS));
            let (bay, storey) = (bx.floor() as i64, by.floor() as i64);
            // Within a storey, 0 at the slab below, 1 at the slab above
            // (image rows run down).
            let (fx, fy) = (bx.fract(), 1.0 - by.fract());
            let grain = hash(i64::from(x), i64::from(y), seed) - 0.5;
            let weather = noise(u, v, 4, seed + 1) - 0.5;
            let streaks = noise(u * 8.0, v * 0.5, 16, seed + 2) - 0.5;
            let mut wall = style
                .wall
                .map(|c| c * (1.0 + weather * 0.10 + streaks * 0.06 + grain * 0.04));
            let pane_tone = hash(bay, storey, seed + 3);
            let pane = |tone: f64| {
                // Mostly dark glass reflecting the sky, some lit or curtained.
                let lift = if tone > 0.85 { 1.9 } else { 0.8 + tone * 0.5 };
                let sky = (1.0 - fy) * 0.25;
                glass_dark.map(|c| c * lift * (1.0 + sky) + grain * 6.0)
            };
            let half_w = style.window_w * 0.5;
            let in_window =
                (fx - 0.5).abs() < half_w && fy > style.sill && fy < style.sill + style.window_h;
            let colour = match style.pattern {
                Pattern::Curtain => {
                    let mullion = (fx - 0.5).abs() > half_w;
                    let spandrel = fy < style.sill || fy > style.sill + style.window_h;
                    if mullion {
                        [150.0, 156.0, 160.0]
                    } else if spandrel {
                        style.wall.map(|c| c * 0.55 + grain * 4.0)
                    } else {
                        // Tinted glass, panes differing a little.
                        let tint = 0.85 + pane_tone * 0.3;
                        let sky = (1.0 - fy) * 0.35 + noise(u, v, 3, seed + 4) * 0.2;
                        style.wall.map(|c| c * tint * (0.7 + sky))
                    }
                }
                Pattern::Ribbon => {
                    let band = fy > style.sill && fy < style.sill + style.window_h;
                    // Mullions every 1.6 m along the band.
                    let mullion = (bx * 2.0).fract() < 0.03;
                    if band && !mullion {
                        pane(hash((bx * 2.0) as i64, storey, seed + 5))
                    } else if band {
                        [120.0, 122.0, 124.0]
                    } else {
                        wall
                    }
                }
                Pattern::Punched | Pattern::Tiled => {
                    if matches!(style.pattern, Pattern::Tiled) {
                        // 0.2 by 0.1 m tiles: a storey of 3 m holds 30 rows.
                        let rows = (by * 30.0).fract();
                        let cols = (bx * 13.0
                            + if (by * 30.0) as i64 % 2 == 0 {
                                0.0
                            } else {
                                0.5
                            })
                        .fract();
                        if rows < 0.12 || cols < 0.06 {
                            wall = wall.map(|c| c * 0.82);
                        }
                    }
                    let frame = (fx - 0.5).abs() < half_w + 0.03
                        && fy > style.sill - 0.03
                        && fy < style.sill + style.window_h + 0.03;
                    if in_window {
                        pane(pane_tone)
                    } else if frame {
                        [110.0, 112.0, 114.0]
                    } else {
                        // A shadow under each sill.
                        let under = fy < style.sill - 0.03
                            && fy > style.sill - 0.08
                            && (fx - 0.5).abs() < half_w;
                        if under {
                            wall.map(|c| c * 0.8)
                        } else {
                            wall
                        }
                    }
                }
                Pattern::Balconies => {
                    // The slab's edge at the bottom of each storey and a
                    // railing above it, the windows set back behind them.
                    let slab = fy < 0.07;
                    let railing = (0.07..0.36).contains(&fy);
                    let partition = fx < 0.035;
                    if slab {
                        wall.map(|c| c * 1.05)
                    } else if partition {
                        wall.map(|c| c * 0.92)
                    } else if railing {
                        // Frosted panels, a little darker than the wall.
                        let rail = if fy > 0.33 { 0.6 } else { 0.78 };
                        [178.0, 182.0, 184.0].map(|c| c * rail + grain * 4.0)
                    } else if in_window {
                        pane(pane_tone)
                    } else {
                        // The recessed wall in the balcony's shade.
                        wall.map(|c| c * 0.72)
                    }
                }
            };
            rgba.extend(to_srgb(colour));
        }
    }
    ImageFrame::from_rgba8(SIZE, SIZE, rgba)
}

/// Whether a texture pixel's place in its bay and storey is smooth.
fn is_smooth(style: &Style, fx: f64, fy: f64) -> bool {
    let across = (fx - 0.5).abs() < 0.5 * style.window_w;
    let up = fy > style.sill && fy < style.sill + style.window_h;
    match style.pattern {
        // Glass and metal alike: a seam at every mullion would shimmer.
        Pattern::Curtain => true,
        Pattern::Ribbon => up,
        _ => across && up,
    }
}

/// The normal and roughness maps of a style's windows: every pane tilted a
/// little its own way, so that the panes of a wall mirror different pieces
/// of the sky, and smooth between matt walls.
fn pane_maps(style: &Style, seed: u64) -> (ImageFrame, ImageFrame) {
    let (mut normals, mut roughness) = (Vec::new(), Vec::new());
    for y in 0..SIZE {
        for x in 0..SIZE {
            let (bx, by) = (
                f64::from(x) / f64::from(SIZE) * f64::from(BAYS),
                f64::from(y) / f64::from(SIZE) * f64::from(STOREYS),
            );
            let glass = is_smooth(style, bx.fract(), 1.0 - by.fract());
            let tilt = |k: u64| {
                if glass {
                    (hash(bx as i64, by as i64, seed + k) - 0.5) * 0.10
                } else {
                    0.0
                }
            };
            let encode = |v: f64| ((v * 0.5 + 0.5) * 255.0).round() as u8;
            normals.extend([encode(tilt(7)), encode(tilt(8)), 255, 255]);
            let r = if glass { 26 } else { 200 };
            roughness.extend([r, r, r, 255]);
        }
    }
    (
        ImageFrame::from_rgba8(SIZE, SIZE, normals),
        ImageFrame::from_rgba8(SIZE, SIZE, roughness),
    )
}

/// The draw item of the wall planes of a style, with its windows.
pub(crate) fn item(mesh: SolidMesh, style: &Style, seed: u64) -> RenderSceneItem {
    let mut item = mesh.item(linear([255, 255, 255]), 1.0, style.metallic, [0.0; 3]);
    item.base_color_texture = Some(Arc::new(texture(style, seed)));
    let (normals, roughness) = pane_maps(style, seed);
    item.material = item
        .material
        .with_texture_maps(Some(Arc::new(normals)), Some(Arc::new(roughness)));
    item
}

/// The draw item of the raised parts of a style's walls: the wall finish
/// without windows. Expects texture coordinates in metres.
pub(crate) fn wall_item(mut mesh: SolidMesh, style: &Style, seed: u64) -> RenderSceneItem {
    mesh.scale_texcoords(1.0 / WALL_TILE_M);
    let mut rgba = Vec::with_capacity((SIZE * SIZE * 4) as usize);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let (u, v) = (
                f64::from(x) / f64::from(SIZE),
                f64::from(y) / f64::from(SIZE),
            );
            let grain = hash(i64::from(x), i64::from(y), seed) - 0.5;
            let weather = noise(u, v, 4, seed + 1) - 0.5;
            let streaks = noise(u, v, 32, seed + 2) - 0.5;
            let mut shade = 1.0 + weather * 0.12 + streaks * 0.05 + grain * 0.05;
            if style.pattern == Pattern::Tiled {
                let row = v * 40.0;
                let column = u * 20.0 + if row as i64 % 2 == 0 { 0.0 } else { 0.5 };
                if row.fract() < 0.12 || column.fract() < 0.06 {
                    shade *= 0.82;
                } else {
                    shade *= 0.95 + 0.1 * hash(column as i64 % 20, row as i64, seed + 3);
                }
            }
            rgba.extend(to_srgb(style.wall.map(|c| c * shade)));
        }
    }
    let mut item = mesh.item(linear([255, 255, 255]), style.roughness, 0.0, [0.0; 3]);
    item.base_color_texture = Some(Arc::new(ImageFrame::from_rgba8(SIZE, SIZE, rgba)));
    item
}
