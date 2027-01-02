//! A greenhouse full of cherry tomatoes that grow by a model from day to day, for
//! robots to look at: how many leaves and fruits there are, how large and how red, is
//! worked out from light and warmth, and then drawn leaf by leaf. Light is followed path
//! by path, and every picture comes with what is true in it.
//!
//! ```text
//! cargo run --release -p growing_crop --example 182_growing_crop -- --smoke
//! cargo run --release -p growing_crop --example 182_growing_crop -- --table
//! cargo run --release -p growing_crop --example 182_growing_crop -- --dataset target/crop --days 30,60,100
//! cargo run --release -p growing_crop --example 182_growing_crop -- --film target/crop-film
//! ```
//!
//! `--seed` throws other dice for the days and for every plant. `--table` prints the crop
//! every ten days. `--dataset` writes, from `--views` places in the aisle each day, color,
//! depth, class, number of the plant and number of the part of every pixel, a JSON file
//! with the camera and the crop, and with `--cloud` all of it as points in `cloud.ply`.
//! `--film` writes the frames of a film in which the crop grows, with `--near` of a few
//! trusses that turn red, and the last of them in the colors of its classes and parts. The world is y-up and in meters; the camera looks
//! along its -z.

#[path = "../181_mandarin_harvest/form.rs"]
#[allow(dead_code)] // That example needs more of it.
mod form;
mod growth;
mod house;
#[path = "../181_mandarin_harvest/paint.rs"]
#[allow(dead_code)] // That example needs more of it.
mod paint;
mod plant;
mod scene;
mod truth;

use form::Chance;
use rne_math::{Transform3, Vec3};
use scene::{looking, Class, Crop, Mean};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

const DAYS: usize = 120;
/// The sun at ten, and a few clouds.
const MORNING: (f64, f64) = (0.36, 0.1);

/// The value after an option, or `other`.
fn option<T: std::str::FromStr>(args: &[String], name: &str, other: T) -> T {
    args.iter()
        .position(|arg| arg == name)
        .and_then(|k| args.get(k + 1))
        .and_then(|value| value.parse().ok())
        .unwrap_or(other)
}

fn told(mean: &Mean) -> String {
    format!(
        "{:>4} {:>6.1} {:>7.1} {:>6.2} {:>8.1} {:>7.1} {:>6.1} {:>8.2}",
        mean.day,
        mean.nodes,
        mean.leaves,
        mean.lai,
        mean.flowers,
        mean.fruits,
        mean.ripe,
        mean.picked_kg_m2
    )
}

const HEAD: &str = " day  nodes  leaves    LAI  flowers  fruits   ripe  kg/m2";

fn table(seed: u64) {
    let mut crop = Crop::new(seed, DAYS);
    println!("{HEAD}");
    for day in (0..=DAYS).step_by(10) {
        crop.grow_to(day);
        println!("{}", told(&crop.mean()));
    }
}

/// Somewhere in the aisle, by chance: along it, or close to a row.
fn view(chance: &mut Chance) -> Transform3 {
    let side = if chance.is(0.5) { 1.0 } else { -1.0 };
    let at = Vec3::new(
        chance.within(-0.1, 0.1),
        chance.within(1.0, 2.0),
        chance.within(-8.0, 0.5),
    );
    let to = if chance.is(0.4) {
        Vec3::new(side * 0.25, chance.within(-0.3, 0.2), -3.0)
    } else {
        Vec3::new(
            side * 0.6,
            chance.within(-0.3, 0.2),
            chance.within(-0.8, 0.2),
        )
    };
    looking(at, at + to)
}

/// Writes pictures of the crop on these days with everything that is known about them.
fn dataset(folder: &Path, seed: u64, args: &[String]) -> std::io::Result<()> {
    let days: String = option(args, "--days", String::from("30,60,100"));
    let wide: u32 = option(args, "--width", 640);
    let (views, samples) = (option(args, "--views", 2), option(args, "--samples", 16));
    let mut crop = Crop::new(seed, DAYS);
    let mut chance = Chance::new(seed, 51);
    let mut days: Vec<usize> = days.split(',').filter_map(|day| day.parse().ok()).collect();
    days.sort_unstable();
    for day in days {
        crop.grow_to(day.min(DAYS));
        let folder = folder.join(format!("seed-{seed:04}-day-{day:03}"));
        std::fs::create_dir_all(&folder)?;
        let (mut frames, mut points) = (Vec::new(), Vec::new());
        for k in 0..views {
            let light = (chance.within(0.2, 0.8), chance.within(0.0, 1.0));
            let shot = crop.shoot(view(&mut chance), [wide, wide * 9 / 16], samples, light);
            shot.write(&folder, &format!("{k:03}"));
            frames.push(shot.json(&crop.mean()));
            if args.iter().any(|arg| arg == "--cloud") {
                points.extend(shot.points());
            }
        }
        if !points.is_empty() {
            truth::write_ply(&folder.join("cloud.ply"), &points)?;
        }
        let classes: Vec<Value> = Class::ALL
            .into_iter()
            .map(|(class, name, color)| json!({"id": class as u8, "name": name, "color": color}))
            .collect();
        let text =
            serde_json::to_string(&json!({"seed": seed, "classes": classes, "frames": frames}))?;
        std::fs::write(folder.join("crop.json"), text)?;
        println!("{}: {views} views", folder.display());
    }
    Ok(())
}

/// Writes the frames of a film: a walk down the aisle while the crop grows, and at its end
/// the same view in the colors of classes and of parts. `crop.jsonl` has the numbers.
fn film(folder: &Path, seed: u64, args: &[String]) -> std::io::Result<()> {
    std::fs::create_dir_all(folder)?;
    let wide: u32 = option(args, "--width", 640);
    let (samples, frames) = (option(args, "--samples", 8), option(args, "--frames", 112));
    let mut crop = Crop::new(seed, DAYS);
    let mut lines = String::new();
    let near = args.iter().any(|arg| arg == "--near");
    for k in 0..frames {
        let t = k as f64 / f64::from(frames as u32 - 1).max(1.0);
        let day = if near { 46.0 + 66.0 * t } else { 112.0 * t };
        crop.grow_to(day.round() as usize);
        let view = if near {
            looking(Vec3::new(0.15, 1.05, -2.0), Vec3::new(0.55, 0.98, -2.4))
        } else {
            let at = Vec3::new(0.0, 1.55 - 0.15 * t, 1.1 - 2.6 * t);
            looking(at, at + Vec3::new(0.55 * t + 0.1, -0.14, -3.0))
        };
        let shot = crop.shoot(view, [wide, wide * 9 / 16], samples, MORNING);
        shot.write_color(&folder.join(format!("frame-{k:04}.png")));
        if k + 1 == frames {
            shot.write_painted(&folder.join("classes.png"), &folder.join("parts.png"));
        }
        lines += &format!("{}\n", crop.mean().json());
        println!("{}", told(&crop.mean()));
    }
    std::fs::write(folder.join("crop.jsonl"), lines)
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let seed = option(&args, "--seed", 7);
    let given = |name: &str| {
        let folder: String = option(&args, name, String::new());
        (!folder.is_empty()).then(|| PathBuf::from(folder))
    };
    if let Some(folder) = given("--dataset") {
        return dataset(&folder, seed, &args);
    }
    if let Some(folder) = given("--film") {
        return film(&folder, seed, &args);
    }
    table(seed);
    if args.iter().any(|arg| arg == "--smoke") {
        let mut crop = Crop::new(seed, DAYS);
        crop.grow_to(70);
        let shot = crop.shoot(view(&mut Chance::new(seed, 51)), [96, 54], 2, MORNING);
        println!("{} points", shot.points().len());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use growth::{Day, Plant, PLANTS_M2};
    use plant::Kind;
    use rne_render::TriangleMesh;

    /// A plant of this seed after so many days that are all alike.
    fn after(days: usize, sun_mj_m2: f64, warm_c: [f64; 2]) -> Plant {
        let mut chance = Chance::new(3, 1);
        let mut plant = Plant::young(&mut chance);
        let day = Day {
            sun_mj_m2,
            hours: 13.0,
            warm_c,
        };
        for _ in 0..days {
            plant.live(&day, &mut chance);
        }
        plant
    }

    fn area_m2(mesh: &TriangleMesh, until: usize) -> f64 {
        let at = |k: u32| {
            let [x, y, z] = mesh.positions[k as usize].map(f64::from);
            Vec3::new(x, y, z)
        };
        let sides = mesh
            .indices
            .chunks_exact(3)
            .filter(|t| t.iter().all(|k| (*k as usize) < until));
        sides
            .map(|t| 0.5 * (at(t[1]) - at(t[0])).cross(at(t[2]) - at(t[0])).length())
            .sum()
    }

    /// Trusses come as de Koning (1994) measured at constant warmth, within a sixth,
    /// though their pace here comes from the nodes of the other model.
    #[test]
    fn trusses_flower_as_fast_as_was_measured() {
        for c in [18.0_f64, 20.0, 23.0] {
            let rate =
                (after(100, 10.0, [c, c]).trusses() - after(60, 10.0, [c, c]).trusses()) / 40.0;
            let measured = -0.3013 + 0.1454 * c.ln();
            assert!(
                (rate / measured - 1.0).abs() < 0.17,
                "{c} degrees: {rate} against {measured}"
            );
        }
    }

    #[test]
    fn less_light_makes_smaller_fruits_and_warmth_ripens_them_sooner() {
        let largest = |plant: &Plant| plant.fruits.iter().map(|f| f.fresh_g()).fold(0.0, f64::max);
        let (dim, bright) = (
            after(110, 3.0, [20.0, 17.0]),
            after(110, 12.0, [20.0, 17.0]),
        );
        assert!(
            largest(&dim) < 0.8 * largest(&bright),
            "{} {}",
            largest(&dim),
            largest(&bright)
        );
        let (cool, warm) = (
            after(110, 10.0, [18.0, 17.0]),
            after(110, 10.0, [23.0, 19.0]),
        );
        assert!(warm.picked > cool.picked);
    }

    /// The leaves that are drawn have the area that the model counts, and the house as
    /// many plants on its ground.
    #[test]
    fn what_is_drawn_is_what_has_grown() {
        assert!((house::GROUND_M2 * PLANTS_M2 - 1.0).abs() < 1.0e-9);
        let plant = after(90, 10.0, [22.0, 17.0]);
        let shapes = plant::Shapes::new();
        let spot = house::spots(5)[40];
        for fine in 0..3 {
            let parts = plant::parts(&plant, &spot, &shapes, fine);
            let count = |kind: fn(&Kind) -> bool| parts.iter().filter(|p| kind(&p.kind)).count();
            assert_eq!(
                count(|k| matches!(k, Kind::Fruit(_) | Kind::Flower)),
                plant.fruits.len()
            );
            let leaves = parts.iter().filter(|p| p.kind == Kind::Leaf);
            let drawn: f64 = leaves
                .map(|p| {
                    // Its rib is the last of it.
                    let rib = [5, 6, 11][fine] * [4, 5, 7][fine];
                    area_m2(&p.mesh, p.mesh.positions.len() - rib) * p.at.scale.x.powi(2)
                })
                .sum();
            let lai = drawn * PLANTS_M2;
            assert!(
                (lai / plant.lai() - 1.0).abs() < 1.0e-3,
                "{lai} against {}",
                plant.lai()
            );
        }
    }

    #[test]
    fn the_same_seed_grows_the_same_crop_and_points_lie_where_things_are() {
        let crops = [7, 7, 8].map(|seed| {
            let mut crop = Crop::new(seed, 40);
            crop.grow_to(40);
            crop
        });
        let nodes = crops.each_ref().map(|crop| crop.mean().nodes);
        assert!(nodes[0] == nodes[1] && nodes[0] != nodes[2]);
        let shot = crops[0].shoot(view(&mut Chance::new(7, 51)), [64, 36], 1, MORNING);
        let points = shot.points();
        assert!(points
            .iter()
            .filter(|p| p.class == Class::Floor)
            .all(|p| p.at.y.abs() < 0.01));
        assert!(points.iter().any(|p| p.class == Class::Leaf && p.plant > 0));
    }
}
