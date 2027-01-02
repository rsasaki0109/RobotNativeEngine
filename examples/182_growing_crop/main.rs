//! test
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
use rne_math::Vec3;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let t = std::time::Instant::now();
    let mut crop = scene::Crop::new(7, 120);
    for d in a[2..].iter().map(|d| d.parse::<usize>().unwrap()) {
        crop.grow_to(d);
        println!("{:?} {:?}", crop.mean(), t.elapsed());
        let view = scene::looking(Vec3::new(0.0, 1.75, 0.9), Vec3::new(0.25, 1.65, -3.0));
        let things = crop.things(view.translation).len();
        let shot = crop.shoot(view, [640, 360], 8, (0.36, 0.0));
        println!("{things} things {:?}", t.elapsed());
        let px: Vec<u8> = shot.output.color.rgba8.clone();
        let f = std::fs::File::create(format!("{}-{d:03}.png", a[1])).unwrap();
        let mut e = png::Encoder::new(f, 640, 360);
        e.set_color(png::ColorType::Rgba);
        e.write_header().unwrap().write_image_data(&px).unwrap();
    }
}
