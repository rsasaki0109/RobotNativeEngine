//! The Unitree G1 is hit by balls as it walks and puts its feet elsewhere to
//! stay up. Work in progress.

mod strider;
mod walk_on;

use walk_on::{run, Throw};

fn main() {
    let throw = Throw {
        at_s: 4.44,
        toward_rad: 0.0,
        speed_m_s: 3.0,
    };
    for reacts in [false, true] {
        let (report, _) = run(3.9, &[throw], reacts, false);
        println!("puts its feet elsewhere {reacts}: {report:.3?}");
        assert_eq!(report.fell, !reacts);
    }
}
