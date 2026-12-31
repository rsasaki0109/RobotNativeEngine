//! The page's view of a match.

use rne_g1_party::Party;
use serde_json::Value;

/// Walks over packed things; gives how many there are.
fn things(packed: &[f32]) -> usize {
    let (mut at, mut count) = (0, 0);
    while at < packed.len() {
        let (corners, triangles) = (packed[at + 18] as usize, packed[at + 19] as usize);
        let indices = at + 20 + 6 * corners;
        for index in &packed[indices..indices + 3 * triangles] {
            assert!((*index as usize) < corners);
        }
        at = indices + 3 * triangles;
        count += 1;
    }
    assert_eq!(at, packed.len());
    count
}

#[test]
fn every_game_can_be_shown_and_played() {
    for name in ["snowboard", "bar", "stones", "bowling", "archery", "race"] {
        let mut party = Party::new(name, 1).expect("a game");
        let meshes: Vec<String> = serde_json::from_str(&party.meshes()).expect("names");
        assert!(meshes.len() > 20 && meshes.iter().all(|mesh| mesh.ends_with(".glb")));
        assert_eq!(party.poses().len(), 10 * meshes.len());
        assert!(things(&party.still()) > 5, "{name}");
        for _ in 0..25 {
            assert_eq!(party.play(&[]), Ok(true), "{name}");
        }
        things(&party.moving());
        let status: Value = serde_json::from_str(&party.status()).expect("status");
        assert!((status["time_s"].as_f64().expect("time") - 0.5).abs() < 1.0e-9);
        assert_eq!(status["outcome"]["end"], "playing");
    }
}

#[test]
fn a_player_steers_the_snowboard() {
    let aside = |steer: f64| {
        let mut party = Party::new("snowboard", 1).expect("a game");
        // It gathers speed first: there is nothing to steer for four seconds.
        for _ in 0..375 {
            assert_eq!(party.play(&[steer, 0.0]), Ok(true));
        }
        let status: Value = serde_json::from_str(&party.status()).expect("status");
        status["seen"]["from_middle"].as_f64().expect("place")
    };
    assert!(aside(0.6) > aside(-0.6) + 2.0);
}

#[test]
fn wrong_wishes_are_refused() {
    assert!(Party::new("chess", 0).is_err());
    let mut party = Party::new("snowboard", 0).expect("a game");
    assert!(party.play(&[1.0]).is_err());
}
