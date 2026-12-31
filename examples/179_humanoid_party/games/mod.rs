//! The games.

pub mod archery;
pub mod bar;
pub mod bowling;
pub mod race;
pub mod snowboard;
pub mod stones;

use crate::play::Layout;

/// Every game: its name and how it is laid out.
pub const GAMES: [(&str, Layout); 6] = [
    ("snowboard", snowboard::layout),
    ("bar", bar::layout),
    ("stones", stones::layout),
    ("bowling", bowling::layout),
    ("archery", archery::layout),
    ("race", race::layout),
];

/// A game by its name.
pub fn layout(name: &str) -> Option<Layout> {
    GAMES
        .iter()
        .find(|(known, _)| *known == name)
        .map(|(_, layout)| *layout)
}
