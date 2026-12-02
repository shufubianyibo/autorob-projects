//! Planning, robot geometry, and owned session state; no transport or renderer in the library.
//!
//! See `docs/DATA_CONTRACTS.md` for units, coordinates, validation, and future adapters.

pub mod collision;
pub mod fixtures;
pub mod geometry;
pub mod math3;
pub mod motion;
pub mod robot;
pub mod rrt;
pub mod sampling;
pub mod search;
pub mod world;

use std::fmt;

/// Invalid foundational data; distinct from a valid state that is in collision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputError {
    NonFinitePoint,
    InvalidBounds,
    InvalidRadius,
}

impl fmt::Display for InputError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinitePoint => "point coordinates must be finite",
            Self::InvalidBounds => "bounds need positive finite spans and a finite diagonal",
            Self::InvalidRadius => "obstacle radius must be finite and nonnegative",
        })
    }
}

impl std::error::Error for InputError {}
