//! Формы коллизий (аналог JPH Collision/Shape). Пока только box — первый
//! частный случай, из которого вырастут общие `Shape`/`CollideShape`.
//!
//! TODO(phase4): `Shape` как trait-object с `get_support`, `get_local_bounds`,
//! `get_world_bounds`, `get_mass_properties` — когда появится вторая форма.

pub mod box_shape;

pub use box_shape::BoxShape;
