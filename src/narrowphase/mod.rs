//! Narrow phase: пары кандидатов → многообразия контактов (аналог JPH Collide*).
//! Пока аналитический box-box; TODO(phase4): GJK/EPA для общих выпуклых форм.

pub mod box_box;
pub mod manifold;

pub use box_box::box_box_manifold;
pub use manifold::{ContactManifold, ContactPoint};
