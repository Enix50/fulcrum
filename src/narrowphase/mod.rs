//! Narrow phase: пары кандидатов → многообразия контактов (аналог JPH Collide*).
//! Аналитические пары — fast-path, общие выпуклые пары идут через GJK/EPA.

pub mod box_box;
pub mod box_plane;
pub mod capsule_box;
pub mod capsule_capsule;
pub mod capsule_plane;
pub mod capsule_sphere;
pub mod convex_hull_plane;
pub mod convex_hull_sphere;
pub mod dispatch;
pub mod face_clip;
pub mod gjk_epa;
pub mod manifold;
pub mod sphere_box;
pub mod sphere_plane;
pub mod sphere_sphere;
pub mod shape_cast;
pub mod util;

pub use box_box::box_box_manifold;
pub use box_plane::box_plane_manifold;
pub use capsule_box::capsule_box_manifold;
pub use capsule_capsule::capsule_capsule_manifold;
pub use capsule_plane::capsule_plane_manifold;
pub use capsule_sphere::capsule_sphere_manifold;
pub use convex_hull_plane::convex_hull_plane_manifold;
pub use convex_hull_sphere::convex_hull_sphere_manifold;
pub use dispatch::{CollisionDispatch, CollideFn};
pub use gjk_epa::{convex_convex_manifold, convex_convex_swapped};
pub use manifold::{ContactManifold, ContactPoint};
pub use sphere_box::{sphere_box_manifold, sphere_box_manifold_with_margin};
pub use sphere_plane::sphere_plane_manifold;
pub use sphere_sphere::sphere_sphere_manifold;
pub use shape_cast::{
	cast_sphere_vs_body, cast_sphere_vs_box, cast_sphere_vs_plane, cast_sphere_vs_sphere,
	AnyShapeCastCollector, ClosestShapeCastCollector, ShapeCast, ShapeCastCollector,
	ShapeCastResult, ShapeCastSettings,
};
