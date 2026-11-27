//! Narrow phase: пары кандидатов → многообразия контактов (аналог JPH Collide*).
//! Три частных pairwise-модуля + диспетчер; TODO(phase4): GJK/EPA для общих
//! выпуклых форм вместо таблицы частных случаев.

pub mod box_box;
pub mod box_plane;
pub mod dispatch;
pub mod manifold;
pub mod sphere_box;
pub mod sphere_plane;
pub mod sphere_sphere;
pub mod util;

pub use box_box::box_box_manifold;
pub use box_plane::box_plane_manifold;
pub use dispatch::{CollisionDispatch, CollideFn};
pub use manifold::{ContactManifold, ContactPoint};
pub use sphere_box::sphere_box_manifold;
pub use sphere_plane::sphere_plane_manifold;
pub use sphere_sphere::sphere_sphere_manifold;
