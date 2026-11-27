//! Формы коллизий (аналог JPH Collision/Shape): box, sphere, plane.
//! Общий `Shape` — перечисление трёх частных случаев; диспетчер par kinds живёт
//! в narrowphase. TODO(phase4): заменить перечисление на общий ConvexObject.

pub mod box_shape;
pub mod plane_shape;
pub mod ray_cast;
pub mod shape;
pub mod sphere_shape;

pub use box_shape::BoxShape;
pub use plane_shape::PlaneShape;
pub use ray_cast::{AnyHitCollector, ClosestHitCollector, Ray, RayCastCollector, RayCastHit};
pub use shape::{Shape, ShapeType};
pub use sphere_shape::SphereShape;
