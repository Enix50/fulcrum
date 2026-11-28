//! Формы коллизий (аналог JPH Collision/Shape): box, sphere, plane, capsule,
//! convex hull.
//! `ConvexShape` даёт общий support-канал для GJK/EPA; дискретные пары
//! остаются fast-path в narrowphase.

pub mod box_shape;
pub mod capsule_shape;
pub mod convex_hull_shape;
pub mod convex_shape;
pub mod plane_shape;
pub mod ray_cast;
pub mod shape;
pub mod sphere_shape;
pub mod static_compound_shape;

pub use box_shape::BoxShape;
pub use capsule_shape::CapsuleShape;
pub use convex_hull_shape::{ConvexHullShape, HullFace, MAX_HULL_FACES, MAX_HULL_POINTS};
pub use convex_shape::ConvexShape;
pub use plane_shape::PlaneShape;
pub use ray_cast::{AnyHitCollector, ClosestHitCollector, Ray, RayCastCollector, RayCastHit};
pub use shape::{Shape, ShapeType};
pub use sphere_shape::SphereShape;
pub use static_compound_shape::{
    CompoundChild, StaticCompoundShape, StaticCompoundStore, SubShapeId, MAX_COMPOUND_CHILDREN,
};
