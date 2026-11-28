//! Общий перечисляемый Shape (аналог JPH EShapeType + ShapeSettings).
//! Enum вместо trait-object: типы форм фиксированы, а `Copy`-семантика нужна
//! `Body` и `StableHash`. Фаза 4 добавляет общий support-канал через
//! `ConvexShape`, не убивая аналитические fast-path.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{
    BoxShape, CapsuleShape, ConvexHullShape, ConvexShape, PlaneShape, SphereShape,
    StaticCompoundShape,
};

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ShapeType {
    Box = 0,
    Sphere = 1,
    Plane = 2,
    // Новые типы только в конец: дискриминант участвует в StableHash.
    Capsule = 3,
    ConvexHull = 4,
    StaticCompound = 5,
}

impl StableHash for ShapeType {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        (*self as u64).stable_hash(h);
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Box(BoxShape),
    Sphere(SphereShape),
    Plane(PlaneShape),
    Capsule(CapsuleShape),
    ConvexHull(ConvexHullShape),
    StaticCompound(StaticCompoundShape),
}

impl Shape {
    #[inline]
    pub fn shape_type(&self) -> ShapeType {
        match self {
            Shape::Box(_) => ShapeType::Box,
            Shape::Sphere(_) => ShapeType::Sphere,
            Shape::Plane(_) => ShapeType::Plane,
            Shape::Capsule(_) => ShapeType::Capsule,
            Shape::ConvexHull(_) => ShapeType::ConvexHull,
            Shape::StaticCompound(_) => ShapeType::StaticCompound,
        }
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        match self {
            Shape::Box(s) => s.local_bounds(),
            Shape::Sphere(s) => s.local_bounds(),
            Shape::Plane(s) => s.local_bounds(),
            Shape::Capsule(s) => s.local_bounds(),
            Shape::ConvexHull(s) => s.local_bounds(),
            Shape::StaticCompound(s) => s.local_bounds(),
        }
    }

    #[inline]
    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        match self {
            Shape::Box(s) => s.world_bounds(position, rotation),
            Shape::Sphere(s) => s.world_bounds(position, rotation),
            Shape::Plane(s) => s.world_bounds(position, rotation),
            Shape::Capsule(s) => s.world_bounds(position, rotation),
            Shape::ConvexHull(s) => s.world_bounds(position, rotation),
            Shape::StaticCompound(s) => s.world_bounds(position, rotation),
        }
    }

    #[inline]
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        match self {
            Shape::Box(s) => s.inverse_inertia(mass),
            Shape::Sphere(s) => s.inverse_inertia(mass),
            Shape::Plane(s) => s.inverse_inertia(mass),
            Shape::Capsule(s) => s.inverse_inertia(mass),
            Shape::ConvexHull(s) => s.inverse_inertia(mass),
            Shape::StaticCompound(s) => s.inverse_inertia(mass),
        }
    }

    /// Support в локальных координатах. Плоскость не ограниченная выпуклая
    /// форма — для неё канала нет, collide остаётся аналитическим.
    #[inline]
    pub fn convex_support(&self, dir: Vec3) -> Option<Vec3> {
        match self {
            Shape::Box(s) => Some(s.support(dir)),
            Shape::Sphere(s) => Some(s.support(dir)),
            Shape::Capsule(s) => Some(s.support(dir)),
            Shape::ConvexHull(s) => Some(s.support(dir)),
            Shape::Plane(_) | Shape::StaticCompound(_) => None,
        }
    }
}

impl From<BoxShape> for Shape {
    fn from(s: BoxShape) -> Self { Shape::Box(s) }
}
impl From<SphereShape> for Shape {
    fn from(s: SphereShape) -> Self { Shape::Sphere(s) }
}
impl From<PlaneShape> for Shape {
    fn from(s: PlaneShape) -> Self { Shape::Plane(s) }
}
impl From<CapsuleShape> for Shape {
    fn from(s: CapsuleShape) -> Self { Shape::Capsule(s) }
}
impl From<ConvexHullShape> for Shape {
    fn from(s: ConvexHullShape) -> Self { Shape::ConvexHull(s) }
}
impl From<StaticCompoundShape> for Shape {
    fn from(s: StaticCompoundShape) -> Self { Shape::StaticCompound(s) }
}

impl StableHash for Shape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.shape_type().stable_hash(h);
        match self {
            Shape::Box(s) => s.stable_hash(h),
            Shape::Sphere(s) => s.stable_hash(h),
            Shape::Plane(s) => s.stable_hash(h),
            Shape::Capsule(s) => s.stable_hash(h),
            Shape::ConvexHull(s) => s.stable_hash(h),
            Shape::StaticCompound(s) => s.stable_hash(h),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discriminant_is_stable() {
        assert_eq!(ShapeType::Box as u64, 0);
        assert_eq!(ShapeType::Sphere as u64, 1);
        assert_eq!(ShapeType::Plane as u64, 2);
        assert_eq!(ShapeType::Capsule as u64, 3);
        assert_eq!(ShapeType::ConvexHull as u64, 4);
        assert_eq!(ShapeType::StaticCompound as u64, 5);
    }
}
