//! Общий перечисляемый Shape (аналог JPH EShapeType + ShapeSettings).
//! Пока это enum, а не trait-object: три частных случая дешевле, чем
//! динамическая диспетчеризация; Фаза 4 заменит его на общий ConvexObject.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{BoxShape, PlaneShape, SphereShape};

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum ShapeType {
    Box = 0,
    Sphere = 1,
    Plane = 2,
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
}

impl Shape {
    #[inline]
    pub fn shape_type(&self) -> ShapeType {
        match self {
            Shape::Box(_) => ShapeType::Box,
            Shape::Sphere(_) => ShapeType::Sphere,
            Shape::Plane(_) => ShapeType::Plane,
        }
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        match self {
            Shape::Box(s) => s.local_bounds(),
            Shape::Sphere(s) => s.local_bounds(),
            Shape::Plane(s) => s.local_bounds(),
        }
    }

    #[inline]
    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        match self {
            Shape::Box(s) => s.world_bounds(position, rotation),
            Shape::Sphere(s) => s.world_bounds(position, rotation),
            Shape::Plane(s) => s.world_bounds(position, rotation),
        }
    }

    #[inline]
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        match self {
            Shape::Box(s) => s.inverse_inertia(mass),
            Shape::Sphere(s) => s.inverse_inertia(mass),
            Shape::Plane(s) => s.inverse_inertia(mass),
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

impl StableHash for Shape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.shape_type().stable_hash(h);
        match self {
            Shape::Box(s) => s.stable_hash(h),
            Shape::Sphere(s) => s.stable_hash(h),
            Shape::Plane(s) => s.stable_hash(h),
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
    }
}
