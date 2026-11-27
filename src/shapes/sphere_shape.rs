//! SphereShape — аналог JPH SphereShape: радиус в локальном пространстве.
//! CENTROID-форма: COM совпадает с центром, поворот на форму не влияет.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::convex_shape::{radial_support, ConvexShape};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereShape {
    pub radius: Fixed,
}

impl SphereShape {
    pub fn new(radius: Fixed) -> Self {
        debug_assert!(radius >= Fixed::ZERO, "SphereShape: радиус должен быть неотрицательным");
        Self { radius }
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        AABox::from_center_half_extent(Vec3::zero(), Vec3::splat(self.radius))
    }

    /// sphere инвариантна к повороту: AABB — куб 2r вокруг центра.
    #[inline]
    pub fn world_bounds(&self, position: Vec3, _rotation: Quat) -> AABox {
        AABox::from_center_half_extent(position, Vec3::splat(self.radius))
    }

    /// Jolt `SphereWithConvex::GetSupport`: нулевое направление даёт ноль.
    #[inline]
    pub fn get_support(&self, dir: Vec3) -> Vec3 {
        radial_support(dir, self.radius)
    }

    /// Однородный шар: I = 2/5·m·r², значит I⁻¹ = 5/(2·m·r²).
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        debug_assert!(mass > Fixed::ZERO, "SphereShape: масса должна быть положительной");
        let r2 = (self.radius * self.radius).max(Fixed::EPSILON);
        Vec3::splat(Fixed::from_int(5) / (Fixed::from_int(2) * mass * r2))
    }
}

impl ConvexShape for SphereShape {
    #[inline]
    fn support(&self, dir: Vec3) -> Vec3 { self.get_support(dir) }
}

impl StableHash for SphereShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.radius.stable_hash(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounds_ignore_rotation() {
        let s = SphereShape::new(Fixed::from_int(2));
        let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(1.234));
        assert_eq!(
            s.world_bounds(Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO), q),
            AABox::from_center_half_extent(
                Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
                Vec3::splat(Fixed::from_int(2)),
            ),
        );
    }

    #[test]
    fn inverse_inertia_is_isotropic() {
        let s = SphereShape::new(Fixed::ONE);
        let inv = s.inverse_inertia(Fixed::ONE);
        assert_eq!(inv, Vec3::splat(Fixed::from_f64(2.5)));
    }
}
