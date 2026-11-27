//! CapsuleShape — аналог JPH CapsuleShape: отрезок вдоль локальной оси Y
//! полувысоты `half_height` плюс радиус `radius`. COM в центре отрезка.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::convex_shape::{radial_support, ConvexShape};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CapsuleShape {
    pub half_height: Fixed,
    pub radius: Fixed,
}

impl CapsuleShape {
    pub fn new(half_height: Fixed, radius: Fixed) -> Self {
        debug_assert!(half_height >= Fixed::ZERO, "CapsuleShape: half_height должен быть неотрицательным");
        debug_assert!(radius >= Fixed::ZERO, "CapsuleShape: радиус должен быть неотрицательным");
        Self { half_height, radius }
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        AABox::from_center_half_extent(
            Vec3::zero(),
            Vec3::new(self.radius, self.half_height + self.radius, self.radius),
        )
    }

    /// AABB повёрнутого отрезка +/- радиус: не поворот локального AABB,
    /// иначе диагональные повороты дают избыточный объём.
    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        let axis = rotation.rotate_vec3(Vec3::axis_y()) * self.half_height;
        let mut out = AABox::big_invalid();
        out.expand_to_include_point(position - axis);
        out.expand_to_include_point(position + axis);
        out.expanded(Vec3::splat(self.radius))
    }

    /// Jolt `CapsuleShape::GetMassProperties` (`CapsuleShape.cpp:215`):
    /// цилиндр высоты 2h плюс две полусферы. Массы выражены как доли от
    /// заданной полной массы: m_c = M·3h/(3h+2r), m_h = M·r/(3h+2r).
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        debug_assert!(mass > Fixed::ZERO, "CapsuleShape: масса должна быть положительной");
        let h = self.half_height;
        let r = self.radius;
        let den = (Fixed::from_int(3) * h + Fixed::from_int(2) * r).max(Fixed::EPSILON);
        let mc = mass * (Fixed::from_int(3) * h) / den;
        let mh = mass * r / den;
        let r2 = r * r;
        let height = Fixed::from_int(2) * h;
        let height2 = height * height;
        let mut iy = r2 * mc * Fixed::HALF;
        let mut ixz = iy * Fixed::HALF + mc * height2 / Fixed::from_int(12);
        let temp = mh * Fixed::from_int(4) * r2 / Fixed::from_int(5);
        iy += temp;
        ixz += temp + mh * (height2 * Fixed::HALF + Fixed::from_f64(0.75) * height * r);
        Vec3::new(
            Fixed::ONE / ixz.max(Fixed::EPSILON),
            Fixed::ONE / iy.max(Fixed::EPSILON),
            Fixed::ONE / ixz.max(Fixed::EPSILON),
        )
    }
}

impl ConvexShape for CapsuleShape {
    /// Jolt `CapsuleWithConvex::GetSupport`: `dir.y > 0` — верхний конец,
    /// иначе нижний; при нулевой длине радиусный сдвиг равен нулю.
    #[inline]
    fn support(&self, dir: Vec3) -> Vec3 {
        let endpoint = if dir.y > Fixed::ZERO {
            Vec3::axis_y() * self.half_height
        } else {
            -Vec3::axis_y() * self.half_height
        };
        endpoint + radial_support(dir, self.radius)
    }
}

impl StableHash for CapsuleShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.half_height.stable_hash(h);
        self.radius.stable_hash(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn support_picks_correct_endpoint() {
        let c = CapsuleShape::new(Fixed::from_int(2), Fixed::ONE);
        assert_eq!(c.support(Vec3::axis_y()), Vec3::new(Fixed::ZERO, Fixed::from_int(3), Fixed::ZERO));
        assert_eq!(c.support(-Vec3::axis_y()), Vec3::new(Fixed::ZERO, Fixed::from_int(-3), Fixed::ZERO));
        // dir.y == 0 — нижний конец, как в Jolt.
        assert_eq!(c.support(Vec3::axis_x()).y, Fixed::from_int(-2));
    }

    #[test]
    fn zero_direction_is_deterministic() {
        let c = CapsuleShape::new(Fixed::from_int(2), Fixed::ONE);
        assert_eq!(c.support(Vec3::zero()), Vec3::new(Fixed::ZERO, Fixed::from_int(-2), Fixed::ZERO));
    }

    #[test]
    fn zero_half_height_matches_sphere_inertia() {
        let c = CapsuleShape::new(Fixed::ZERO, Fixed::ONE);
        let sphere = crate::shapes::SphereShape::new(Fixed::ONE);
        let tol = Fixed::from_raw(4); // округление деления 4/5 в Q48.16
        for axis in 0..3 {
            let delta = (c.inverse_inertia(Fixed::ONE).get(axis)
                - sphere.inverse_inertia(Fixed::ONE).get(axis)).abs();
            assert!(delta <= tol, "axis {axis}: delta = {}", delta.to_f64());
        }
    }

    #[test]
    fn bounds_cover_rotated_segment() {
        let c = CapsuleShape::new(Fixed::from_int(2), Fixed::ONE);
        let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(core::f64::consts::FRAC_PI_2));
        let b = c.world_bounds(Vec3::zero(), q);
        assert!((b.max.x.to_f64() - 3.0).abs() < 1e-3, "max.x = {}", b.max.x.to_f64());
        assert!((b.max.y.to_f64() - 1.0).abs() < 1e-3, "max.y = {}", b.max.y.to_f64());
    }
}
