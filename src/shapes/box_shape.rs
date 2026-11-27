//! BoxShape — аналог JPH BoxShape: half-extents в локальных осях.
//! Без центра смещения: COM == origin (TODO(phase5): OffsetCenterOfMassShape).

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::ConvexShape;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxShape {
    pub half_extents: Vec3,
}

impl BoxShape {
    /// Положительные half-extents проверяются в debug: отрицательные не имеют
    /// смысла и не должны тихо «отзеркаливать» форму.
    pub fn new(half_extents: Vec3) -> Self {
        debug_assert!(
            half_extents.x >= Fixed::ZERO
                && half_extents.y >= Fixed::ZERO
                && half_extents.z >= Fixed::ZERO,
            "BoxShape: half_extents должны быть неотрицательными"
        );
        Self { half_extents }
    }

    pub fn from_extent(extent: Vec3) -> Self {
        Self::new(extent * Fixed::HALF)
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        AABox::from_center_half_extent(Vec3::zero(), self.half_extents)
    }

    /// Jolt `Shape::GetSupport`: вершина, максимизирующая dot(dir, p).
    /// При нулевой компоненте выбирается положительный знак — детерминизм.
    #[inline]
    pub fn get_support(&self, dir: Vec3) -> Vec3 {
        let pick = |d: Fixed, h: Fixed| if d >= Fixed::ZERO { h } else { -h };
        Vec3::new(
            pick(dir.x, self.half_extents.x),
            pick(dir.y, self.half_extents.y),
            pick(dir.z, self.half_extents.z),
        )
    }

    /// Jolt `AABox::Transformed`: 8 углов, поворот кватернионом, затем сдвиг.
    /// Это то, чего не хватало Фазе 1 — повёрнутый box больше не «выходит» за
    /// неповёрнутый AABB.
    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        let mut out = AABox::big_invalid();
        let signs = [Fixed::ONE, -Fixed::ONE];
        for sx in signs {
            for sy in signs {
                for sz in signs {
                    let local = Vec3::new(
                        self.half_extents.x * sx,
                        self.half_extents.y * sy,
                        self.half_extents.z * sz,
                    );
                    out.expand_to_include_point(rotation.rotate_vec3(local) + position);
                }
            }
        }
        out
    }

    /// Обратная инерция однородного параллелепипеда:
    /// I_x = m/3·(hy² + hz²) и т.д. (полная сторона = 2h).
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        debug_assert!(mass > Fixed::ZERO, "BoxShape: масса должна быть положительной");
        let h = self.half_extents;
        let three = Fixed::from_int(3);
        let sum = |a: Fixed, b: Fixed| (a * a + b * b).max(Fixed::EPSILON);
        Vec3::new(
            three / (mass * sum(h.y, h.z)),
            three / (mass * sum(h.x, h.z)),
            three / (mass * sum(h.x, h.y)),
        )
    }
}

impl ConvexShape for BoxShape {
    #[inline]
    fn support(&self, dir: Vec3) -> Vec3 { self.get_support(dir) }
}

impl StableHash for BoxShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.half_extents.stable_hash(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn support_picks_extreme_corner() {
        let s = BoxShape::new(Vec3::new(Fixed::ONE, Fixed::from_int(2), Fixed::from_int(3)));
        let p = s.get_support(Vec3::new(-Fixed::ONE, Fixed::ONE, Fixed::ZERO));
        assert_eq!(p, Vec3::new(-Fixed::ONE, Fixed::from_int(2), Fixed::from_int(3)));
    }

    #[test]
    fn world_bounds_follow_rotation() {
        let s = BoxShape::new(Vec3::splat(Fixed::ONE));
        let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(core::f64::consts::FRAC_PI_4));
        let b = s.world_bounds(Vec3::zero(), q);
        let expected = core::f64::consts::FRAC_PI_4.cos() + core::f64::consts::FRAC_PI_4.sin();
        assert!((b.max.x.to_f64() - expected).abs() < 1e-3, "max.x = {}", b.max.x.to_f64());
        assert!((b.min.x.to_f64() + expected).abs() < 1e-3, "min.x = {}", b.min.x.to_f64());
    }

    #[test]
    fn local_bounds_match_half_extents() {
        let s = BoxShape::new(Vec3::new(Fixed::ONE, Fixed::from_int(2), Fixed::from_int(3)));
        let b = s.local_bounds();
        assert_eq!(b.extent(), Vec3::new(Fixed::from_int(2), Fixed::from_int(4), Fixed::from_int(6)));
    }
}
