//! PlaneShape — аналог JPH PlaneShape: полупространство `dot(n, p) + c <= 0`.
//! Отрицательная полуплоскость сплошная; нормаль смотрит наружу.
//! Как в Jolt, форма GetLocalBounds ограничена `half_extent` (по умолчанию 1000 м)
//! — бесконечность в broad-phase неотразима и не нужна.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneShape {
    /// Единичная нормаль, направленная в пустую полуплоскость.
    pub normal: Vec3,
    /// Константа плоскости: dot(normal, p) + constant == 0 на поверхности.
    pub constant: Fixed,
    /// Половина размера AABB вдоль касательных осей и вглубь тела.
    pub half_extent: Fixed,
}

impl PlaneShape {
    pub const DEFAULT_HALF_EXTENT_RAW: i64 = 1000 * (1i64 << 16);

    pub fn new(normal: Vec3, constant: Fixed, half_extent: Fixed) -> Self {
        debug_assert!(
            (normal.length_squared() - Fixed::ONE).abs() <= Fixed::from_int(4),
            "PlaneShape: normal должна быть единичной"
        );
        debug_assert!(half_extent > Fixed::ZERO, "PlaneShape: half_extent должен быть положительным");
        Self { normal, constant, half_extent }
    }

    /// Плоскость через `point` с нормалью `normal`.
    pub fn from_point_and_normal(point: Vec3, normal: Vec3, half_extent: Fixed) -> Self {
        Self::new(normal, -point.dot(normal), half_extent)
    }

    pub fn ground(height: Fixed, half_extent: Fixed) -> Self {
        Self::from_point_and_normal(
            Vec3::new(Fixed::ZERO, height, Fixed::ZERO),
            Vec3::axis_y(),
            half_extent,
        )
    }

    #[inline]
    pub fn signed_distance(&self, point: Vec3) -> Fixed {
        point.dot(self.normal) + self.constant
    }

    /// Мировой вид плоскости после transform тела: n' = R·n, c' = c − pos·n'.
    #[inline]
    pub fn world_plane(&self, position: Vec3, rotation: Quat) -> (Vec3, Fixed) {
        let n = rotation.rotate_vec3(self.normal);
        (n, self.constant - position.dot(n))
    }

    pub fn local_bounds(&self) -> AABox {
        Self::bounds(self.normal, self.constant, self.half_extent)
    }

    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        let (n, c) = self.world_plane(position, rotation);
        Self::bounds(n, c, self.half_extent)
    }

    /// Ограниченный AABB: касательные оси ±half_extent, вдоль нормали — от
    /// плоскости на `half_extent` вглубь сплошной половины.
    fn bounds(normal: Vec3, constant: Fixed, half_extent: Fixed) -> AABox {
        let seed = if normal.x.abs() <= normal.y.abs() && normal.x.abs() <= normal.z.abs() {
            Vec3::axis_x()
        } else if normal.y.abs() <= normal.z.abs() {
            Vec3::axis_y()
        } else {
            Vec3::axis_z()
        };
        let u = normal.cross(seed).normalized();
        let v = normal.cross(u).normalized();
        let on_plane = normal * -constant;
        let signs = [Fixed::ONE, -Fixed::ONE];
        let depths = [Fixed::ZERO, half_extent];
        let mut out = AABox::big_invalid();
        for su in signs {
            for sv in signs {
                for depth in depths {
                    out.expand_to_include_point(
                        on_plane + u * (su * half_extent) + v * (sv * half_extent) - normal * depth,
                    );
                }
            }
        }
        out
    }

    /// У plane нет инерции: JPH запрещает dynamic plane (MustBeStatic).
    pub fn inverse_inertia(&self, _mass: Fixed) -> Vec3 {
        Vec3::zero()
    }
}

impl StableHash for PlaneShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.normal.stable_hash(h);
        self.constant.stable_hash(h);
        self.half_extent.stable_hash(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_is_solid_below_and_bounds_face_down() {
        let p = PlaneShape::ground(Fixed::from_int(2), Fixed::from_int(100));
        assert_eq!(p.signed_distance(Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO)), Fixed::ZERO);
        assert!(p.signed_distance(Vec3::new(Fixed::ZERO, Fixed::from_int(1), Fixed::ZERO)) < Fixed::ZERO);
        let b = p.local_bounds();
        assert_eq!(b.max.y, Fixed::from_int(2));
        assert_eq!(b.min.y, Fixed::from_int(-98));
        assert_eq!(b.max.x, Fixed::from_int(100));
    }

    #[test]
    fn world_plane_follows_body_transform() {
        let p = PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100));
        let (n, c) = p.world_plane(Vec3::new(Fixed::ZERO, Fixed::from_int(3), Fixed::ZERO), Quat::identity());
        assert_eq!(n, Vec3::axis_y());
        assert_eq!(c, Fixed::from_int(-3));
    }
}
