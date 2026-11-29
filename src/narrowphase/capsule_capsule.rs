//! Capsule-capsule: капсула = отрезок ⊕ сфера, поэтому ближайшие точки двух
//! поверхностей находятся за O(1) через ближайшие точки двух отрезков.
//! GJK/EPA остаётся об путём для пар, у которых нет такой формулы.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::prim::Fixed;
use crate::shapes::Shape;
use crate::vec3::Vec3;

/// Порог вырождения отрезка/параллельности в ulp.
const SEG_EPS: Fixed = Fixed::from_raw(4);

#[inline]
pub(crate) fn capsule_segment(body: &Body) -> Option<(Vec3, Vec3, Fixed)> {
    let Shape::Capsule(c) = body.shape else { return None };
    let axis = body.rotation.rotate_vec3(Vec3::axis_y()) * c.half_height;
    Some((body.position - axis, body.position + axis, c.radius))
}

#[inline]
fn clamp01(t: Fixed) -> Fixed {
    t.clamp(Fixed::ZERO, Fixed::ONE)
}

/// Нормаль для вырожденного случая: отрезки совпадают или пересекаются.
/// Берём направление, перпендикулярное оси первой капсулы, детерминированно.
pub(crate) fn degenerate_normal(axis: Vec3) -> Vec3 {
    let cross = if axis.x.abs() <= axis.y.abs() && axis.x.abs() <= axis.z.abs() {
        axis.cross(Vec3::axis_x())
    } else if axis.y.abs() <= axis.z.abs() {
        axis.cross(Vec3::axis_y())
    } else {
        axis.cross(Vec3::axis_z())
    };
    if cross.length_squared() > SEG_EPS {
        cross.normalized()
    } else {
        Vec3::axis_x()
    }
}

/// Ближайшие точки на двух отрезках (Ericson, Real-Time Collision Detection).
/// Возвращает параметры s и t на [0, 1].
fn closest_segments(p1: Vec3, d1: Vec3, p2: Vec3, d2: Vec3) -> (Fixed, Fixed) {
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let r = p1 - p2;
    let f = d2.dot(r);
    if a <= SEG_EPS && e <= SEG_EPS {
        return (Fixed::ZERO, Fixed::ZERO);
    }
    if a <= SEG_EPS {
        return (Fixed::ZERO, clamp01(f / e));
    }
    let c = d1.dot(r);
    if e <= SEG_EPS {
        return (clamp01(-c / a), Fixed::ZERO);
    }
    let b = d1.dot(d2);
    let denom = a * e - b * b;
    let mut s = if denom > SEG_EPS {
        clamp01((b * f - c * e) / denom)
    } else {
        Fixed::ZERO
    };
    let mut t = (b * s + f) / e;
    if t < Fixed::ZERO {
        t = Fixed::ZERO;
        s = clamp01(-c / a);
    } else if t > Fixed::ONE {
        t = Fixed::ONE;
        s = clamp01((b - c) / a);
    }
    (s, t)
}

pub fn capsule_capsule_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let (p1, q1, r1) = capsule_segment(a)?;
    let (p2, q2, r2) = capsule_segment(b)?;
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let (s, t) = closest_segments(p1, d1, p2, d2);
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    let delta = c2 - c1;
    let d2dist = delta.length_squared();
    let sum = r1 + r2;
    if d2dist >= sum * sum {
        return None;
    }
    let d = d2dist.sqrt();
    let normal = if d > Fixed::EPSILON {
        delta / d
    } else {
        degenerate_normal(d1)
    };
    let penetration = sum - d;
    let point = c1 + normal * (r1 - penetration * Fixed::HALF);
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        normal,
        points: vec![ContactPoint::new(point, penetration)],
    })
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::shapes::CapsuleShape;

    fn capsule(id: u32, x: i64, h: i64, r: i64) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::from_int(x), Fixed::ZERO, Fixed::ZERO),
                mass: Fixed::ONE,
                shape: CapsuleShape::new(Fixed::from_int(h), Fixed::from_int(r)).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    #[test]
    fn analytic_penetration_and_normal() {
        let a = capsule(0, 0, 1, 1);
        let b = capsule(1, 1, 1, 1);
        let m = capsule_capsule_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::from_int(1));
        assert!(capsule_capsule_manifold(&a, &capsule(1, 3, 1, 1)).is_none());
    }

    #[test]
    fn parallel_capsules_use_segment_distance() {
        let a = capsule(0, 0, 2, 1);
        let b = capsule(1, 1, 2, 1);
        let m = capsule_capsule_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::from_int(1));
    }

    #[test]
    fn coincident_capsules_are_deterministic() {
        let a = capsule(0, 0, 1, 1);
        let b = capsule(1, 0, 1, 1);
        let m = capsule_capsule_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_y().cross(Vec3::axis_x()).normalized());
        assert_eq!(m.points[0].penetration, Fixed::from_int(2));
    }
}
