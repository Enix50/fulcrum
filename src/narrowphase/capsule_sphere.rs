//! Capsule-sphere (A=capsule, B=sphere): ближайшая точка отрезка до центра
//! сферы. Капсула = отрезок ⊕ сфера, поэтому это аналитическая пара.

use crate::body::Body;
use crate::narrowphase::capsule_capsule::{capsule_segment, degenerate_normal};
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::sphere_radius;
use crate::prim::Fixed;

pub fn capsule_sphere_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let (p, q, r) = capsule_segment(a)?;
    let rb = sphere_radius(b)?;
    let ab = q - p;
    let den = ab.dot(ab);
    let t = if den > Fixed::EPSILON {
        ((b.position - p).dot(ab) / den).clamp(Fixed::ZERO, Fixed::ONE)
    } else {
        Fixed::ZERO
    };
    let closest = p + ab * t;
    let delta = b.position - closest;
    let d2 = delta.length_squared();
    let sum = r + rb;
    if d2 >= sum * sum {
        return None;
    }
    let d = d2.sqrt();
    let normal = if d > Fixed::EPSILON {
        delta / d
    } else {
        degenerate_normal(ab)
    };
    let penetration = sum - d;
    let point = closest + normal * (r - penetration * Fixed::HALF);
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
    use crate::shapes::{CapsuleShape, SphereShape};
    use crate::vec3::Vec3;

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

    fn sphere(id: u32, x: i64, r: i64) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::from_int(x), Fixed::ZERO, Fixed::ZERO),
                mass: Fixed::ONE,
                shape: SphereShape::new(Fixed::from_int(r)).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    #[test]
    fn sphere_near_segment_end_is_handled() {
        let a = capsule(0, 0, 2, 1);
        let b = sphere(1, 1, 1);
        let m = capsule_sphere_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::ONE);
    }

    #[test]
    fn sphere_inside_capsule_gives_penetration() {
        let a = capsule(0, 0, 2, 1);
        let b = sphere(1, 0, 1);
        let m = capsule_sphere_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_y().cross(Vec3::axis_x()).normalized());
        assert_eq!(m.points[0].penetration, Fixed::from_int(2));
    }
}
