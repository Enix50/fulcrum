//! Sphere-sphere: аналитика, одно контактное многообразие.
//! Нормаль всегда от A к B; вырожденные совпадающие центры дают ось X.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::sphere_radius;
use crate::prim::Fixed;
use crate::vec3::Vec3;

pub fn sphere_sphere_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let ra = sphere_radius(a)?;
    let rb = sphere_radius(b)?;
    let delta = b.position - a.position;
    let sum = ra + rb;
    let d2 = delta.length_squared();
    if d2 >= sum * sum {
        return None;
    }
    let d = d2.sqrt();
    let normal = if d > Fixed::EPSILON { delta / d } else { Vec3::axis_x() };
    let penetration = sum - d;
    let point = a.position + normal * (ra - penetration * Fixed::HALF);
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
    use crate::shapes::SphereShape;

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
    fn analytic_penetration_and_normal() {
        let a = sphere(0, 0, 2);
        let b = sphere(1, 3, 2);
        let m = sphere_sphere_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_x());
        assert_eq!(m.points.len(), 1);
        assert_eq!(m.points[0].penetration, Fixed::from_int(1));
        assert!(sphere_sphere_manifold(&a, &sphere(1, 5, 2)).is_none());
    }

    #[test]
    fn coincident_centers_are_deterministic() {
        let a = sphere(0, 0, 1);
        let b = sphere(1, 0, 1);
        let m = sphere_sphere_manifold(&a, &b).unwrap();
        assert_eq!(m.normal, Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::from_int(2));
    }
}
