//! Capsule-plane (A=capsule, B=plane): два конца отрезка против полуплоскости.
//! Плоскость неограниченна и в GJK/EPA не участвует — аналитический fast-path.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::plane_shape;
use crate::prim::Fixed;
use crate::shapes::Shape;
use crate::vec3::Vec3;

pub fn capsule_plane_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let Shape::Capsule(capsule) = a.shape else { return None };
    let plane = plane_shape(b)?;
    let (n, c) = plane.world_plane(b.position, b.rotation);
    let axis = a.rotation.rotate_vec3(Vec3::axis_y()) * capsule.half_height;
    let mut points = Vec::with_capacity(2);
    for sign in [Fixed::ONE, -Fixed::ONE] {
        let endpoint = a.position + axis * sign;
        let signed = endpoint.dot(n) + c;
        if signed < capsule.radius {
            let point = endpoint - n * signed;
            points.push(ContactPoint::new(point, capsule.radius - signed));
        }
    }
    if points.is_empty() {
        return None;
    }
    points.sort_by_key(|p| (p.position.x.raw(), p.position.y.raw(), p.position.z.raw()));
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        normal: -n,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        points,
    })
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::shapes::{CapsuleShape, PlaneShape};

    #[test]
    fn vertical_capsule_rests_on_one_endpoint() {
        let capsule = Body::new(
            BodyId::new(0, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(1.4), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: CapsuleShape::new(Fixed::ONE, Fixed::HALF).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        );
        let ground = Body::new(
            BodyId::new(1, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Static,
                shape: PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
                position: Vec3::zero(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                mass: Fixed::ONE,
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        );
        let m = capsule_plane_manifold(&capsule, &ground).unwrap();
        assert_eq!(m.normal, -Vec3::axis_y());
        assert_eq!(m.points.len(), 1);
        assert_eq!(m.points[0].position, Vec3::zero());
        assert!((m.points[0].penetration.to_f64() - 0.1).abs() < 1e-3);
    }
}
