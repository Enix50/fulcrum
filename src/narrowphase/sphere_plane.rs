//! Sphere-plane (A=sphere, B=plane): подпись плоскости и одна точка на ней.
//! Нормаль от сферы к плоскости = −normal плоскости (SOLID в отрицательной стороне).

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::{plane_shape, sphere_radius};

pub fn sphere_plane_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let r = sphere_radius(a)?;
    let plane = plane_shape(b)?;
    let (n, c) = plane.world_plane(b.position, b.rotation);
    let signed = a.position.dot(n) + c;
    if signed >= r {
        return None;
    }
    let penetration = r - signed;
    let point = a.position - n * signed;
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        normal: -n,
        points: vec![ContactPoint::new(point, penetration)],
    })
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::prim::Fixed;
    use crate::quat::Quat;
    use crate::shapes::{PlaneShape, SphereShape};
    use crate::vec3::Vec3;

    #[test]
    fn sphere_above_ground_pushes_down() {
        let sphere = Body::new(
            BodyId::new(0, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.5), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: SphereShape::new(Fixed::ONE).into(),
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
                rotation: Quat::identity(),
                shape: PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
                position: Vec3::zero(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                mass: Fixed::ONE,
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        );
        let m = sphere_plane_manifold(&sphere, &ground).unwrap();
        assert_eq!(m.normal, Vec3::new(Fixed::ZERO, -Fixed::ONE, Fixed::ZERO));
        assert_eq!(m.points[0].penetration, Fixed::from_f64(0.5));
        assert_eq!(m.points[0].position, Vec3::zero());
    }
}
