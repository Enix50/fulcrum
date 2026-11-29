//! ConvexHull-plane (A=hull, B=plane): точки оболочки в отрицательной
//! полуплоскости. Плоскость не участвует в GJK/EPA — аналитический fast-path,
//! тот же контракт, что у box-plane.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::plane_shape;
use crate::prim::Fixed;
use crate::shapes::Shape;

pub fn convex_hull_plane_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let Shape::ConvexHull(hull) = a.shape else { return None };
    let plane = plane_shape(b)?;
    let (n, c) = plane.world_plane(b.position, b.rotation);
    let mut points = Vec::new();
    for p in hull.points() {
        let corner = a.rotation.rotate_vec3(*p) + a.position;
        let signed = corner.dot(n) + c;
        if signed < Fixed::ZERO {
            points.push(ContactPoint::new(corner - n * signed, -signed));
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
    use crate::shapes::{ConvexHullShape, PlaneShape};
    use crate::vec3::Vec3;

    #[test]
    fn resting_hull_has_four_bottom_vertices() {
        let one = Fixed::ONE;
        let hull = ConvexHullShape::new(&[
            Vec3::new(-one, -one, -one), Vec3::new(one, -one, -one),
            Vec3::new(one, one, -one), Vec3::new(-one, one, -one),
            Vec3::new(-one, -one, one), Vec3::new(one, -one, one),
            Vec3::new(one, one, one), Vec3::new(-one, one, one),
        ]);
        let body = Body::new(
            BodyId::new(0, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.5), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: hull.into(),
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
        let m = convex_hull_plane_manifold(&body, &ground).unwrap();
        assert_eq!(m.normal, -Vec3::axis_y());
        assert_eq!(m.points.len(), 4);
        assert!(m.points.iter().all(|p| p.penetration == Fixed::from_f64(0.5)));
    }
}
