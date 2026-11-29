//! Box-plane (A=box, B=plane): вершины box в отрицательной полуплоскости.
//! Одна точка на вершину; порядок точек фиксирован сортировкой raw-координат.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::{box_half, plane_shape};
use crate::prim::Fixed;
use crate::vec3::Vec3;

pub fn box_plane_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let plane = plane_shape(b)?;
    let (n, c) = plane.world_plane(b.position, b.rotation);
    let half = box_half(a);
    let axes = [
        a.rotation.rotate_vec3(Vec3::axis_x()),
        a.rotation.rotate_vec3(Vec3::axis_y()),
        a.rotation.rotate_vec3(Vec3::axis_z()),
    ];
    let signs = [Fixed::ONE, -Fixed::ONE];
    let mut points = Vec::new();
    for sx in signs {
        for sy in signs {
            for sz in signs {
                let corner = a.position
                    + axes[0] * (half.x * sx)
                    + axes[1] * (half.y * sy)
                    + axes[2] * (half.z * sz);
                let signed = corner.dot(n) + c;
                if signed < Fixed::ZERO {
                    points.push(ContactPoint::new(corner - n * signed, -signed));
                }
            }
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
    use crate::shapes::{BoxShape, PlaneShape};

    #[test]
    fn resting_box_has_four_bottom_vertices() {
        let box_body = Body::new(
            BodyId::new(0, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.5), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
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
        let m = box_plane_manifold(&box_body, &ground).unwrap();
        assert_eq!(m.normal, Vec3::new(Fixed::ZERO, -Fixed::ONE, Fixed::ZERO));
        assert_eq!(m.points.len(), 4);
        assert!(m.points.iter().all(|p| p.penetration == Fixed::from_f64(0.5)));
    }
}
