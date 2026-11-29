//! Sphere-box (A=sphere, B=box): ближайшая точка на ориентированном box.
//! Не копируем клиппинг из box-box: сфера даёт ровно одну точку контакта.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::{box_half, sphere_radius};
use crate::prim::Fixed;
use crate::vec3::Vec3;

#[inline]
fn clamp(v: Fixed, h: Fixed) -> Fixed {
    v.clamp(-h, h)
}

#[inline]
fn sign(v: Fixed) -> Fixed {
    if v >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE }
}

pub fn sphere_box_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    sphere_box_manifold_with_margin(a, b, Fixed::ZERO)
}

/// Вариант для speculative contacts: early-out расширяется на `max_separation`,
/// а отрицательная `penetration` означает зазор до поверхности.
pub fn sphere_box_manifold_with_margin(
    a: &Body,
    b: &Body,
    max_separation: Fixed,
) -> Option<ContactManifold> {
    let r = sphere_radius(a)?;
    let separation_limit = r + max_separation;
    let half = box_half(b);
    // В локальные оси box: COM формы совпадает с origin тела.
    let local = b.rotation.conjugate().rotate_vec3(a.position - b.position);
    let closest = Vec3::new(clamp(local.x, half.x), clamp(local.y, half.y), clamp(local.z, half.z));
    let delta = local - closest;
    let d2 = delta.length_squared();
    if d2 > separation_limit * separation_limit {
        return None;
    }

    let (normal_local, penetration, point_local) = if d2 > Fixed::EPSILON {
        let d = d2.sqrt();
        (-delta / d, r - d, closest)
    } else {
        // Центр сферы внутри box: выходим через ближайшую грань. tie-break x,y,z.
        let dist = [
            half.x - local.x.abs(),
            half.y - local.y.abs(),
            half.z - local.z.abs(),
        ];
        let axis = if dist[0] <= dist[1] && dist[0] <= dist[2] {
            0
        } else if dist[1] <= dist[2] {
            1
        } else {
            2
        };
        let out = match axis {
            0 => Vec3::new(sign(local.x), Fixed::ZERO, Fixed::ZERO),
            1 => Vec3::new(Fixed::ZERO, sign(local.y), Fixed::ZERO),
            _ => Vec3::new(Fixed::ZERO, Fixed::ZERO, sign(local.z)),
        };
        (-out, r + dist[axis], local + out * dist[axis])
    };

    Some(ContactManifold {
        a: a.id,
        b: b.id,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        normal: b.rotation.rotate_vec3(normal_local),
        points: vec![ContactPoint::new(
            b.position + b.rotation.rotate_vec3(point_local),
            penetration,
        )],
    })
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::shapes::{BoxShape, SphereShape};

    fn body(id: u32, pos: Vec3, shape: crate::shapes::Shape) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: pos,
                mass: Fixed::ONE,
                shape: shape,
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    #[test]
    fn outside_uses_closest_face_point() {
        let sphere = body(0, Vec3::new(Fixed::ZERO, Fixed::from_f64(1.5), Fixed::ZERO), SphereShape::new(Fixed::ONE).into());
        let box_body = body(1, Vec3::zero(), BoxShape::new(Vec3::splat(Fixed::ONE)).into());
        let m = sphere_box_manifold(&sphere, &box_body).unwrap();
        assert_eq!(m.normal, Vec3::new(Fixed::ZERO, -Fixed::ONE, Fixed::ZERO));
        assert_eq!(m.points[0].penetration, Fixed::from_f64(0.5));
        assert_eq!(m.points[0].position, Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO));
    }

    #[test]
    fn inside_exits_through_nearest_face() {
        let sphere = body(0, Vec3::zero(), SphereShape::new(Fixed::ONE).into());
        let box_body = body(
            1,
            Vec3::zero(),
            BoxShape::new(Vec3::new(Fixed::from_int(2), Fixed::from_int(3), Fixed::from_int(4))).into(),
        );
        let m = sphere_box_manifold(&sphere, &box_body).unwrap();
        assert_eq!(m.normal, Vec3::new(-Fixed::ONE, Fixed::ZERO, Fixed::ZERO));
        assert_eq!(m.points[0].penetration, Fixed::from_int(3));
    }
}
