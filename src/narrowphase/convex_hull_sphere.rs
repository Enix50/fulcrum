//! ConvexHull-sphere (A=hull, B=sphere): ближайшая точка на гранях/рёбрах/вершинах оболочки.
//! Аналитический fast-path вместо GJK/EPA: для углового контакта он даёт
//! непрерывную нормаль и точку на поверхности оболочки, без «скачков» EPA.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::sphere_radius;
use crate::prim::Fixed;
use crate::shapes::{ConvexHullShape, Shape};
use crate::vec3::Vec3;

const EPS: Fixed = Fixed::from_raw(16);

#[inline]
fn closest_on_segment(a: Vec3, b: Vec3, p: Vec3) -> Vec3 {
    let ab = b - a;
    let den = ab.dot(ab);
    if den <= EPS {
        return a;
    }
    let t = ((p - a).dot(ab) / den).clamp(Fixed::ZERO, Fixed::ONE);
    a + ab * t
}

/// Барицентрики проекции точки на треугольник, только если проекция внутри.
#[inline]
fn triangle_barycentric(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> Option<(Fixed, Fixed)> {
    let ab = b - a;
    let ac = c - a;
    let d00 = ab.dot(ab);
    let d01 = ab.dot(ac);
    let d11 = ac.dot(ac);
    let det = d00 * d11 - d01 * d01;
    if det <= EPS {
        return None;
    }
    let ap = p - a;
    let d20 = ap.dot(ab);
    let d21 = ap.dot(ac);
    let u = (d11 * d20 - d01 * d21) / det;
    let v = (d00 * d21 - d01 * d20) / det;
    (u >= Fixed::ZERO && v >= Fixed::ZERO && u + v <= Fixed::ONE).then_some((u, v))
}

/// Ближайшая точка оболочки к локальной точке центра сферы.
/// `inside_dist` > 0 означает, что центр внутри: выходим через грань с
/// максимальным знаковым расстоянием (детерминированный tie-break по порядку граней).
fn closest_point(hull: &ConvexHullShape, p: Vec3) -> (Vec3, Fixed, Fixed, Vec3) {
    let points = hull.points();
    let mut best = points[0];
    let mut best_d2 = (p - best).length_squared();
    let consider = |q: Vec3, best: &mut Vec3, best_d2: &mut Fixed| {
        let d2 = (p - q).length_squared();
        if d2 < *best_d2 {
            *best = q;
            *best_d2 = d2;
        }
    };
    for &q in &points[1..] {
        consider(q, &mut best, &mut best_d2);
    }
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            consider(closest_on_segment(points[i], points[j], p), &mut best, &mut best_d2);
        }
    }

    let mut max_face_dist = Fixed::ZERO;
    let mut exit_point = best;
    let mut exit_normal = Vec3::axis_x();
    for face in hull.faces() {
        let a = points[face.i as usize];
        let b = points[face.j as usize];
        let c = points[face.k as usize];
        let signed = face.normal.dot(p - a);
        if signed > max_face_dist {
            max_face_dist = signed;
            exit_point = p - face.normal * signed;
            // Мы внутри: p − closest = -normal, поэтому нормаль — сама грань.
            exit_normal = face.normal;
        }
        if signed > Fixed::ZERO && triangle_barycentric(a, b, c, p).is_some() {
            consider(p - face.normal * signed, &mut best, &mut best_d2);
        }
    }
    if max_face_dist <= Fixed::ZERO {
        // Центр внутри оболочки: все грани видят его изнутри.
        let dist = -max_face_dist;
        return (exit_point, dist * dist, dist, exit_normal);
    }
    (best, best_d2, Fixed::ZERO, Vec3::axis_x())
}

pub fn convex_hull_sphere_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let r = sphere_radius(b)?;
    let hull = match a.shape {
        Shape::ConvexHull(h) => h,
        _ => return None,
    };
    let local = a.rotation.conjugate().rotate_vec3(b.position - a.position);
    let (closest, d2, inside_dist, exit_normal) = closest_point(&hull, local);
    let on_hull = a.position + a.rotation.rotate_vec3(closest);
    let normal_local = if inside_dist > Fixed::ZERO {
        // Центр внутри: нормаль — наружу через ближайшую грань.
        exit_normal
    } else {
        let d = d2.sqrt();
        if d >= r {
            return None;
        }
        if d > EPS { (local - closest) / d } else { Vec3::axis_x() }
    };
    let penetration = if inside_dist > Fixed::ZERO { r + inside_dist } else { r - d2.sqrt() };
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        normal: a.rotation.rotate_vec3(normal_local),
        points: vec![ContactPoint::new(on_hull, penetration)],
    })
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::shapes::SphereShape;
    use crate::Fixed;

    fn body(id: u32, shape: Shape, pos: Vec3) -> Body {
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

    fn tetra() -> ConvexHullShape {
        ConvexHullShape::new(&[
            Vec3::new(-Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
            Vec3::new(Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
            Vec3::new(Fixed::ZERO, Fixed::ONE, -Fixed::ONE),
            Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE),
        ])
    }

    #[test]
    fn contact_point_is_on_hull_surface() {
        let h = body(0, tetra().into(), Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO));
        // Под нижней гранью y = 1: центр на 0.5 м ближе к плоскости, чем радиус.
        let s = body(1, SphereShape::new(Fixed::ONE).into(), Vec3::new(Fixed::ZERO, Fixed::from_f64(0.5), Fixed::ZERO));
        let m = convex_hull_sphere_manifold(&h, &s).unwrap();
        assert_eq!(m.normal, -Vec3::axis_y());
        assert!((m.points[0].penetration.to_f64() - 0.5).abs() < 1e-3);
        assert!((m.points[0].position.y.to_f64() - 1.0).abs() < 1e-3);
    }

    #[test]
    fn corner_contact_follows_vertex() {
        let h = body(0, tetra().into(), Vec3::zero());
        let s = body(1, SphereShape::new(Fixed::ONE).into(), Vec3::new(Fixed::from_f64(0.5), Fixed::from_f64(1.5), Fixed::ONE));
        let m = convex_hull_sphere_manifold(&h, &s).unwrap();
        // Ближайшая вершина (0,1,1): контакт именно в ней, нормаль — из неё в центр.
        let p = m.points[0].position;
        assert!((p - Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE)).length_squared().to_f64() < 1e-3, "точка={p:?}");
        assert!((m.normal - (Vec3::new(Fixed::from_f64(0.5), Fixed::from_f64(0.5), Fixed::ZERO)).normalized()).length_squared().to_f64() < 1e-3);
    }
}
