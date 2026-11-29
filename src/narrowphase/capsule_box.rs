//! Capsule-box (A=capsule, B=box): капсула = отрезок ⊕ сфера, поэтому ищем
//! ближайшие точки отрезка и OBB в локальных координатах ящика. Если
//! расстояние между ними меньше радиуса, есть контакт. GJK/EPA здесь не нужен.

use crate::body::Body;
use crate::narrowphase::capsule_capsule::capsule_segment;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::prim::Fixed;
use crate::shapes::Shape;
use crate::vec3::Vec3;

/// Порог вырождения при поиске ближайших точек отрезка и OBB, в ulp.
const SEG_EPS: Fixed = Fixed::from_raw(4);

#[inline]
fn clamp_to_box(p: Vec3, half: Vec3) -> Vec3 {
    p.min(half).max(-half)
}

#[inline]
fn dist_sq_to_box(p: Vec3, half: Vec3) -> Fixed {
    (p - clamp_to_box(p, half)).length_squared()
}

/// Ближайшие точки отрезка `p + d·t` (t ∈ [0,1]) и оси-выровненного box.
/// Квадрат расстояния — кусочно-квадратичная выпуклая функция: перебираем
/// интервалы между пересечениями слоёв и стационарную точку внутри каждого.
fn closest_segment_box(p: Vec3, d: Vec3, half: Vec3) -> (Vec3, Vec3) {
    let mut ts = vec![Fixed::ZERO, Fixed::ONE];
    for axis in 0..3 {
        let da = d.get(axis);
        if da.abs() <= SEG_EPS {
            continue;
        }
        for sign in [Fixed::ONE, -Fixed::ONE] {
            let t = (sign * half.get(axis) - p.get(axis)) / da;
            if t > Fixed::ZERO && t < Fixed::ONE {
                ts.push(t);
            }
        }
    }
    ts.sort_by_key(|t| t.raw());
    ts.dedup_by_key(|t| t.raw());

    let mut best_t = Fixed::ZERO;
    let mut best_d = dist_sq_to_box(p, half);
    for window in ts.windows(2) {
        let (t0, t1) = (window[0], window[1]);
        let mid = (t0 + t1) * Fixed::HALF;
        let sm = p + d * mid;
        let mut num = Fixed::ZERO;
        let mut den = Fixed::ZERO;
        for axis in 0..3 {
            let h = half.get(axis);
            let s = sm.get(axis);
            let target = if s > h { h } else if s < -h { -h } else { continue };
            let da = d.get(axis);
            num += da * (target - p.get(axis));
            den += da * da;
        }
        let mut candidates = [t0, t1, Fixed::ZERO];
        let mut count = 2;
        if den > SEG_EPS {
            let t = num / den;
            if t >= t0 && t <= t1 {
                candidates[2] = t;
                count = 3;
            }
        }
        for &t in &candidates[..count] {
            let pt = p + d * t;
            let dd = dist_sq_to_box(pt, half);
            if dd < best_d {
                best_d = dd;
                best_t = t;
            }
        }
    }
    let end = p + d;
    let end_d = dist_sq_to_box(end, half);
    if end_d < best_d {
        best_t = Fixed::ONE;
    }
    let seg_point = p + d * best_t;
    (seg_point, clamp_to_box(seg_point, half))
}

/// Отрезок внутри ящика: ближайшие точки совпали. Берём минимальный MTV по
/// шести осям ящика — он же даёт детерминированную нормаль и глубину.
fn contained_mtv(p: Vec3, q: Vec3, half: Vec3, radius: Fixed) -> (Vec3, Fixed, Vec3) {
    let mut best: Option<(Vec3, Fixed, Vec3)> = None;
    for axis in 0..3 {
        let h = half.get(axis);
        let mn = p.get(axis).min(q.get(axis));
        let mx = p.get(axis).max(q.get(axis));
        let mut unit = Vec3::zero();
        unit.set(axis, Fixed::ONE);

        // Вытолкнуть капсулу в +axis: нормаль от капсулы к ящику — -axis.
        let push_plus = h - mn + radius;
        let mut point = clamp_to_box((p + q) * Fixed::HALF, half);
        point.set(axis, (mn - radius + h) * Fixed::HALF);
        if best.map_or(true, |(_, d, _)| push_plus < d) {
            best = Some((-unit, push_plus, point));
        }
        // Вытолкнуть капсулу в -axis: нормаль — +axis.
        let push_minus = h + mx + radius;
        point = clamp_to_box((p + q) * Fixed::HALF, half);
        point.set(axis, (mx + radius - h) * Fixed::HALF);
        if best.map_or(true, |(_, d, _)| push_minus < d) {
            best = Some((unit, push_minus, point));
        }
    }
    best.expect("contained_mtv: три оси всегда дают кандидата")
}

pub fn capsule_box_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let (pa, qa, radius) = capsule_segment(a)?;
    let Shape::Box(box_shape) = b.shape else { return None };
    let inv = b.rotation.conjugate();
    let to_local = |v: Vec3| inv.rotate_vec3(v - b.position);
    let p = to_local(pa);
    let q = to_local(qa);
    let d = q - p;
    let (cs, cb) = closest_segment_box(p, d, box_shape.half_extents);
    let delta = cb - cs;
    let dist_sq = delta.length_squared();
    if dist_sq >= radius * radius {
        return None;
    }
    let (normal_local, penetration, point_local) = if dist_sq > Fixed::EPSILON {
        let dist = dist_sq.sqrt();
        let n = delta / dist;
        let pen = radius - dist;
        let point = cs + n * (radius - pen * Fixed::HALF);
        (n, pen, point)
    } else {
        contained_mtv(p, q, box_shape.half_extents, radius)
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
    use crate::shapes::BoxShape;

    fn capsule(id: u32, x: Fixed, h: i64, r: i64) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(x, Fixed::ZERO, Fixed::ZERO),
                mass: Fixed::ONE,
                shape: crate::shapes::CapsuleShape::new(Fixed::from_int(h), Fixed::from_int(r)).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    fn cube(id: u32) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Static,
                mass: Fixed::ONE,
                shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
                position: Vec3::zero(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    #[test]
    fn capsule_against_box_face() {
        // Вертикальный отрезок в x=1.5, радиус 1: ящик слева, нормаль -X.
        let m = capsule_box_manifold(
            &capsule(0, Fixed::from_f64(1.5), 2, 1),
            &cube(1),
        ).unwrap();
        assert_eq!(m.normal, -Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::HALF);
    }

    #[test]
    fn separated_capsule_has_no_contact() {
        assert!(capsule_box_manifold(
            &capsule(0, Fixed::from_int(3), 2, 1),
            &cube(1),
        ).is_none());
    }

    #[test]
    fn contained_segment_uses_axis_mtv() {
        let m = capsule_box_manifold(&capsule(0, Fixed::ZERO, 0, 1), &cube(1)).unwrap();
        assert_eq!(m.normal, -Vec3::axis_x());
        assert_eq!(m.points[0].penetration, Fixed::from_int(2));
    }
}
