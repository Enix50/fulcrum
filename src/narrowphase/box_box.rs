//! Box-box: 15 осей SAT + reference/incident face + клиппинг (Jolt CollideBoxBox).
//!
//! Все промежуточные сравнения — в i128 по raw-битам Q48.16. Для оси с
//! произвольным масштабом (кросс-произведение) глубина сравнивается как
//! `pen / |n|`, без нормализации и без делений до финального выбора оси.
//! Это убирает «почти нулевые» углы fixed-point: ось просто отбрасывается,
//! если её длина ниже порога.

use crate::body::Body;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::shapes::Shape;
use crate::prim::Fixed;
use crate::vec3::Vec3;

const S: i128 = 1i128 << 16;
/// Порог для кросс-осей: |A×B| в raw-битах. Ниже — почти параллельные грани.
const CROSS_MIN_SQ: i128 = 1i128 << 40;

#[derive(Clone, Copy)]
struct OrBox {
    center: Vec3,
    axes: [Vec3; 3],
    half: Vec3,
}

impl OrBox {
    fn from_body(body: &Body) -> Self {
        let q = body.rotation;
        let half = match body.shape {
            Shape::Box(shape) => shape.half_extents,
            other => {
                debug_assert!(false, "OrBox: ожидался Box, получен {:?}", other.shape_type());
                body.local_bounds.extent() * Fixed::HALF
            }
        };
        Self {
            center: body.position,
            axes: [
                q.rotate_vec3(Vec3::axis_x()),
                q.rotate_vec3(Vec3::axis_y()),
                q.rotate_vec3(Vec3::axis_z()),
            ],
            half,
        }
    }

    fn face(&self, axis: usize, sign: Fixed) -> [Vec3; 4] {
        let i = (axis + 1) % 3;
        let j = (axis + 2) % 3;
        let center = self.center + self.axes[axis] * (self.half.get(axis) * sign);
        let hi = self.axes[i] * self.half.get(i);
        let hj = self.axes[j] * self.half.get(j);
        [
            center - hi - hj,
            center + hi - hj,
            center + hi + hj,
            center - hi + hj,
        ]
    }
}

#[derive(Clone, Copy)]
enum Kind {
    FaceA(usize),
    FaceB(usize),
    Cross,
}

type Candidate = (i128, i128, [i128; 3], Kind, i128); // pen, |n|, n, kind, dist

#[inline]
fn axis_raw(v: Vec3) -> [i128; 3] {
    [v.x.raw() as i128, v.y.raw() as i128, v.z.raw() as i128]
}

#[inline]
fn dot(n: &[i128; 3], v: Vec3) -> i128 {
    n[0] * v.x.raw() as i128 + n[1] * v.y.raw() as i128 + n[2] * v.z.raw() as i128
}

#[inline]
fn cross(a: [i128; 3], b: [i128; 3]) -> [i128; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn isqrt(n: i128) -> i128 {
    let n = n as u128;
    if n == 0 {
        return 0;
    }
    let bits = 128 - n.leading_zeros();
    let mut x = 1u128 << ((bits + 1) / 2);
    for _ in 0..16 {
        x = (x + n / x) >> 1;
    }
    while x * x > n {
        x -= 1;
    }
    while (x + 1) * (x + 1) <= n {
        x += 1;
    }
    x as i128
}

fn projection_radius(n: &[i128; 3], b: &OrBox) -> i128 {
    let mut r = 0i128;
    for k in 0..3 {
        r += (b.half.get(k).raw() as i128) * dot(n, b.axes[k]).abs();
    }
    r
}

/// None — оси достаточно для разделения. Иначе кандидат на минимальное проникновение.
fn evaluate(n: [i128; 3], len: i128, kind: Kind, a: &OrBox, b: &OrBox) -> Option<Candidate> {
    let ra = projection_radius(&n, a);
    let rb = projection_radius(&n, b);
    let dist = dot(&n, b.center - a.center);
    let pen = ra + rb - S * dist.abs();
    if pen <= 0 {
        None
    } else {
        Some((pen, len, n, kind, dist))
    }
}

fn sat(a: &OrBox, b: &OrBox) -> Option<Candidate> {
    let mut best: Option<Candidate> = None;
    let mut consider = |n: [i128; 3], len: i128, kind: Kind| -> bool {
        match evaluate(n, len, kind, a, b) {
            None => false, // separation
            Some(c) => {
                // Выбираем минимальную глубину pen/|n|. pen — в raw², |n| — raw.
                let better = match best {
                    None => true,
                    Some((bp, bl, _, _, _)) => c.0 * bl < bp * c.1,
                };
                if better {
                    best = Some(c);
                }
                true
            }
        }
    };

    for k in 0..3 {
        if !consider(axis_raw(a.axes[k]), S, Kind::FaceA(k)) {
            return None;
        }
    }
    for k in 0..3 {
        if !consider(axis_raw(b.axes[k]), S, Kind::FaceB(k)) {
            return None;
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            let n = cross(axis_raw(a.axes[i]), axis_raw(b.axes[j]));
            let sq = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
            if sq < CROSS_MIN_SQ {
                continue; // почти параллельные грани — ось вырождена
            }
            if !consider(n, isqrt(sq), Kind::Cross) {
                return None;
            }
        }
    }
    best
}

/// Сutherland–Hodgman: оставить часть многоугольника, где (p-origin)·axis <= limit.
/// Значения dp/dc — raw Q48.16, поэтому t = (limit - dp)/(dc - dp) считается
/// сразу в Q16.16: ((limit - dp) << 16) / (dc - dp).
fn clip_axis(poly: &mut Vec<Vec3>, origin: Vec3, axis: Vec3, limit: Fixed) {
    if poly.is_empty() {
        return;
    }
    let input = poly.clone();
    poly.clear();
    let signed = |p: Vec3| (p - origin).dot(axis).raw() as i128 - limit.raw() as i128;
    let mut prev = input[input.len() - 1];
    let mut dp = signed(prev);
    for &cur in &input {
        let dc = signed(cur);
        let prev_in = dp <= 0;
        let cur_in = dc <= 0;
        if prev_in != cur_in {
            let den = dc - dp;
            if den != 0 {
                let t_raw = ((0 - dp) << 16) / den;
                poly.push(prev.lerp(cur, Fixed::from_raw(t_raw as i64)));
            }
        }
        if cur_in {
            poly.push(cur);
        }
        prev = cur;
        dp = dc;
    }
}

fn make_contacts(a: &OrBox, b: &OrBox, candidate: &Candidate, normal: Vec3) -> Vec<ContactPoint> {
    let kind = candidate.3;

    // Reference face: у кросс-оси берём грань A, ближе всего к нормали.
    let (reference, incident, axis) = match kind {
        Kind::FaceA(k) => (a, b, k),
        Kind::FaceB(k) => (b, a, k),
        Kind::Cross => {
            // Кросс-ось почти перпендикулярна всем осям A: сравнение `d > 0`
            // вырождается в шум Q48.16 и выбирает случайную грань (был баг
            // с фиктивным проникновением ~2 м и вылетом куба). Берём |d| —
            // грань хотя бы примерно смотрит в сторону контакта.
            let mut axis = 0;
            let mut best = Fixed::ZERO;
            for k in 0..3 {
                let d = a.axes[k].dot(normal).abs();
                if d > best {
                    best = d;
                    axis = k;
                }
            }
            (a, b, axis)
        }
    };

    let sign_of = |d: Fixed| if d >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE };
    // Грань B смотрит на A, то есть против нормали A→B; грань A — по нормали.
    let outward = match kind {
        Kind::FaceB(_) => -sign_of(reference.axes[axis].dot(normal)),
        _ => sign_of(reference.axes[axis].dot(normal)),
    };
    let ref_normal = reference.axes[axis] * outward;
    let ref_center = reference.center + ref_normal * reference.half.get(axis);

    // Incident face: грань с нормалью, наиболее развёрнутой к reference.
    let target = -ref_normal;
    let mut inc_axis = 0;
    let mut inc_best = Fixed::from_raw(i64::MIN >> 2);
    let mut inc_sign = Fixed::ONE;
    for k in 0..3 {
        let d = incident.axes[k].dot(target);
        let sign = if d >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE };
        let score = d * sign;
        if score > inc_best {
            inc_best = score;
            inc_axis = k;
            inc_sign = sign;
        }
    }

    let incident_face = incident.face(inc_axis, inc_sign);
    let mut poly = incident_face.to_vec();
    let u = (axis + 1) % 3;
    let v = (axis + 2) % 3;
    clip_axis(&mut poly, ref_center, reference.axes[u], reference.half.get(u));
    clip_axis(&mut poly, ref_center, -reference.axes[u], reference.half.get(u));
    clip_axis(&mut poly, ref_center, reference.axes[v], reference.half.get(v));
    clip_axis(&mut poly, ref_center, -reference.axes[v], reference.half.get(v));

    let mut points: Vec<ContactPoint> = Vec::with_capacity(4);
    for p in &poly {
        let d = (*p - ref_center).dot(ref_normal);
        if d > Fixed::ZERO {
            continue; // за reference plane
        }
        let position = *p - ref_normal * d;
        if points.iter().any(|c| (c.position - position).length_squared() <= Fixed::from_raw(64)) {
            continue;
        }
        points.push(ContactPoint::new(position, -d));
    }

    if points.is_empty() {
        // Численный вырожденный случай: одна точка в центре incident face.
        let center = incident_face.iter().fold(Vec3::zero(), |acc, &p| acc + p) / Fixed::from_int(4);
        let d = (center - ref_center).dot(ref_normal).min(Fixed::ZERO);
        points.push(ContactPoint::new(center - ref_normal * d, -d));
    }

    points.sort_by_key(|p| (p.position.x.raw(), p.position.y.raw(), p.position.z.raw()));
    points.truncate(4);
    points
}

/// Box-box manifold. `None` — гарантированное разделение по хотя бы одной оси.
/// Кросс-оси закрываются уточнённым выбором reference-грани; отдельный
/// edge-edge путь Jolt запланирован в Фазе 7 вместе с качеством многообразий.
pub fn box_box_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let ob_a = OrBox::from_body(a);
    let ob_b = OrBox::from_body(b);
    let candidate = sat(&ob_a, &ob_b)?;

    let mut normal = Vec3::new(
        Fixed::from_raw((candidate.2[0] * S / candidate.1) as i64),
        Fixed::from_raw((candidate.2[1] * S / candidate.1) as i64),
        Fixed::from_raw((candidate.2[2] * S / candidate.1) as i64),
    );
    if candidate.4 < 0 {
        normal = -normal;
    }
    let points = make_contacts(&ob_a, &ob_b, &candidate, normal);
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        normal,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        points,
    })
}
