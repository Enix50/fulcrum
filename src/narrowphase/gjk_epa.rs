//! Общий выпуклый путь Фазы 4: GJK-поиск пересечения и EPA-глубина.
//! Всё считается в Fixed; пороги заданы в ulp, без float-epsilon.
//! Аналитические пары остаются fast-path и через этот модуль не идут.
//!
//! Jolt строит colored GJK и polytope-EPA. Здесь инвариант тот же, а
//! обработка вырождений проще: closest-point и ближайшая грань ищутся
//! перебором по маленькому облаку опорных точек. Это убирает хрупкую
//! топологию симплекса в fixed-point ценой O(n^3) на облако (n ≤ 24).

use crate::body::Body;
use crate::narrowphase::face_clip;
use crate::narrowphase::manifold::{ContactManifold, ContactPoint};
use crate::narrowphase::util::flip_manifold;
use crate::prim::Fixed;
use crate::shapes::{BoxShape, Shape};
use crate::vec3::Vec3;

const MAX_ITERS: usize = 24;
const MAX_POINTS: usize = 24;
/// Порог для вырожденных граней/рёбер: 4 ulp.
const EPS: Fixed = Fixed::from_raw(4);
/// Отклонение ближайшей точки облака от нуля, при котором считаем, что
/// начало координат лежит на границе/внутри облака. 1 ulp ≈ 0.015 мм.
const TOUCH_EPS_SQ: Fixed = Fixed::from_raw(1);

/// Мировая support-точка. Для тел Фазы 1 без формы сохраняем box-fallback,
/// чтобы общий путь не менял биты старых сцен.
fn world_support(body: &Body, dir: Vec3) -> Vec3 {
    let fallback = Shape::Box(BoxShape::new(body.local_bounds.extent() * Fixed::HALF));
    let shape = body.shape.unwrap_or(fallback);
    let local_dir = body.rotation.conjugate().rotate_vec3(dir);
    let local = shape
        .convex_support(local_dir)
        .expect("GJK: плоскость не является ограниченной выпуклой формой");
    body.rotation.rotate_vec3(local) + body.position
}

/// Опорная точка разности Минковского плюс соответствующая точка B.
/// `pb` — support B по −n, точка на поверхности B, обращённой к A.
/// Точка general-контакта уточняется позже в `epa`.
#[derive(Clone, Copy)]
struct SupportPoint {
    p: Vec3,
    pb: Vec3,
}

#[inline]
fn support_pair(a: &Body, b: &Body, dir: Vec3) -> SupportPoint {
    let pa = world_support(a, dir);
    let pb = world_support(b, -dir);
    SupportPoint { p: pa - pb, pb }
}

/// Набор направлений, покрывающий все октанты: оси + пространственные
/// диагонали. Симметрия важна для детерминизма и сходимости EPA.
fn initial_directions(a: &Body, b: &Body) -> Vec<Vec3> {
    let one = Fixed::ONE;
    let mut dirs = Vec::with_capacity(15);
    for axis in [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()] {
        dirs.push(axis);
        dirs.push(-axis);
    }
    for sx in [one, -one] {
        for sy in [one, -one] {
            for sz in [one, -one] {
                dirs.push(Vec3::new(sx, sy, sz));
            }
        }
    }
    let between = b.position - a.position;
    if between.length_squared() > Fixed::EPSILON {
        dirs.push(between);
    }
    dirs
}

/// Ближайшая к началу координат точка отрезка.
fn closest_on_segment(a: Vec3, b: Vec3) -> Vec3 {
    let ab = b - a;
    let den = ab.dot(ab);
    if den <= EPS {
        return a;
    }
    let t = (-a.dot(ab) / den).clamp(Fixed::ZERO, Fixed::ONE);
    a + ab * t
}

/// Барицентрические координаты проекции нуля на треугольник, если проекция
/// лежит внутри. det считается в Fixed (i128 внутри mul/div).
fn triangle_barycentric(a: Vec3, b: Vec3, c: Vec3) -> Option<(Fixed, Fixed)> {
    let ab = b - a;
    let ac = c - a;
    let d00 = ab.dot(ab);
    let d01 = ab.dot(ac);
    let d11 = ac.dot(ac);
    let det = d00 * d11 - d01 * d01;
    if det <= EPS {
        return None;
    }
    let d20 = -a.dot(ab);
    let d21 = -a.dot(ac);
    let u = (d11 * d20 - d01 * d21) / det;
    let v = (d00 * d21 - d01 * d20) / det;
    if u >= Fixed::ZERO && v >= Fixed::ZERO && u + v <= Fixed::ONE {
        Some((u, v))
    } else {
        None
    }
}

/// Ближайшая к нулю точка выпуклой оболочки облака: перебор вершин, рёбер
/// и треугольников. Внутренние треугольники не портят результат — ближайшая
/// точка внутренняя быть не может, пока начало снаружи оболочки.
fn closest_on_hull(points: &[SupportPoint]) -> (Vec3, Fixed) {
    let mut best = points[0].p;
    let mut best_len = best.length_squared();
    for s in points {
        let l = s.p.length_squared();
        if l < best_len {
            best = s.p;
            best_len = l;
        }
    }
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            let q = closest_on_segment(points[i].p, points[j].p);
            let l = q.length_squared();
            if l < best_len {
                best = q;
                best_len = l;
            }
        }
    }
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            for k in (j + 1)..points.len() {
                let (u, v) = match triangle_barycentric(points[i].p, points[j].p, points[k].p) {
                    Some(b) => b,
                    None => continue,
                };
                let q = points[i].p + (points[j].p - points[i].p) * u
                    + (points[k].p - points[i].p) * v;
                let l = q.length_squared();
                if l < best_len {
                    best = q;
                    best_len = l;
                }
            }
        }
    }
    (best, best_len)
}

/// GJK-часть: растим облако опорных точек, пока ближайшая точка оболочки не
/// окажется в самом начале координат или не будет доказано разделение.
/// Отдельный тест тетраэдра с O(n^4) не нужен: ложное срабатывание отбрасывает
/// EPA по неположительной глубине, а настоящие пересечения дают depth > 0.
fn gjk(a: &Body, b: &Body) -> Option<Vec<SupportPoint>> {
    let mut points: Vec<SupportPoint> = Vec::with_capacity(MAX_POINTS);
    for dir in initial_directions(a, b) {
        let s = support_pair(a, b, dir);
        if !points.iter().any(|e| e.p == s.p) && points.len() < MAX_POINTS {
            points.push(s);
        }
    }
    for _ in 0..MAX_ITERS {
        let (q, len_sq) = closest_on_hull(&points);
        if len_sq <= TOUCH_EPS_SQ {
            return Some(points);
        }
        let dir = -q;
        let s = support_pair(a, b, dir);
        // s.p·dir ≤ q·dir — опорная плоскость лежит по ту же сторону от
        // начала, что и ближайшая точка: тела разделены.
        if s.p.dot(dir) <= q.dot(dir) {
            return None;
        }
        if points.iter().any(|e| e.p == s.p) {
            // Худший случай: опора уже есть, но она за началом координат —
            // значит отрезок [q, p] пересекает начало.
            return (s.p.dot(dir) > Fixed::ZERO).then_some(points);
        }
        if points.len() >= MAX_POINTS {
            return None;
        }
        points.push(s);
    }
    None
}

/// Грань оболочки, ближайшая к началу координат, вместе с барицентриками
/// проекции нуля на эту грань.
#[derive(Clone, Copy)]
struct Face {
    normal: Vec3,
    d: Fixed,
    i: usize,
    j: usize,
    k: usize,
    u: Fixed,
    v: Fixed,
}

/// Классический EPA-критерий: из настоящих граней оболочки берём ту, чья
/// плоскость ближе к началу координат. Support по нормали считается один раз
/// за итерацию в `epa`, а не для каждой тройки точек.
fn nearest_hull_face(points: &[SupportPoint]) -> Option<Face> {
    let mut best: Option<Face> = None;
    for require_hull_face in [true, false] {
        for i in 0..points.len() {
            for j in (i + 1)..points.len() {
                for k in (j + 1)..points.len() {
                    let (pa, pb, pc) = (points[i].p, points[j].p, points[k].p);
                    let n = (pb - pa).cross(pc - pa);
                    if n.length_squared() <= EPS {
                        continue;
                    }
                    let n = n.normalized();
                    let n = if n.dot(pa) < Fixed::ZERO { -n } else { n };
                    let d = n.dot(pa);
                    let (u, v) = match triangle_barycentric(pa, pb, pc) {
                        Some(uv) => uv,
                        None => continue,
                    };
                    // Начало внутри оболочки: настоящая грань имеет все точки
                    // в полупространстве n·p <= d.
                    if require_hull_face && points.iter().any(|s| n.dot(s.p) > d + EPS) {
                        continue;
                    }
                    if best.map_or(true, |f| d < f.d) {
                        best = Some(Face { normal: n, d, i, j, k, u, v });
                    }
                }
            }
        }
        if best.is_some() {
            return best;
        }
    }
    None
}

/// Вершины опорной грани B на языке локальных координат. У куба — восемь
/// углов, у оболочки — заданное облако; остальные формы гладкие.
fn flat_vertices(shape: Option<Shape>, bounds_local: crate::aabox::AABox) -> Vec<Vec3> {
    match shape {
        Some(Shape::Box(box_shape)) => {
            let h = box_shape.half_extents;
            let mut out = Vec::with_capacity(8);
            for sx in [-Fixed::ONE, Fixed::ONE] {
                for sy in [-Fixed::ONE, Fixed::ONE] {
                    for sz in [-Fixed::ONE, Fixed::ONE] {
                        out.push(Vec3::new(h.x * sx, h.y * sy, h.z * sz));
                    }
                }
            }
            out
        }
        Some(Shape::ConvexHull(hull)) => hull.points().to_vec(),
        None => {
            let h = bounds_local.extent() * Fixed::HALF;
            let mut out = Vec::with_capacity(8);
            for sx in [-Fixed::ONE, Fixed::ONE] {
                for sy in [-Fixed::ONE, Fixed::ONE] {
                    for sz in [-Fixed::ONE, Fixed::ONE] {
                        out.push(Vec3::new(h.x * sx, h.y * sy, h.z * sz));
                    }
                }
            }
            out
        }
        _ => Vec::new(),
    }
}

/// Ближайшая точка на опорной грани B (support по `dir`) к `target`.
/// Проекция на бесконечную плоскость уводила контакт на 1.3 м выше оболочки
/// при наклонённой normal — солвер получал огромный рычаг и выбрасывал тело.
fn closest_on_support_face(b: &Body, dir: Vec3, target: Vec3) -> Vec3 {
    let vertices = flat_vertices(b.shape, b.local_bounds);
    if vertices.is_empty() {
        return target;
    }
    let world: Vec<_> = vertices.iter()
        .map(|p| b.rotation.rotate_vec3(*p) + b.position)
        .collect();
    let dists: Vec<_> = world.iter().map(|p| p.dot(dir)).collect();
    let max = dists.iter().copied().fold(dists[0], |a, d| if d > a { d } else { a });
    let face_eps = Fixed::from_raw(64); // ~1 мм: запас на ошибку normal
    let face: Vec<_> = world.iter().zip(dists.iter())
        .filter(|(_, d)| **d >= max - face_eps)
        .map(|(p, _)| *p)
        .collect();
    if face.is_empty() {
        return target;
    }
    let mut best = face[0];
    let mut best_len = (target - best).length_squared();
    for (i, a) in face.iter().enumerate() {
        for b2 in face.iter().skip(i + 1) {
            let edge = *b2 - *a;
            let len2 = edge.length_squared();
            if len2 <= Fixed::ZERO {
                continue;
            }
            let t = ((target - *a).dot(edge) / len2).clamp(Fixed::ZERO, Fixed::ONE);
            let q = *a + edge * t;
            let l = (target - q).length_squared();
            if l < best_len {
                best = q;
                best_len = l;
            }
        }
    }
    best
}

/// EPA-часть: расширяем оболочку опорной точкой в направлении ближайшей
/// грани. Лучшая нормаль запоминается по depth (один support на итерацию):
/// последующие грани могут выродиться при заполнении облака.
fn epa(a: &Body, b: &Body, initial: &[SupportPoint]) -> Option<(Vec3, Fixed, Vec3)> {
    let mut points = initial.to_vec();
    let mut best: Option<(Face, Fixed)> = None;
    let mut stagnant = 0usize;
    for _ in 0..MAX_ITERS {
        let face = nearest_hull_face(&points)?;
        let s = support_pair(a, b, face.normal);
        let depth = s.p.dot(face.normal);
        if best.map_or(true, |(_, bd)| depth < bd) {
            best = Some((face, depth));
            stagnant = 0;
        } else {
            stagnant += 1;
            if stagnant >= 4 {
                break;
            }
        }
        if depth - face.d <= EPS
            || points.iter().any(|e| e.p == s.p)
            || points.len() >= MAX_POINTS
        {
            break;
        }
        points.push(s);
    }
    let (face, mut depth) = best?;
    if depth <= Fixed::ZERO {
        return None;
    }
    // Финальная проверка осей: при симметричных формах лучшая грань может
    // быть наклонена на 1–2 ulp; осевой support даёт точный MTV. Оси
    // перебираются в фиксированном порядке, поэтому выбор детерминирован.
    let mut n = face.normal;
    let mut refined_support = None;
    let mut candidates = vec![
        Vec3::axis_x(), -Vec3::axis_x(),
        Vec3::axis_y(), -Vec3::axis_y(),
        Vec3::axis_z(), -Vec3::axis_z(),
    ];
    let between = b.position - a.position;
    if between.length_squared() > Fixed::EPSILON {
        candidates.push(between.normalized());
    }
    for dir in candidates {
        let s = support_pair(a, b, dir);
        let d = s.p.dot(dir);
        if d + EPS < depth {
            n = dir;
            depth = d;
            refined_support = Some(s);
        }
    }
    if depth <= Fixed::ZERO {
        return None;
    }
    // Барицентрики лучшей грани EPA дают точки опорных областей A и B. Они
    // движутся непрерывно при повороте, в отличие от одной опорной вершины.
    let w = Fixed::ONE - face.u - face.v;
    let pa_face = (points[face.i].p + points[face.i].pb) * w
        + (points[face.j].p + points[face.j].pb) * face.u
        + (points[face.k].p + points[face.k].pb) * face.v;
    let pb_face = points[face.i].pb * w + points[face.j].pb * face.u + points[face.k].pb * face.v;
    // У плоских форм (box, hull) опора по −n — целая грань. Для оболочки
    // проекция на бесконечную плоскость уводила контакт на 1.3 м за пределы
    // треугольной грани, и солвер выбрасывал тело огромным рычагом; одна
    // опорная вершина прыгала по углам. Кладём точку на реальную грань B —
    // ближе к опорной области A. У куба грань осевая, прежняя проекция
    // сохранена: она не сдвигает демо-сцены hull/box.
    // У сферы/капсулы опора гладкая: тангенциальный сдвиг увёл бы точку с
    // поверхности, поэтому там остаётся опорная точка B.
    let smooth_support_b = matches!(b.shape, Some(Shape::Sphere(_) | Shape::Capsule(_)));
    let point = if smooth_support_b {
        if let Some(s) = refined_support { s.pb } else { pb_face }
    } else if matches!(b.shape, Some(Shape::Box(_))) {
        // Опорная плоскость куба фиксирована: проекция pa на неё даёт
        // непрерывный рычаг и при одиночном контакте на перевисе.
        let (pa, b_plane) = if let Some(s) = refined_support {
            (s.p + s.pb, (s.pb - b.position).dot(n))
        } else {
            (pa_face, (pb_face - b.position).dot(n))
        };
        pa - n * (pa.dot(n) - b.position.dot(n) - b_plane)
    } else {
        let pa = if let Some(s) = refined_support { s.p + s.pb } else { pa_face };
        closest_on_support_face(b, -n, pa)
    };
    Some((n, depth, point))
}

/// Проверка: лежит ли точка на опорной грани куба. Jolt не создаёт контакт
/// вне опорных граней обеих форм; вершина оболочки за ребром давала фантомный
/// рычаг и удерживала тело в воздухе.
fn on_box_face(b: &Body, point: Vec3, n: Vec3) -> bool {
    let Some(Shape::Box(box_shape)) = b.shape else {
        return true;
    };
    let inv_rot = b.rotation.conjugate();
    let support = -(inv_rot.rotate_vec3(n)); // грань B смотрит на A
    let mut axis = 0;
    for k in 1..3 {
        if support.get(k).abs() > support.get(axis).abs() {
            axis = k;
        }
    }
    let h = box_shape.half_extents;
    let mut local = inv_rot.rotate_vec3(point - b.position);
    let face_sign = if support.get(axis) >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE };
    local.set(axis, face_sign * h.get(axis));
    for k in 0..3 {
        if k != axis {
            local.set(k, local.get(k).clamp(-h.get(k), h.get(k)));
        }
    }
    let clamped = b.rotation.rotate_vec3(local) + b.position;
    (clamped - point).length_squared() <= Fixed::from_raw(64)
}

/// Прежняя генерация точек по опорным вершинам оболочки. Оставляем её как
/// запасной источник рычага на грани куба, но только для вершин, чья проекция
/// действительно попадает на грань. Вершина за ребром раньше давала фантомную
/// опору: COM оказывался внутри фиктивного полигона и тело висело в воздухе.
fn legacy_hull_box_points(a: &Body, b: &Body, n: Vec3, depth: Fixed, fallback: Vec3) -> Vec<ContactPoint> {
    let vertices = flat_vertices(a.shape, a.local_bounds);
    if vertices.is_empty() {
        return if on_box_face(b, fallback, n) {
            vec![ContactPoint::new(fallback, depth)]
        } else {
            Vec::new()
        };
    }
    let world: Vec<Vec3> = vertices.iter()
        .map(|p| a.rotation.rotate_vec3(*p) + a.position)
        .collect();
    let dists: Vec<Fixed> = world.iter().map(|p| p.dot(n)).collect();
    let max = dists.iter().copied().fold(dists[0], |m, d| if d > m { d } else { m });
    let b_plane = world_support(b, -n).dot(n);
    let face_eps = Fixed::from_f64(0.1);
    let mut out = Vec::new();
    for (p, d) in world.iter().zip(dists.iter()) {
        if *d < max - face_eps {
            continue;
        }
        let pen = *d - b_plane;
        if pen <= Fixed::ZERO {
            continue;
        }
        let projected = *p - n * pen;
        // Опорная вершина висит за ребром куба: её проекция на плоскость
        // грани не лежит на самой грани и даёт фантомную опору.
        if on_box_face(b, projected, n) {
            out.push(ContactPoint::new(projected, pen));
        }
    }
    out
}

/// Контакты оболочки с кубом: отсечение опорных граней по Jolt плюс
/// опорные вершины прежнего алгоритма. Первое даёт устойчивое многообразие
/// на склоне, второе сохраняет рычаг в пределах реальной грани куба.
/// EPA-fallback тоже отбрасывается, если он висит за гранью: иначе точка
/// вне куба снова становится фантомной опорой.
fn hull_box_points(a: &Body, b: &Body, n: Vec3, depth: Fixed, fallback: Vec3) -> Vec<ContactPoint> {
    let clipped = face_clip::hull_box_points(a, b, n, depth, fallback);
    let legacy = legacy_hull_box_points(a, b, n, depth, fallback);
    let mut out = clipped;
    for p in legacy {
        if out.iter().any(|q| (q.position - p.position).length_squared() <= Fixed::from_raw(64)) {
            continue;
        }
        out.push(p);
    }
    if out.is_empty() && on_box_face(b, fallback, n) {
        out.push(ContactPoint::new(fallback, depth));
    }
    out.sort_by_key(|p| (p.position.x.raw(), p.position.y.raw(), p.position.z.raw()));
    out.truncate(4);
    out
}

/// Коллизия двух выпуклых тел через общий путь. Нормаль всегда от A к B,
/// точка контакта — на поверхности B (у плоских форм — под геометрией A).
pub fn convex_convex_manifold(a: &Body, b: &Body) -> Option<ContactManifold> {
    let points = gjk(a, b)?;
    let (n, penetration, point) = epa(a, b, &points)?;
    let points = if matches!((a.shape, b.shape), (Some(Shape::ConvexHull(_)), Some(Shape::Box(_)))) {
        hull_box_points(a, b, n, penetration, point)
    } else {
        vec![ContactPoint::new(point, penetration)]
    };
    Some(ContactManifold {
        a: a.id,
        b: b.id,
        sub_a: crate::shapes::SubShapeId::EMPTY,
        sub_b: crate::shapes::SubShapeId::EMPTY,
        normal: n,
        points,
    })
}

/// A и B поменялись местами: считаем в прямом порядке и переворачиваем нормаль.
pub fn convex_convex_swapped(a: &Body, b: &Body) -> Option<ContactManifold> {
    convex_convex_manifold(b, a).map(flip_manifold)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::shapes::{CapsuleShape, ConvexHullShape, SphereShape};

    fn body(id: u32, shape: Shape, y: f64) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: Some(shape),
                ..Default::default()
            },
        )
    }

    #[test]
    fn off_face_points_are_rejected() {
        let one = Fixed::ONE;
        let box_body = body(1, Shape::Box(BoxShape::new(Vec3::splat(one))), 2.0);
        // Нормаль от A (сверху) к B: опорная грань B — верхняя.
        let n = -Vec3::axis_y();
        let top = Fixed::from_int(3);
        assert!(on_box_face(&box_body, Vec3::new(Fixed::ZERO, top, one), n));
        assert!(!on_box_face(&box_body, Vec3::new(Fixed::ZERO, top, one + one), n));
    }

    #[test]
    fn separated_spheres_have_no_contact() {
        let a = body(0, SphereShape::new(Fixed::ONE).into(), 0.0);
        let b = body(1, SphereShape::new(Fixed::ONE).into(), 3.0);
        assert!(convex_convex_manifold(&a, &b).is_none());
    }

    #[test]
    fn overlapping_spheres_give_vertical_normal() {
        let a = body(0, SphereShape::new(Fixed::ONE).into(), 0.0);
        let b = body(1, SphereShape::new(Fixed::ONE).into(), 1.5);
        let m = convex_convex_manifold(&a, &b).expect("контакт");
        assert!((m.normal - Vec3::axis_y()).length_squared().to_f64() < 1e-3);
        assert!((m.points[0].penetration.to_f64() - 0.5).abs() < 1e-3);
    }

    #[test]
    fn reverse_argument_order_flips_normal() {
        let a = body(0, SphereShape::new(Fixed::ONE).into(), 0.0);
        let b = body(1, SphereShape::new(Fixed::ONE).into(), 1.5);
        let direct = convex_convex_manifold(&a, &b).expect("контакт");
        let reverse = convex_convex_manifold(&b, &a).expect("контакт");
        assert_eq!(reverse.normal, -direct.normal);
        // Точка теперь лежит на поверхности второго тела: при swap она
        // переезжает на другую поверхность ровно на глубину проникновения.
        assert_eq!(reverse.points[0].penetration, direct.points[0].penetration);
        assert_eq!(
            reverse.points[0].position - direct.points[0].position,
            Vec3::axis_y() * (Fixed::ONE + Fixed::ONE - Fixed::from_f64(1.5))
        );
        // Обёртка диспетчера возвращает нормаль от первого аргумента ко второму.
        let wrapper = convex_convex_swapped(&a, &b).expect("контакт");
        assert_eq!(wrapper.normal, direct.normal);
        // swap-обёртка сохраняет точку из прямого вызова (b, a) — на поверхности
        // первого аргумента исходной пары. Главное, что это точка на поверхности,
        // а не середина между телами.
        assert_eq!(wrapper.points, reverse.points);
    }

    #[test]
    fn capsule_box_overlap_is_detected() {
        // Капсула сверху куба: минимальное проникновение по Y.
        let a = body(0, CapsuleShape::new(Fixed::HALF, Fixed::HALF).into(), 2.8);
        let b = body(1, Shape::Box(BoxShape::new(Vec3::splat(Fixed::ONE))), 1.0);
        let m = convex_convex_manifold(&a, &b).expect("капсула касается куба");
        assert!(m.points[0].penetration > Fixed::ZERO);
        // Нормаль от капсулы к кубу: куб ниже, значит −Y.
        assert_eq!(m.normal, -Vec3::axis_y());
    }

    /// Плоская опора: точка контакта лежит на грани box и непрерывно следует
    /// за геометрией A при повороте. В динамике старый `pb` перескакивал между
    /// углами грани, когда EPA меняла нормаль; здесь проверяется инвариант.
    #[test]
    fn box_contact_point_is_continuous_under_tiny_rotation() {
        let one = Fixed::ONE;
        let hull = ConvexHullShape::new(&[
            Vec3::new(-one, -one, Fixed::ZERO),
            Vec3::new(one, -one, Fixed::ZERO),
            Vec3::new(Fixed::ZERO, one, -one),
            Vec3::new(Fixed::ZERO, one, one),
        ]);
        let box_body = Body::new(
            BodyId::new(3, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Static,
                position: Vec3::new(Fixed::ZERO, Fixed::from_int(1), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: Some(Shape::Box(BoxShape::new(Vec3::splat(Fixed::ONE)))),
                ..Default::default()
            },
        );
        let contact_at = |yaw: f64| -> Vec3 {
            let a = Body::new(
                BodyId::new(2, 0),
                &BodyCreationSettings {
                    motion_type: MotionType::Dynamic,
                    position: Vec3::new(Fixed::from_f64(0.25), Fixed::from_f64(2.99), Fixed::from_f64(0.25)),
                    rotation: crate::quat::Quat::from_axis_angle(Vec3::axis_y(), Fixed::from_f64(yaw)),
                    mass: Fixed::ONE,
                    shape: Some(hull.into()),
                    ..Default::default()
                },
            );
            let m = convex_convex_manifold(&a, &box_body).expect("hull касается куба");
            assert!((m.points[0].position.y.to_f64() - 2.0).abs() < 1e-3, "точка не на грани box");
            m.points[0].position
        };
        let left = contact_at(-0.01);
        let right = contact_at(0.01);
        assert!((left - right).length_squared().to_f64() < 0.25,
            "точка контакта прыгает между вершинами box при повороте на 0.02 рад");
    }

    #[test]
    fn convex_hull_overlap_is_detected() {
        // Куб-оболочка внизу, сфера сверху: нормаль от оболочки к сфере +Y.
        let one = Fixed::ONE;
        let hull = ConvexHullShape::new(&[
            Vec3::new(-one, -one, -one), Vec3::new(one, -one, -one),
            Vec3::new(one, one, -one), Vec3::new(-one, one, -one),
            Vec3::new(-one, -one, one), Vec3::new(one, -one, one),
            Vec3::new(one, one, one), Vec3::new(-one, one, one),
        ]);
        let a = body(0, hull.into(), 0.0);
        let b = body(1, SphereShape::new(Fixed::ONE).into(), 1.5);
        let m = convex_convex_manifold(&a, &b).expect("оболочка касается сферы");
        assert!(m.points[0].penetration > Fixed::ZERO);
        assert!((m.normal - Vec3::axis_y()).length_squared().to_f64() < 1e-3);
    }
}
