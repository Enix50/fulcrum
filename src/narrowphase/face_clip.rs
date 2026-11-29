//! Jolt-подобное построение многообразия для пары `ConvexHull`/`Box`.
//!
//! GJK/EPA даёт одну deepest-точку; Jolt дополнительно берёт опорные грани
//! обеих форм, отсекает грань B гранью A (`ClipPolyVsPoly`) и проецирует
//! оставшиеся точки на плоскость A вдоль оси проникновения. Так контакт не
//! прыгает между вершинами, когда EPA меняет нормаль на 1–2 ulp.
//!
//! Источник: `Jolt/Geometry/ClipPoly.h`, `Jolt/Physics/Collision/
//! ManifoldBetweenTwoFaces.cpp` (Jolt 5.5.1). Порог отсечения Jolt —
//! `mSpeculativeContactDistance + mManifoldTolerance` = 0.021 м; точки с
//! отрицательным проникновением до этого порога сохраняются, но солверу
//! передаётся обрезанный к нулю depth — так сохраняется инвариант
//! «все точки многообразия проникают».

use crate::body::Body;
use crate::narrowphase::manifold::ContactPoint;
use crate::prim::Fixed;
use crate::shapes::Shape;
use crate::vec3::Vec3;

/// ~1 мм: разброс координат вершин одной грани после поворота в Fixed.
const FACE_EPS: Fixed = Fixed::from_raw(64);
/// Порог совпадения точек при дедупликации, в квадрате (~1.5 см)².
const DEDUPE_EPS_SQ: Fixed = Fixed::from_raw(16);
/// Порог вырождения при проекции ребра на плоскость грани.
const DEGENERATE_EPS: Fixed = Fixed::from_raw(4);
/// Jolt `cMinDistanceSq` в PruneContactPoints: (1 мм)².
const MIN_DIST_SQ: Fixed = Fixed::from_f64(0.000001);
/// Jolt `mSpeculativeContactDistance + mManifoldTolerance` = 0.021 м.
const MAX_SEPARATION: Fixed = Fixed::from_f64(0.021);

#[inline]
fn to_world(body: &Body, p: Vec3) -> Vec3 {
	body.rotation.rotate_vec3(p) + body.position
}

fn dedupe(points: Vec<Vec3>) -> Vec<Vec3> {
	let mut out: Vec<Vec3> = Vec::with_capacity(points.len());
	for p in points {
		if !out.iter().any(|q| (*q - p).length_squared() <= DEDUPE_EPS_SQ) {
			out.push(p);
		}
	}
	out
}

/// Грань куба, наружная нормаль которой ближе всего к `-n` (грань B смотрит
/// на A). Порядок вершин CCW снаружи; у Jolt ровно 4 вершины.
fn box_face(body: &Body, n: Vec3) -> Vec<Vec3> {
	let h = match body.shape {
		Shape::Box(b) => b.half_extents,
		_ => return Vec::new(),
	};
	let local_n = to_local_dir(body, n);
	let mut axis = 0;
	let mut best = local_n.get(0).abs();
	for k in 1..3 {
		let d = local_n.get(k).abs();
		if d > best {
			best = d;
			axis = k;
		}
	}
	// Положительная компонента n: ближе грань с наружной нормалью −axis.
	let sign = if local_n.get(axis) >= Fixed::ZERO { -Fixed::ONE } else { Fixed::ONE };
	let normal = basis(axis) * sign;
	let u = (axis + 1) % 3;
	let v = (axis + 2) % 3;
	let center = normal * h.get(axis);
	let hu = basis(u) * h.get(u);
	let hv = basis(v) * h.get(v);
	let mut local = [
		center - hu - hv,
		center + hu - hv,
		center + hu + hv,
		center - hu + hv,
	];
	if sign < Fixed::ZERO {
		local.reverse();
	}
	local.iter().map(|p| to_world(body, *p)).collect()
}

#[inline]
fn basis(axis: usize) -> Vec3 {
	match axis {
		0 => Vec3::axis_x(),
		1 => Vec3::axis_y(),
		_ => Vec3::axis_z(),
	}
}

#[inline]
fn to_local_dir(body: &Body, dir: Vec3) -> Vec3 {
	body.rotation.conjugate().rotate_vec3(dir)
}

/// Угловая сортировка вершин в плоскости грани. Без `atan2`: comparison
/// по полуплоскости и знаку 2D-векторного произведения в Q48.16 (i128).
fn sort_ccw(points: &mut [Vec3], outward: Vec3) {
	if points.len() < 3 {
		return;
	}
	let mut centroid = Vec3::zero();
	for p in points.iter() {
		centroid = centroid + *p;
	}
	centroid = centroid / Fixed::from_int(points.len() as i64);
	let mut axis = points[0] - centroid;
	if axis.length_squared() <= DEGENERATE_EPS {
		axis = points[1] - centroid;
	}
	if axis.length_squared() <= DEGENERATE_EPS {
		return;
	}
	let u = axis.normalized();
	let v = outward.cross(u);
	let coords = |p: Vec3| {
		let d = p - centroid;
		(d.dot(u), d.dot(v))
	};
	let upper = |c: (Fixed, Fixed)| c.1 > Fixed::ZERO || (c.1 == Fixed::ZERO && c.0 >= Fixed::ZERO);
	points.sort_by(|pa, pb| {
		let a = coords(*pa);
		let b = coords(*pb);
		if upper(a) != upper(b) {
			return if upper(a) { core::cmp::Ordering::Less } else { core::cmp::Ordering::Greater };
		}
		let cross = a.0.raw() as i128 * b.1.raw() as i128 - a.1.raw() as i128 * b.0.raw() as i128;
		if cross != 0 {
			return if cross > 0 { core::cmp::Ordering::Less } else { core::cmp::Ordering::Greater };
		}
		let la = a.0.raw() as i128 * a.0.raw() as i128 + a.1.raw() as i128 * a.1.raw() as i128;
		let lb = b.0.raw() as i128 * b.0.raw() as i128 + b.1.raw() as i128 * b.1.raw() as i128;
		la.cmp(&lb)
	});
}

/// Опорная грань оболочки: вершины грани, чья нормаль лучше всего смотрит
/// по `n` (Jolt выбирает грань по min dot(normal, -n)), плюс все вершины на
/// её плоскости. Возвращает пустой набор (fallback), ребро из 2 вершин или
/// многоугольник, развёрнутый CCW относительно наружной нормали.
fn hull_face(body: &Body, n: Vec3) -> Vec<Vec3> {
	let hull = match body.shape {
		Shape::ConvexHull(h) => h,
		_ => return Vec::new(),
	};
	let world: Vec<Vec3> = hull.points().iter().map(|p| to_world(body, *p)).collect();
	let mut outward: Option<Vec3> = None;
	let mut best_dot = Fixed::from_raw(i64::MIN >> 2);
	for face in hull.faces() {
		let normal = body.rotation.rotate_vec3(face.normal);
		let d = normal.dot(n);
		if outward.is_none() || d > best_dot {
			outward = Some(normal);
			best_dot = d;
		}
	}
	let outward = outward.unwrap_or(n);
	let dmax = world.iter().map(|p| p.dot(outward))
		.fold(Fixed::from_raw(i64::MIN >> 2), |a, d| if d > a { d } else { a });
	let face = dedupe(world.into_iter().filter(|p| p.dot(outward) >= dmax - FACE_EPS).collect());
	if face.len() < 2 {
		return Vec::new();
	}
	let mut face = face;
	sort_ccw(&mut face, outward);
	face
}

/// `ClipPolyVsPlane` из Jolt: оставить часть многоугольника в отрицательной
/// полуплоскости `(origin - p)·normal < 0`. Пересечение считается в i128,
/// чтобы не потерять знак при малом знаменателе.
fn clip_vs_plane(poly: &[Vec3], origin: Vec3, normal: Vec3) -> Vec<Vec3> {
	if poly.len() < 2 {
		return Vec::new();
	}
	let mut out = Vec::with_capacity(poly.len() + 1);
	let mut e1 = poly[poly.len() - 1];
	let mut prev = (origin - e1).dot(normal).raw() as i128;
	let mut prev_inside = prev < 0;
	for &e2 in poly {
		let num = (origin - e2).dot(normal).raw() as i128;
		let mut cur_inside = num < 0;
		if cur_inside != prev_inside {
			let den = (e2 - e1).dot(normal).raw() as i128;
			if den != 0 {
				let t = ((prev << 16) / den).clamp(0, 1i128 << 16);
				out.push(e1.lerp(e2, Fixed::from_raw(t as i64)));
			} else {
				cur_inside = prev_inside;
			}
		}
		if cur_inside {
			out.push(e2);
		}
		prev = num;
		prev_inside = cur_inside;
		e1 = e2;
	}
	out
}

/// `ClipPolyVsPoly`: отсекаем вершины `to_clip` по каждой стороне `clip`.
/// Оба многоугольника CCW; `clip_normal` — наружная нормаль `clip` (n).
fn clip_vs_poly(to_clip: &[Vec3], clip: &[Vec3], clip_normal: Vec3) -> Vec<Vec3> {
	let mut src = to_clip.to_vec();
	for i in 0..clip.len() {
		let e1 = clip[i];
		let e2 = clip[(i + 1) % clip.len()];
		let plane_normal = clip_normal.cross(e2 - e1);
		let clipped = clip_vs_plane(&src, e1, plane_normal);
		if clipped.len() < 3 {
			return Vec::new();
		}
		src = clipped;
	}
	src
}

/// `ClipPolyVsEdge`: отсекаем многоугольник (грань куба) по ребру оболочки.
/// Crossing-точки проверяются на принадлежность спроектированному отрезку.
fn clip_vs_edge(poly: &[Vec3], e1: Vec3, e2: Vec3, clip_normal: Vec3) -> Vec<Vec3> {
	if poly.len() < 3 {
		return Vec::new();
	}
	let edge = e2 - e1;
	let edge_normal = clip_normal.cross(edge);
	let polygon_normal = (poly[2] - poly[0]).cross(poly[1] - poly[0]);
	let len2 = polygon_normal.length_squared();
	if len2 <= DEGENERATE_EPS {
		return Vec::new();
	}
	let project = |p: Vec3| p + polygon_normal * (polygon_normal.dot(p - poly[0]) / len2);
	let v1 = project(e1);
	let v2 = project(e2);
	let v12 = v2 - v1;
	let v12_len2 = v12.length_squared();
	if v12_len2 <= DEGENERATE_EPS {
		return Vec::new();
	}
	let mut out = Vec::with_capacity(poly.len());
	let mut prev_p = poly[poly.len() - 1];
	let mut prev = (e1 - prev_p).dot(edge_normal).raw() as i128;
	let mut prev_inside = prev < 0;
	for &cur_p in poly {
		let num = (e1 - cur_p).dot(edge_normal).raw() as i128;
		let cur_inside = num < 0;
		if cur_inside != prev_inside {
			let den = (cur_p - prev_p).dot(edge_normal).raw() as i128;
			let q = if den != 0 {
				let t = ((prev << 16) / den).clamp(0, 1i128 << 16);
				prev_p.lerp(cur_p, Fixed::from_raw(t as i64))
			} else {
				prev_p
			};
			let projection = (q - v1).dot(v12);
			if projection < Fixed::ZERO {
				out.push(v1);
			} else if projection > v12_len2 {
				out.push(v2);
			} else {
				out.push(q);
			}
		}
		prev = num;
		prev_inside = cur_inside;
		prev_p = cur_p;
	}
	out
}

/// Jolt `PruneContactPoints`: оставляет 2–4 точки, максимизирующие рычаг и
/// площадь. Все сравнения строгие — при равенстве побеждает меньший индекс.
fn prune(points: &mut Vec<ContactPoint>, origin: Vec3, n: Vec3) {
	if points.len() <= 4 {
		return;
	}
	let projected: Vec<Vec3> = points.iter()
		.map(|p| {
			let r = p.position - origin;
			r - n * r.dot(n)
		})
		.collect();
	let depth: Vec<Fixed> = points.iter().map(|p| p.penetration * p.penetration).collect();
	let weight = |i: usize| {
		projected[i].length_squared().max(MIN_DIST_SQ) * depth[i].max(MIN_DIST_SQ)
	};
	let mut p1 = 0;
	let mut val = weight(0);
	for i in 1..projected.len() {
		let w = weight(i);
		if w > val {
			val = w;
			p1 = i;
		}
	}
	let mut p2 = 1;
	val = Fixed::from_raw(i64::MIN >> 2);
	for i in 0..projected.len() {
		if i == p1 {
			continue;
		}
		let w = (projected[i] - projected[p1]).length_squared().max(MIN_DIST_SQ)
			* depth[i].max(MIN_DIST_SQ);
		if w > val {
			val = w;
			p2 = i;
		}
	}
	let perp = (projected[p2] - projected[p1]).cross(n);
	let mut p3 = None;
	let mut p4 = None;
	let mut min_val = Fixed::ZERO;
	let mut max_val = Fixed::ZERO;
	for i in 0..projected.len() {
		if i == p1 || i == p2 {
			continue;
		}
		let v = perp.dot(projected[i] - projected[p1]);
		if v < min_val {
			min_val = v;
			p3 = Some(i);
		} else if v > max_val {
			max_val = v;
			p4 = Some(i);
		}
	}
	let keep: Vec<usize> = [Some(p1), p3, Some(p2), p4].into_iter().flatten().collect();
	let saved: Vec<ContactPoint> = keep.into_iter().map(|i| points[i]).collect();
	*points = saved;
}

/// Контакты `ConvexHull`/`Box` через отсечение опорных граней. Точки лежат
/// на грани куба (поверхность B), проникновение — расстояние до плоскости
/// грани оболочки вдоль нормали. При вырождении — одна точка от EPA.
pub fn hull_box_points(a: &Body, b: &Body, n: Vec3, depth: Fixed, fallback: Vec3) -> Vec<ContactPoint> {
	let single = || vec![ContactPoint::new(fallback, depth)];
	let face = hull_face(a, n);
	let box_vertices = box_face(b, n);
	if face.len() < 2 || box_vertices.len() < 3 {
		return single();
	}
	let (clipped, plane_normal, origin) = if face.len() >= 3 {
		(
			clip_vs_poly(&box_vertices, &face, n),
			(face[1] - face[0]).cross(face[2] - face[0]),
			face[0],
		)
	} else {
		(
			clip_vs_edge(&box_vertices, face[0], face[1], n),
			(face[1] - face[0]).cross(n).cross(face[1] - face[0]),
			face[0],
		)
	};
	let mut denom = n.dot(plane_normal);
	if denom == Fixed::ZERO {
		return single();
	}
	let mut plane_normal = plane_normal;
	if denom < Fixed::ZERO {
		plane_normal = -plane_normal;
		denom = -denom;
	}
	// Jolt сохраняет точки и с отрицательным проникновением (speculative
	// contact) вплоть до `mSpeculativeContactDistance + mManifoldTolerance`.
	// Солвер уже умеет отрицательный depth, но этот путь пока обрезает его в
	// ноль: распространение speculative на hull/box — отдельный срез с
	// перепечаткой physics-golden, а не запрет на улучшение.
	let mut points: Vec<ContactPoint> = Vec::with_capacity(clipped.len());
	for p in clipped {
		let distance = (p - origin).dot(plane_normal) / denom;
		let penetration = -distance;
		if penetration < -MAX_SEPARATION {
			continue;
		}
		if points.iter().any(|c| (c.position - p).length_squared() <= DEDUPE_EPS_SQ) {
			continue;
		}
		points.push(ContactPoint::new(p, penetration.max(Fixed::ZERO)));
	}
	if points.is_empty() {
		// Кандидат на проверку `on_box_face`, как в gjk_epa: пока fallback
		// сохранён, чтобы не менять demo/hull-сцены вне текущего среза.
		return single();
	}
	prune(&mut points, a.position, n);
	points
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
	use super::*;
	use crate::body::{BodyCreationSettings, BodyId, MotionType};
	use crate::shapes::{BoxShape, ConvexHullShape};

	fn body(id: u32, shape: Shape, position: Vec3, rotation: crate::quat::Quat) -> Body {
		Body::new(
			BodyId::new(id, 0),
			&BodyCreationSettings {
				motion_type: MotionType::Static,
				position,
				rotation,
				mass: Fixed::ONE,
				shape,
				linear_velocity: Vec3::zero(),
				angular_velocity: Vec3::zero(),
				object_layer: 0,
				collision_group: CollisionGroup::INVALID,
			},
		)
	}

	fn slope() -> ConvexHullShape {
		let one = Fixed::ONE;
		ConvexHullShape::new(&[
			Vec3::new(-one, -one, Fixed::ZERO),
			Vec3::new(one, -one, Fixed::ZERO),
			Vec3::new(Fixed::ZERO, one, -one),
			Vec3::new(Fixed::ZERO, one, one),
		])
	}

	#[test]
	fn box_face_is_ccw_and_has_four_vertices() {
		let b = body(1, BoxShape::new(Vec3::splat(Fixed::ONE)).into(), Vec3::zero(), crate::quat::Quat::identity());
		let face = box_face(&b, -Vec3::axis_y());
		assert_eq!(face.len(), 4);
		assert!(face.iter().all(|p| p.y == Fixed::ONE));
		let n = (face[1] - face[0]).cross(face[2] - face[0]);
		assert_eq!(n.normalized(), Vec3::axis_y());
	}

	#[test]
	fn clip_produces_face_points_on_box_surface() {
		let a = body(0, slope().into(), Vec3::new(Fixed::ZERO, Fixed::from_f64(1.99), Fixed::ZERO), crate::quat::Quat::identity());
		let b = body(1, BoxShape::new(Vec3::splat(Fixed::ONE)).into(), Vec3::zero(), crate::quat::Quat::identity());
		let points = hull_box_points(&a, &b, -Vec3::axis_y(), Fixed::from_f64(0.01), Vec3::zero());
		assert!(!points.is_empty());
		assert!(points.len() <= 4);
		assert!(points.iter().all(|p| p.position.y == Fixed::ONE));
		assert!(points.iter().all(|p| p.penetration > Fixed::ZERO));
	}
}
