//! ShapeCast v1: аналитический sweep сферы по sphere/box/plane.
//!
//! Jolt 5.7 не регистрирует отдельные cast-функции для sphere/box — все пары
//! выпуклых форм идут через `ConvexShape::sCastConvexVsConvex` и GJK/EPA
//! (`ConvexShape.cpp:257-313`, `:558-563`). Здесь делается узкий аналитический
//! срез: sphere/sphere — квадратное уравнение, sphere/plane — подпись,
//! sphere/box — conservative advancement по ближайшей точке OBB. Это даёт ту же
//! семантику `fraction` и `penetration_depth`, что у Jolt
//! (`ShapeCast.h:115-174`), но без sweeping GJK/EPA.
//!
//! Ограничение первого среза: cast-форма — только сфера, цель — только
//! sphere/box/plane без sub-shape. Mesh/hull/capsule и фасад `CollideShape`
//! остаются за рамками.

use crate::aabox::AABox;
use crate::body::{Body, BodyId};
use crate::narrowphase::util::box_half;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::shapes::{PlaneShape, Shape, SphereShape};
use crate::vec3::Vec3;

/// cast сферы: `position` — центр в момент `fraction = 0`, `direction` — полный
/// переход до `fraction = 1` (как в Jolt `ShapeCast::mDirection`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeCast {
	pub shape: SphereShape,
	pub position: Vec3,
	pub direction: Vec3,
}

impl ShapeCast {
	#[inline]
	pub fn new(shape: SphereShape, position: Vec3, direction: Vec3) -> Self {
		Self { shape, position, direction }
	}

	#[inline]
	pub fn point_at(&self, fraction: Fixed) -> Vec3 {
		self.position + self.direction * fraction
	}

	/// Объём, который надо проверить broad phase: объединение AABB в начале и
	/// в конце cast.
	#[inline]
	pub fn world_bounds(&self) -> AABox {
		let start = self.shape.world_bounds(self.position, Quat::identity());
		let end = self.shape.world_bounds(self.point_at(Fixed::ONE), Quat::identity());
		AABox::new(start.min.min(end.min), start.max.max(end.max))
	}
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeCastSettings {
	/// Как Jolt `EBackFaceMode::IgnoreBackFaces` по умолчанию.
	pub ignore_back_faces: bool,
}

impl Default for ShapeCastSettings {
	#[inline]
	fn default() -> Self {
		Self { ignore_back_faces: true }
	}
}

/// Результат cast. `penetration_axis` направлен от cast-формы к целевой,
/// `penetration_depth > 0` только при старте внутри цели (`fraction == 0`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeCastResult {
	pub fraction: Fixed,
	pub point_on_1: Vec3,
	pub point_on_2: Vec3,
	pub penetration_axis: Vec3,
	pub penetration_depth: Fixed,
	pub body_id: BodyId,
	pub is_back_face_hit: bool,
}

impl ShapeCastResult {
	/// Jolt `ShapeCastResult::GetEarlyOutFraction` (`ShapeCast.h:141`):
	/// при начальном проникновении более глубокие hit'ы идут первыми.
	#[inline]
	pub fn early_out_fraction(&self) -> Fixed {
		if self.fraction > Fixed::ZERO {
			self.fraction
		} else {
			-self.penetration_depth
		}
	}
}

/// Jolt-паттерн `CastShapeCollector`: `false` из `add_hit` останавливает обход.
pub trait ShapeCastCollector {
	fn add_hit(&mut self, hit: ShapeCastResult) -> bool;

	/// Текущий лучший hit; narrow phase отсекает более далёкие результаты.
	#[inline]
	fn early_out_fraction(&self) -> Fixed {
		Fixed::MAX
	}
}

impl<F: FnMut(ShapeCastResult) -> bool> ShapeCastCollector for F {
	#[inline]
	fn add_hit(&mut self, hit: ShapeCastResult) -> bool {
		self(hit)
	}
}

#[derive(Default)]
pub struct AnyShapeCastCollector {
	pub hit: Option<ShapeCastResult>,
}

impl ShapeCastCollector for AnyShapeCastCollector {
	#[inline]
	fn add_hit(&mut self, hit: ShapeCastResult) -> bool {
		self.hit = Some(hit);
		false
	}

	#[inline]
	fn early_out_fraction(&self) -> Fixed {
		self.hit.as_ref().map_or(Fixed::MAX, ShapeCastResult::early_out_fraction)
	}
}

#[derive(Default)]
pub struct ClosestShapeCastCollector {
	pub hit: Option<ShapeCastResult>,
}

impl ShapeCastCollector for ClosestShapeCastCollector {
	#[inline]
	fn add_hit(&mut self, hit: ShapeCastResult) -> bool {
		if self.hit.map_or(true, |best| {
			hit.early_out_fraction() < best.early_out_fraction()
		}) {
			self.hit = Some(hit);
		}
		true
	}

	#[inline]
	fn early_out_fraction(&self) -> Fixed {
		self.hit.as_ref().map_or(Fixed::MAX, ShapeCastResult::early_out_fraction)
	}
}

#[inline]
fn accepted(result: ShapeCastResult, early_out: Fixed) -> Option<ShapeCastResult> {
	(result.early_out_fraction() < early_out).then_some(result)
}

fn overlap_normal(from: Vec3, fallback: Vec3) -> Vec3 {
	let len = from.length();
	if len > Fixed::EPSILON { from / len } else { fallback }
}

/// Sphere vs sphere: сумма радиусов — сфера радиуса `r1 + r2`, solve по
/// квадратному уравнению `|c0 + t·d|² = R²`.
pub fn cast_sphere_vs_sphere(
	cast: &ShapeCast,
	center: Vec3,
	radius: Fixed,
	body_id: BodyId,
	early_out: Fixed,
) -> Option<ShapeCastResult> {
	let r_cast = cast.shape.radius;
	let r_sum = r_cast + radius;
	let c0 = cast.position - center;
	let c2 = c0.length_squared();
	let d2 = cast.direction.length_squared();
	let fallback = if center.x >= cast.position.x { Vec3::axis_x() } else { -Vec3::axis_x() };

	if c2 <= r_sum * r_sum {
		let depth = r_sum - c2.sqrt();
		let n = overlap_normal(center - cast.position, fallback);
		return accepted(
			ShapeCastResult {
				fraction: Fixed::ZERO,
				point_on_1: cast.position + n * r_cast,
				point_on_2: center - n * radius,
				penetration_axis: n,
				penetration_depth: depth,
				body_id,
				is_back_face_hit: false,
			},
			early_out,
		);
	}
	if d2 <= Fixed::EPSILON || c0.dot(cast.direction) >= Fixed::ZERO {
		return None;
	}
	let b = c0.dot(cast.direction);
	let disc = b * b - d2 * (c2 - r_sum * r_sum);
	if disc < Fixed::ZERO {
		return None;
	}
	// b уже половина коэффициента при t: знаменатель d2, а не 2·d2.
	let t = (-b - disc.sqrt()) / d2;
	if t < Fixed::ZERO || t > Fixed::ONE {
		return None;
	}
	let hit_center = cast.point_at(t);
	let n = overlap_normal(center - hit_center, fallback);
	accepted(
		ShapeCastResult {
			fraction: t,
			point_on_1: hit_center + n * r_cast,
			point_on_2: center - n * radius,
			penetration_axis: n,
			penetration_depth: Fixed::ZERO,
			body_id,
			is_back_face_hit: false,
		},
		early_out,
	)
}

/// Sphere vs plane (полупространство `dot(n, p) + c <= 0`). Повторяет логику
/// `PlaneShape::sCastConvexVsPlane` (`PlaneShape.cpp:283-371`) для сферы.
pub fn cast_sphere_vs_plane(
	cast: &ShapeCast,
	plane: PlaneShape,
	position: Vec3,
	rotation: Quat,
	body_id: BodyId,
	settings: ShapeCastSettings,
	early_out: Fixed,
) -> Option<ShapeCastResult> {
	let (n, c) = plane.world_plane(position, rotation);
	let r = cast.shape.radius;
	let signed = cast.position.dot(n) + c;
	let dot = cast.direction.dot(n);
	let back_face = dot > Fixed::ZERO;

	if signed <= r {
		if back_face && settings.ignore_back_faces {
			return None;
		}
		return accepted(
			ShapeCastResult {
				fraction: Fixed::ZERO,
				point_on_1: cast.position - n * r,
				point_on_2: cast.position - n * signed,
				penetration_axis: -n,
				penetration_depth: r - signed,
				body_id,
				is_back_face_hit: back_face,
			},
			early_out,
		);
	}
	if dot >= Fixed::ZERO {
		return None;
	}
	let t = (signed - r) / -dot;
	if t < Fixed::ZERO || t > Fixed::ONE {
		return None;
	}
	let hit_center = cast.point_at(t);
	accepted(
		ShapeCastResult {
			fraction: t,
			point_on_1: hit_center - n * r,
			point_on_2: hit_center - n * r,
			penetration_axis: -n,
			penetration_depth: Fixed::ZERO,
			body_id,
			is_back_face_hit: false,
		},
		early_out,
	)
}

#[inline]
fn clamp_to_box(p: Vec3, half: Vec3) -> Vec3 {
	Vec3::new(
		p.x.clamp(-half.x, half.x),
		p.y.clamp(-half.y, half.y),
		p.z.clamp(-half.z, half.z),
	)
}

/// Наибольшая грань, нарушу которую ближе всего центр внутри box; tie-break
/// x → y → z такой же, как в `sphere_box_manifold`.
#[inline]
fn nearest_face_out(p: Vec3, half: Vec3) -> Vec3 {
	let dist = [half.x - p.x.abs(), half.y - p.y.abs(), half.z - p.z.abs()];
	let axis = if dist[0] <= dist[1] && dist[0] <= dist[2] {
		0
	} else if dist[1] <= dist[2] {
		1
	} else {
		2
	};
	match axis {
		0 => Vec3::new(if p.x >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE }, Fixed::ZERO, Fixed::ZERO),
		1 => Vec3::new(Fixed::ZERO, if p.y >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE }, Fixed::ZERO),
		_ => Vec3::new(Fixed::ZERO, Fixed::ZERO, if p.z >= Fixed::ZERO { Fixed::ONE } else { -Fixed::ONE }),
	}
}

fn sphere_box_result(
	cast: &ShapeCast,
	local_center: Vec3,
	half: Vec3,
	body: &Body,
	fraction: Fixed,
	depth: Fixed,
	body_id: BodyId,
) -> ShapeCastResult {
	let closest = clamp_to_box(local_center, half);
	let delta = local_center - closest;
	let n_local = if delta.length_squared() > Fixed::EPSILON {
		delta / delta.length()
	} else {
		nearest_face_out(local_center, half)
	};
	// delta направлен от box к сфере, а ось контакта — от сферы к box.
	let to_box = -n_local;
	let r = cast.shape.radius;
	let point_local = local_center + to_box * r;
	ShapeCastResult {
		fraction,
		point_on_1: body.position + body.rotation.rotate_vec3(point_local),
		point_on_2: body.position + body.rotation.rotate_vec3(closest),
		penetration_axis: body.rotation.rotate_vec3(to_box),
		penetration_depth: depth,
		body_id,
		is_back_face_hit: false,
	}
}

/// Sphere vs ориентированный box. Conservative advancement: расстояние от
/// центра сферы до box — выпуклая функция, касательная в текущей точке даёт
/// безопасный шаг к первому касанию. При начальном проникновении используется
/// та же нормаль, что в `sphere_box_manifold`.
pub fn cast_sphere_vs_box(
	cast: &ShapeCast,
	body: &Body,
	early_out: Fixed,
) -> Option<ShapeCastResult> {
	let r = cast.shape.radius;
	let half = box_half(body);
	let inv = body.rotation.conjugate();
	let start = inv.rotate_vec3(cast.position - body.position);
	let dir = inv.rotate_vec3(cast.direction);

	let delta0 = start - clamp_to_box(start, half);
	let d0 = delta0.length();
	if d0 <= r {
		let center_inside = d0 <= Fixed::EPSILON;
		let (depth, to_box) = if center_inside {
			let out = nearest_face_out(start, half);
			let face_dist = match out.x != Fixed::ZERO {
				true => half.x - start.x.abs(),
				false if out.y != Fixed::ZERO => half.y - start.y.abs(),
				false => half.z - start.z.abs(),
			};
			(r + face_dist, out)
		} else {
			(r - d0, -delta0 / d0)
		};
		let result = ShapeCastResult {
			fraction: Fixed::ZERO,
			point_on_1: body.position
				+ body.rotation.rotate_vec3(start + to_box * r),
			point_on_2: body.position
				+ body.rotation.rotate_vec3(if center_inside {
					start + to_box * (match to_box.x != Fixed::ZERO {
						true => half.x - start.x.abs(),
						false if to_box.y != Fixed::ZERO => half.y - start.y.abs(),
						false => half.z - start.z.abs(),
					})
				} else {
					clamp_to_box(start, half)
				}),
			penetration_axis: body.rotation.rotate_vec3(to_box),
			penetration_depth: depth,
			body_id: body.id,
			is_back_face_hit: false,
		};
		return accepted(result, early_out);
	}
	if dir.length_squared() <= Fixed::EPSILON {
		return None;
	}

	// 8 ulp ≈ 1.2e-4 m: уровень Jolt-тестовых 1e-4. Более мелкий порог в Q16
	// застревает: `dist / approach` округляется вниз до нуля.
	const TOL: Fixed = Fixed::from_raw(8);
	const STEPS: usize = 64;
	let mut t = Fixed::ZERO;
	for _ in 0..STEPS {
		let center = start + dir * t;
		let closest = clamp_to_box(center, half);
		let delta = center - closest;
		let distance = delta.length();
		let dist = distance - r;
		if dist <= TOL {
			let bounded = t.clamp(Fixed::ZERO, Fixed::ONE);
			return accepted(
				sphere_box_result(cast, start + dir * bounded, half, body, bounded, Fixed::ZERO, body.id),
				early_out,
			);
		}
		if distance <= Fixed::ZERO {
			return None;
		}
		let approach = -(delta / distance).dot(dir);
		if approach <= Fixed::EPSILON {
			return None;
		}
		let step = dist / approach;
		if step <= Fixed::ZERO {
			return None;
		}
		t += step;
		if t > Fixed::ONE {
			return None;
		}
	}
	None
}

/// Наибольшая часть фасада: sweep сферы по телу. Первый срез поддерживает
/// только sphere/box/plane; остальные формы пропускаются (TODO(phase6)).
pub fn cast_sphere_vs_body(
	cast: &ShapeCast,
	body: &Body,
	settings: ShapeCastSettings,
	early_out: Fixed,
) -> Option<ShapeCastResult> {
	match body.shape {
		Shape::Sphere(s) => cast_sphere_vs_sphere(cast, body.position, s.radius, body.id, early_out),
		Shape::Box(_) => cast_sphere_vs_box(cast, body, early_out),
		Shape::Plane(p) => {
			cast_sphere_vs_plane(cast, p, body.position, body.rotation, body.id, settings, early_out)
		}
		_ => None,
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	fn near(a: Fixed, b: f64, tol: f64) {
		assert!(
			(a.to_f64() - b).abs() <= tol,
			"expected {b} ± {tol}, got {}",
			a.to_f64()
		);
	}

	#[test]
	fn sphere_sphere_face_and_overlap_match_jolt_semantics() {
		let target = SphereShape::new(Fixed::ONE);
		let cast = ShapeCast::new(
			SphereShape::new(Fixed::from_f64(0.5)),
			Vec3::new(Fixed::from_int(-5), Fixed::ZERO, Fixed::ZERO),
			Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
		);
		let id = BodyId::new(0, 0);
		let hit = cast_sphere_vs_sphere(&cast, Vec3::zero(), target.radius, id, Fixed::MAX).unwrap();
		near(hit.fraction, 0.35, 1e-5);
		assert_eq!(hit.penetration_axis, Vec3::axis_x());
		near(hit.point_on_1.x, -1.0, 1e-4);

		let overlap = ShapeCast::new(
			SphereShape::new(Fixed::from_f64(0.5)),
			Vec3::new(Fixed::from_f64(0.5), Fixed::ZERO, Fixed::ZERO),
			Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
		);
		let hit = cast_sphere_vs_sphere(&overlap, Vec3::zero(), target.radius, id, Fixed::MAX).unwrap();
		assert_eq!(hit.fraction, Fixed::ZERO);
		near(hit.penetration_depth, 1.0, 1e-5);
		assert_eq!(hit.penetration_axis, -Vec3::axis_x());
	}

	#[test]
	fn sphere_plane_hit_and_backface_policy() {
		let id = BodyId::new(0, 0);
		let plane = PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100));
		let cast = ShapeCast::new(
			SphereShape::new(Fixed::from_f64(0.5)),
			Vec3::new(Fixed::ZERO, Fixed::from_int(5), Fixed::ZERO),
			Vec3::new(Fixed::ZERO, Fixed::from_int(-10), Fixed::ZERO),
		);
		let hit = cast_sphere_vs_plane(
			&cast, plane, Vec3::zero(), Quat::identity(), id,
			ShapeCastSettings::default(), Fixed::MAX,
		)
		.unwrap();
		near(hit.fraction, 0.45, 1e-5);
		assert_eq!(hit.penetration_axis, -Vec3::axis_y());
		near(hit.point_on_2.y, 0.0, 1e-4);

		let inside = ShapeCast::new(
			SphereShape::new(Fixed::from_f64(0.5)),
			Vec3::new(Fixed::ZERO, Fixed::from_f64(-0.2), Fixed::ZERO),
			Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO),
		);
		assert!(cast_sphere_vs_plane(
			&inside, plane, Vec3::zero(), Quat::identity(), id,
			ShapeCastSettings::default(), Fixed::MAX,
		)
		.is_none());
		let hit = cast_sphere_vs_plane(
			&inside, plane, Vec3::zero(), Quat::identity(), id,
			ShapeCastSettings { ignore_back_faces: false }, Fixed::MAX,
		)
		.unwrap();
		assert!(hit.is_back_face_hit);
		near(hit.penetration_depth, 0.7, 1e-5);
	}

	#[test]
	fn sphere_box_face_and_corner_hits() {
		let body = Body::new(
			BodyId::new(0, 0),
			&crate::body::BodyCreationSettings {
				motion_type: crate::body::MotionType::Static,
				position: Vec3::zero(),
				rotation: Quat::identity(),
				shape: crate::shapes::BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
				linear_velocity: Vec3::zero(),
				angular_velocity: Vec3::zero(),
				mass: Fixed::ONE,
				object_layer: 0,
				collision_group: crate::collision_filter::CollisionGroup::INVALID,
			},
		);
		let face = ShapeCast::new(
			SphereShape::new(Fixed::from_f64(0.5)),
			Vec3::new(Fixed::from_int(-5), Fixed::ZERO, Fixed::ZERO),
			Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
		);
		let hit = cast_sphere_vs_box(&face, &body, Fixed::MAX).unwrap();
		near(hit.fraction, 0.35, 1e-5);
		near(hit.penetration_axis.x, 1.0, 1e-3);
		near(hit.point_on_2.x, -1.0, 1e-4);

		let corner = ShapeCast::new(
			SphereShape::new(Fixed::ONE),
			Vec3::new(Fixed::from_int(-5), Fixed::from_int(-5), Fixed::ZERO),
			Vec3::new(Fixed::from_int(10), Fixed::from_int(10), Fixed::ZERO),
		);
		let hit = cast_sphere_vs_box(&corner, &body, Fixed::MAX).unwrap();
		near(hit.fraction, (4.0 - 1.0 / 2.0f64.sqrt()) / 10.0, 1e-3);
		near(hit.point_on_2.x, -1.0, 1e-3);
		near(hit.point_on_2.y, -1.0, 1e-3);
	}
}
