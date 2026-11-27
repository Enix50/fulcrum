//! Фаза 5: минимальный тетраэдр из четырёх точек — тот же набор, что запечён
//! в `src/assets/meshes/hull.oxms` и использован в сцене `oxide_framework`.
//! Проверяем грани, support, ray cast и посадку на плоскость без виртуального окна.

use fulcrum::{
	BodyCreationSettings, BodyId, ClosestHitCollector, ConvexHullShape, MotionType, PhysicsSystem,
	PlaneShape, Quat, Ray, Shape, Vec3,
};
use fulcrum::Fixed;

fn tetra() -> ConvexHullShape {
	ConvexHullShape::new(&[
		Vec3::new(-Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
		Vec3::new(Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, Fixed::ONE, -Fixed::ONE),
		Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE),
	])
}

#[test]
fn tetra_has_four_outward_faces() {
	let hull = tetra();
	assert_eq!(hull.points().len(), 4);
	assert_eq!(hull.faces().len(), 4, "тетраэдр обязан дать ровно 4 грани");

	let points = hull.points();
	for face in hull.faces() {
		let a = points[face.i as usize];
		let d = face.normal.dot(a);
		// Наружная нормаль: центроид и все точки, не лежащие на грани,
		// остаются в полупространстве n·p <= d.
		// 1 ulp расхождения между нормализованной нормалью и d — норма.
		let eps = Fixed::from_raw(16);
		assert!(points.iter().all(|p| face.normal.dot(*p) <= d + eps), "грань не опорная");
		assert!(face.normal.dot(Vec3::zero()) <= d, "нормаль смотрит внутрь");
	}
}

#[test]
fn tetra_support_matches_vertices() {
	let shape: Shape = tetra().into();
	assert_eq!(shape.convex_support(Vec3::axis_x()), Some(Vec3::new(Fixed::ONE, -Fixed::ONE, Fixed::ZERO)));
	assert_eq!(shape.convex_support(-Vec3::axis_z()), Some(Vec3::new(Fixed::ZERO, Fixed::ONE, -Fixed::ONE)));
	assert_eq!(shape.convex_support(Vec3::axis_z()), Some(Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE)));
	// Нулевое направление: детерминированная первая точка.
	assert_eq!(shape.convex_support(Vec3::zero()), Some(tetra().points()[0]));
}

#[test]
fn tetra_ray_hits_a_sloped_face() {
	let mut collector = ClosestHitCollector::default();
	let ray = Ray::new(Vec3::new(Fixed::ZERO, Fixed::from_int(5), Fixed::ZERO), -Vec3::axis_y(), Fixed::from_int(10));
	Shape::ConvexHull(tetra()).cast_ray(BodyId::INVALID, Vec3::zero(), Quat::identity(), ray, &mut collector);
	let hit = collector.hit.expect("луч сверху должен попасть в грань тетраэдра");
	assert!(hit.distance > Fixed::ZERO && hit.distance < Fixed::from_int(5));
	assert!(hit.normal.y > Fixed::ZERO, "нормаль верхней грани смотрит вверх");
}

fn settle_once() -> (Fixed, u64) {
	let mut world = PhysicsSystem::new();
	let ground = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::zero(),
		mass: Fixed::ONE,
		shape: Some(PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into()),
		..Default::default()
	});
	let hull = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(6), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: Some(tetra().into()),
		..Default::default()
	});
	assert_ne!(ground, hull);
	for _ in 0..400 {
		world.step();
	}
	let y = world.bodies.get(hull).position.y;
	(y, world.state_hash())
}

#[test]
fn tetra_rests_on_plane_without_falling_through() {
	let (y, hash) = settle_once();
	assert!(y > Fixed::from_int(1), "тетраэдр провалился сквозь плоскость: y={}", y.to_f64());
	assert!(y < Fixed::from_int(3), "тетраэдр не упал: y={}", y.to_f64());

	// Два прогона одной сцены — одни биты.
	let (y2, hash2) = settle_once();
	assert_eq!(y, y2);
	assert_eq!(hash, hash2);
}
