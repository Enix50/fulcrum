//! Фаза 5: минимальный тетраэдр из четырёх точек — тот же набор, что запечён
//! в `src/assets/meshes/hull.oxms` и использован в сцене `oxide_framework`.
//! Проверяем грани, support, ray cast и посадку на плоскость без виртуального окна.

use fulcrum::CollisionGroup;
use fulcrum::{
	Body, BodyCreationSettings, BodyId, ClosestHitCollector, ConvexHullShape, MotionType,
	PhysicsSystem, PlaneShape, Quat, Ray, Shape, SphereShape, StaticCompoundStore, Vec3,
};
use fulcrum::convex_convex_manifold;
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
	Shape::ConvexHull(tetra()).cast_ray(
		&StaticCompoundStore::new(),
		BodyId::INVALID,
		Vec3::zero(),
		Quat::identity(),
		ray,
		&mut collector,
	);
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
		shape: PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let hull = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(6), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: tetra().into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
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

/// Контакт general-пути обязан лежать на поверхности тела, а не посередине
/// между опорными точками: середина даёт неверные рычаги и «выбрасывает» тела
/// при угловых столкновениях.
#[test]
fn sphere_hull_contact_lies_on_sphere_surface() {
	let center = Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO);
	let hull = Body::new(
		BodyId::new(0, 0),
		&BodyCreationSettings {
			position: Vec3::new(Fixed::from_f64(-1.2), Fixed::from_int(2), Fixed::from_f64(-1.2)),
			mass: Fixed::ONE,
			shape: tetra().into(),
			motion_type: MotionType::Static,
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		},
	);
	let sphere = Body::new(
		BodyId::new(1, 0),
		&BodyCreationSettings {
			position: center,
			mass: Fixed::ONE,
			shape: SphereShape::new(Fixed::ONE).into(),
			motion_type: MotionType::Static,
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		},
	);
	let manifold = convex_convex_manifold(&hull, &sphere).expect("контакт");
	let radius_sq = (manifold.points[0].position - center).length_squared();
	assert!((radius_sq.to_f64() - 1.0).abs() < 1e-3, "точка контакта не на поверхности сферы: {}", radius_sq.to_f64());
}

/// Сцена пользователя: сфера падает между рассыпанными тетраэдрами. После
/// удара она не должна получать «кик» от углового контакта.
#[test]
fn sphere_landing_among_tetrahedra_is_not_launched() {
	let mut world = PhysicsSystem::new();
	world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		shape: PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into(),
		position: Vec3::zero(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	for (x, z) in [(-1.2, -1.2), (1.2, -1.2), (-1.2, 1.2), (1.2, 1.2)] {
		world.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(2.0), Fixed::from_f64(z)),
			mass: Fixed::ONE,
			shape: tetra().into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		});
	}
	let sphere = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(10), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: SphereShape::new(Fixed::ONE).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let mut max_speed_sq = Fixed::ZERO;
	for step in 0..700 {
		world.step();
		if step < 180 {
			continue;
		}
		let v = world.bodies.get(sphere).motion.unwrap().linear_velocity;
		if v.length_squared() > max_speed_sq {
			max_speed_sq = v.length_squared();
		}
	}
	// До исправления точки-середины пик был ~7 (м/с)²; теперь < 0.2.
	assert!(max_speed_sq < Fixed::from_f64(0.2), "сферу подбросило угловым контактом: {}", max_speed_sq.to_f64());
}
