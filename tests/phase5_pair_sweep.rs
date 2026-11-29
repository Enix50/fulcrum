//! Фаза 5: параметрический sweep по всем 15 уникальным парам форм.
//! Каждая пара прогоняется 300 тиков с кэшем контактов: проверяем, что тело
//! не вылетает за пределы сцены, не даёт переполнения Fixed и что два
//! прогона бит-совпадают. Это дополняет posed-тесты dispatch из Фаз 3/4/5.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, CapsuleShape, ConvexHullShape, Fixed, MotionType,
	PhysicsSystem, PlaneShape, Shape, ShapeType, SphereShape, Vec3,
};

const PAIRS: [(ShapeType, ShapeType); 15] = [
	(ShapeType::Box, ShapeType::Box),
	(ShapeType::Box, ShapeType::Sphere),
	(ShapeType::Box, ShapeType::Plane),
	(ShapeType::Box, ShapeType::Capsule),
	(ShapeType::Box, ShapeType::ConvexHull),
	(ShapeType::Sphere, ShapeType::Sphere),
	(ShapeType::Sphere, ShapeType::Plane),
	(ShapeType::Sphere, ShapeType::Capsule),
	(ShapeType::Sphere, ShapeType::ConvexHull),
	(ShapeType::Plane, ShapeType::Plane),
	(ShapeType::Plane, ShapeType::Capsule),
	(ShapeType::Plane, ShapeType::ConvexHull),
	(ShapeType::Capsule, ShapeType::Capsule),
	(ShapeType::Capsule, ShapeType::ConvexHull),
	(ShapeType::ConvexHull, ShapeType::ConvexHull),
];

fn hull() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

fn shape(t: ShapeType) -> Shape {
	match t {
		ShapeType::Box => BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
		ShapeType::Sphere => SphereShape::new(Fixed::ONE).into(),
		ShapeType::Plane => PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
		ShapeType::Capsule => CapsuleShape::new(Fixed::HALF, Fixed::HALF).into(),
		ShapeType::ConvexHull => hull().into(),
		ShapeType::StaticCompound => panic!("sweepOldTypes: compound не входит в старые 15 пар"),
		ShapeType::Mesh | ShapeType::HeightField | ShapeType::Triangle => {
			panic!("sweepOldTypes: новые статические формы не входят в старые 15 пар")
		}
	}
}

fn add(world: &mut PhysicsSystem, t: ShapeType, motion: MotionType, y: f64) -> BodyId {
	world.create_body(&BodyCreationSettings {
		motion_type: motion,
		position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: shape(t),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	})
}

/// Плоскость — всегда неподвижный пол; вторая плоскость пары просто ещё один
/// пол и не создаёт контакта (dispatch возвращает `no_contact`).
fn run(pair: (ShapeType, ShapeType)) -> (u64, f64, f64) {
	fulcrum::prim::reset_overflow_count();
	let mut world = PhysicsSystem::new();
	let (ta, tb) = pair;
	let floor = add(&mut world, ShapeType::Plane, MotionType::Static, 0.0);
	let a = if ta == ShapeType::Plane { floor } else { add(&mut world, ta, MotionType::Dynamic, 2.0) };
	let b = if tb == ShapeType::Plane { floor } else { add(&mut world, tb, MotionType::Dynamic, 5.0) };
	for _ in 0..300 {
		world.step();
	}
	assert_eq!(fulcrum::prim::overflow_count(), 0, "переполнение Fixed в паре {ta:?}/{tb:?}");
	let mut max_speed_sq = 0.0f64;
	for id in [a, b] {
		let body = world.bodies.get(id);
		if let Some(m) = body.motion {
			let v2 = m.linear_velocity.length_squared().to_f64();
			if v2 > max_speed_sq { max_speed_sq = v2; }
			assert!(body.position.y.to_f64() > -5.0 && body.position.y.to_f64() < 20.0,
				"{ta:?}/{tb:?}: тело улетело, y={}", body.position.y.to_f64());
		}
	}
	(world.state_hash(), max_speed_sq, world.bodies.get(b).position.y.to_f64())
}

#[test]
fn all_fifteen_pairs_are_temporally_stable_and_bit_deterministic() {
	for pair in PAIRS {
		let (hash, speed_sq, y) = run(pair);
		let (hash2, _, _) = run(pair);
		assert_eq!(hash, hash2, "пара {:?}/{:?}: два прогона разошлись", pair.0, pair.1);
		assert!(speed_sq < 25.0,
			"пара {:?}/{:?}: всплеск скорости v²={speed_sq}, y={y}", pair.0, pair.1);
	}
}
