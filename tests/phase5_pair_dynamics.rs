//! Фаза 5: динамические регрессии для пар, которые ранее проверялись только
//! posed-вызовом `dispatch.collide`. Проверяем покой на опоре, отсутствие
//! переполнения Fixed и бит-детерминизм двух прогонов.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, Fixed, MotionType, PhysicsSystem, PlaneShape,
	Shape, SphereShape, Vec3,
};

fn add(world: &mut PhysicsSystem, motion: MotionType, position: Vec3, shape: Shape) -> BodyId {
	world.create_body(&BodyCreationSettings {
		motion_type: motion,
		position,
		mass: Fixed::ONE,
		shape: shape,
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	})
}

fn floor(world: &mut PhysicsSystem) -> BodyId {
	add(
		world,
		MotionType::Static,
		Vec3::zero(),
		PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
	)
}

/// Прогон сцены: `setup` создаёт тела, возвращая id «верхнего» тела и его
/// ожидаемую высоту центра после 400 тиков.
fn settle(
	setup: fn(&mut PhysicsSystem) -> (BodyId, f64),
	verbose: bool,
) -> (u64, f64, f64, f64) {
	fulcrum::prim::reset_overflow_count();
	let mut world = PhysicsSystem::new();
	floor(&mut world);
	let (body, expected_y) = setup(&mut world);
	for step in 0..400 {
		world.step();
		if verbose && (step == 0 || step == 399) {
			let b = world.bodies.get(body);
			println!("шаг {step}: y={} v²={}", b.position.y.to_f64(), b.motion.unwrap().linear_velocity.length_squared().to_f64());
		}
	}
	assert_eq!(fulcrum::prim::overflow_count(), 0, "переполнение Fixed в покое");
	let b = world.bodies.get(body);
	let v2 = b.motion.unwrap().linear_velocity.length_squared().to_f64();
	(world.state_hash(), b.position.y.to_f64(), v2, expected_y)
}

fn check(name: &str, setup: fn(&mut PhysicsSystem) -> (BodyId, f64)) {
	let (hash, y, v2, expected_y) = settle(setup, true);
	let (hash2, _, _, _) = settle(setup, false);
	assert_eq!(hash, hash2, "{name}: два прогона разошлись в битах");
	assert!((y - expected_y).abs() < 0.1, "{name}: упал/взлетел, y={y}, ждали {expected_y}");
	assert!(v2 < 1e-6, "{name}: не спит после 400 тиков, v²={v2}");
}

fn box_on_sphere(world: &mut PhysicsSystem) -> (BodyId, f64) {
	let sphere = add(
		world,
		MotionType::Dynamic,
		Vec3::new(Fixed::ZERO, Fixed::from_f64(2.5), Fixed::ZERO),
		SphereShape::new(Fixed::ONE).into(),
	);
	let b = add(
		world,
		MotionType::Dynamic,
		Vec3::new(Fixed::ZERO, Fixed::from_int(6), Fixed::ZERO),
		BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
	);
	let _ = sphere;
	(b, 3.0)
}

fn sphere_on_sphere(world: &mut PhysicsSystem) -> (BodyId, f64) {
	let lower = add(
		world,
		MotionType::Dynamic,
		Vec3::new(Fixed::ZERO, Fixed::from_f64(2.5), Fixed::ZERO),
		SphereShape::new(Fixed::ONE).into(),
	);
	let upper = add(
		world,
		MotionType::Dynamic,
		Vec3::new(Fixed::ZERO, Fixed::from_int(5), Fixed::ZERO),
		SphereShape::new(Fixed::from_f64(0.5)).into(),
	);
	let _ = lower;
	(upper, 2.5)
}

fn box_on_plane(world: &mut PhysicsSystem) -> (BodyId, f64) {
	let b = add(
		world,
		MotionType::Dynamic,
		Vec3::new(Fixed::ZERO, Fixed::from_int(4), Fixed::ZERO),
		BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
	);
	(b, 1.0)
}

#[test]
fn box_sphere_pair_settles_instead_of_launching() {
	check("box/sphere", box_on_sphere);
}

#[test]
fn sphere_sphere_pair_settles_instead_of_launching() {
	check("sphere/sphere", sphere_on_sphere);
}

#[test]
fn box_plane_pair_settles_instead_of_falling_through() {
	check("box/plane", box_on_plane);
}
