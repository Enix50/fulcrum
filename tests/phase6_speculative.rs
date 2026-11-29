//! Фаза 6, первый срез: Jolt-style speculative contacts включены в `step()`.
//! Разделённая sphere/box-пара получает отрицательную `penetration`, а
//! солвер ограничивает сближение до `gap / FIXED_DT`.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
	sphere_box_manifold, sphere_box_manifold_with_margin, Body, BodyCreationSettings, BodyId,
	BoxShape, Fixed, MotionType, PhysicsSystem, SphereShape, Vec3,
};

const WALL_HALF_Y: f64 = 0.01;
const SPHERE_RADIUS: f64 = 0.1;
const GAP: f64 = 0.018;

fn make_world(velocity_y: f64) -> (PhysicsSystem, BodyId) {
	let mut world = PhysicsSystem::new();

	let wall = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::zero(),
		shape: BoxShape::new(Vec3::new(
			Fixed::ONE,
			Fixed::from_f64(WALL_HALF_Y),
			Fixed::ONE,
		))
		.into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});

	let sphere = world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		// id стены = 0, id сферы = 1: в паре box/sphere проверяем swap-ветку.
		position: Vec3::new(
			Fixed::ZERO,
			Fixed::from_f64(WALL_HALF_Y + SPHERE_RADIUS + GAP),
			Fixed::ZERO,
		),
		linear_velocity: Vec3::new(Fixed::ZERO, Fixed::from_f64(velocity_y), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: SphereShape::new(Fixed::from_f64(SPHERE_RADIUS)).into(),
		rotation: Quat::identity(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});

	assert_eq!(wall.index(), 0);
	assert_eq!(sphere.index(), 1);
	(world, sphere)
}

fn run_speculative(velocity_y: f64) -> (u64, Fixed, Fixed) {
	let (mut world, sphere) = make_world(velocity_y);
	world.step();
	let body = world.bodies.get(sphere);
	let vy = body.motion.as_ref().expect("динамическая сфера без motion").linear_velocity.y;
	(world.state_hash(), body.position.y, vy)
}

#[test]
fn separated_sphere_box_emits_negative_penetration() {
	let sphere = Body::new(
		BodyId::new(1, 0),
		&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: Vec3::new(
				Fixed::ZERO,
				Fixed::from_f64(WALL_HALF_Y + SPHERE_RADIUS + GAP),
				Fixed::ZERO,
			),
			mass: Fixed::ONE,
			shape: SphereShape::new(Fixed::from_f64(SPHERE_RADIUS)).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		},
	);
	let wall = Body::new(
		BodyId::new(0, 0),
		&BodyCreationSettings {
			motion_type: MotionType::Static,
			shape: BoxShape::new(Vec3::new(
				Fixed::ONE,
				Fixed::from_f64(WALL_HALF_Y),
				Fixed::ONE,
			))
			.into(),
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		},
	);

	assert!(sphere_box_manifold(&sphere, &wall).is_none());
	let m = sphere_box_manifold_with_margin(&sphere, &wall, Fixed::from_f64(0.02)).unwrap();
	assert!(m.points[0].penetration < Fixed::ZERO);
	assert_eq!(m.normal.x, Fixed::ZERO);
	assert_eq!(m.normal.z, Fixed::ZERO);
	assert!(
		(m.normal.y + Fixed::ONE).abs() <= Fixed::from_f64(0.001),
		"normal.y={:?}",
		m.normal.y.raw()
	);
}

#[test]
fn fast_sphere_stops_on_speculative_surface() {
	let (hash, y, vy) = run_speculative(-20.0);
	let (hash2, y2, vy2) = run_speculative(-20.0);
	assert_eq!((hash, y, vy), (hash2, y2, vy2));

	// Полка: верха стены + радиус. Шар за шаг прошёл бы 0.33 м без зазора.
	let surface = Fixed::from_f64(WALL_HALF_Y + SPHERE_RADIUS);
	assert!(y >= surface - Fixed::from_f64(0.002), "сфера провалилась: y={:?}", y.raw());

	// Скорость ограничена до gap / FIXED_DT ≈ 1.08 м/с (плюс tiny fixed-error).
	assert!(vy < Fixed::ZERO);
	assert!(vy >= Fixed::from_f64(-1.3), "слишком сильный импульс: vy={:?}", vy.raw());
	assert!(vy <= Fixed::from_f64(-0.9), "импульс не применён: vy={:?}", vy.raw());
}

#[test]
fn slow_sphere_is_not_pushed_by_speculative_contact() {
	let (_, _, vy) = run_speculative(-0.5);
	// Медленное сближение не должно получить добавочный импульс от солвера:
	// гравитация добавляет ~0.16 м/с за тик, но цель gap/dt ≈ 1.08 м/с.
	assert!(vy > Fixed::from_f64(-1.1), "slow sphere got push: vy={:?}", vy.raw());
}
