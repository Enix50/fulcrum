//! Фаза 6: первый срез `CastShape` — sweep сферы по sphere/box/plane через
//! фасад `PhysicsSystem::cast_shape`. Числа взяты из Jolt `CastShapeTests.cpp`.

use fulcrum::{
	AcceptAllBroadPhaseLayerFilter, AcceptAllBodyFilter, ClosestShapeCastCollector, CollisionGroup,
	Fixed, MotionType, ObjectLayerFilter, PhysicsSystem, Quat, ShapeCast, ShapeCastSettings,
	SphereShape, Vec3,
};
use fulcrum::BodyCreationSettings;

fn static_sphere(world: &mut PhysicsSystem, x: f64, radius: f64) -> fulcrum::BodyId {
	world.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::new(Fixed::from_f64(x), Fixed::ZERO, Fixed::ZERO),
		rotation: Quat::identity(),
		shape: SphereShape::new(Fixed::from_f64(radius)).into(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	})
}

#[test]
fn cast_shape_returns_closest_body_by_fraction() {
	let mut world = PhysicsSystem::new();
	let near = static_sphere(&mut world, 1.0, 1.0);
	let far = static_sphere(&mut world, 3.0, 1.0);
	assert_eq!(near.index(), 0);
	assert_eq!(far.index(), 1);

	let cast = ShapeCast::new(
		SphereShape::new(Fixed::from_f64(0.1)),
		Vec3::new(Fixed::from_int(-2), Fixed::ZERO, Fixed::ZERO),
		Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
	);
	let mut collector = ClosestShapeCastCollector::default();
	assert!(world.cast_shape(cast, ShapeCastSettings::default(), &mut collector));
	let hit = collector.hit.expect("cast в две сферы должен найти ближайшую");
	assert_eq!(hit.body_id, near);
	assert!((hit.fraction.to_f64() - 0.19).abs() <= 1e-4);
	assert!((hit.point_on_2.x.to_f64() - 0.0).abs() <= 1e-4);
}

#[test]
fn cast_shape_orders_initial_overlaps_by_penetration_depth() {
	let mut world = PhysicsSystem::new();
	let shallow = static_sphere(&mut world, 0.5, 1.0);
	let deep = static_sphere(&mut world, -0.3, 1.0);

	let cast = ShapeCast::new(
		SphereShape::new(Fixed::from_f64(0.5)),
		Vec3::zero(),
		Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
	);
	let mut collector = ClosestShapeCastCollector::default();
	assert!(world.cast_shape(cast, ShapeCastSettings::default(), &mut collector));
	let hit = collector.hit.expect("cast из пересечения должен вернуть deepest point");
	assert_eq!(hit.body_id, deep);
	assert_eq!(hit.fraction, Fixed::ZERO);
	assert!((hit.penetration_depth.to_f64() - 1.2).abs() <= 1e-4);
	assert_eq!(shallow.index(), 0);
}

#[test]
fn shape_cast_filter_can_hide_all_bodies() {
	struct DenyAll;
	impl ObjectLayerFilter for DenyAll {
		fn should_collide(&self, _: u16) -> bool { false }
	}

	let mut world = PhysicsSystem::new();
	static_sphere(&mut world, 1.0, 1.0);
	let cast = ShapeCast::new(
		SphereShape::new(Fixed::from_f64(0.1)),
		Vec3::new(Fixed::from_int(-2), Fixed::ZERO, Fixed::ZERO),
		Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
	);
	let mut collector = ClosestShapeCastCollector::default();
	world.cast_shape_filtered(
		cast,
		ShapeCastSettings::default(),
		&DenyAll,
		&AcceptAllBroadPhaseLayerFilter,
		&AcceptAllBodyFilter,
		&mut collector,
	);
	assert!(collector.hit.is_none(), "object layer фильтр запроса должен отсечь все тела");
}
