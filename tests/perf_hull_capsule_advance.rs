//! Зонд просадки FPS на паре ConvexHull/Capsule при спавне в одной точке.
//!
//! Печатает время каждого вызова `PhysicsSystem::advance(FIXED_DT)` и deepest
//! penetration первые шаги. Тест не падает по времени — это измерение, а не
//! acceptance-критерий: запускать через
//! `cargo test -p fulcrum --test perf_hull_capsule_advance -- --nocapture`.

use fulcrum::{
	BodyCreationSettings, CapsuleShape, CollisionGroup, ConvexHullShape, Fixed, MotionType,
	PhysicsSystem, Quat, Vec3, FIXED_DT,
};
use std::time::Instant;

const STEPS: usize = 40;
const PRINT_STEPS: usize = 12;

fn hull() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

#[test]
fn coincident_hull_capsule_advance_timing() {
	let mut world = PhysicsSystem::new();
	let at = Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO);
	let settings = |shape: fulcrum::Shape| BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: at,
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		shape,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	};
	world.create_body(&settings(hull().into()));
	world.create_body(&settings(CapsuleShape::new(Fixed::HALF, Fixed::HALF).into()));

	let mut total_ms = 0.0;
	let mut worst_ms = 0.0f64;
	for step in 0..STEPS {
		let deepest = world
			.collect_manifolds()
			.iter()
			.flat_map(|m| m.points.iter())
			.map(|p| p.penetration.to_f64())
			.fold(0.0f64, f64::max);
		let started = Instant::now();
		world.advance(FIXED_DT);
		let ms = started.elapsed().as_secs_f64() * 1000.0;
		total_ms += ms;
		worst_ms = worst_ms.max(ms);
		if step < PRINT_STEPS {
			println!("step {step}: advance={ms:.3} ms, deepest={deepest:.6} м");
		}
	}
	println!("hull/capsule: total={total_ms:.3} ms, avg={:.3} ms, worst={worst_ms:.3} ms",
		total_ms / STEPS as f64);
}
