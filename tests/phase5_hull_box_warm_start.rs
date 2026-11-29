//! Фаза 5: ящик садится на склон оболочки, лежащей между ящиками.
//! Раньше индексный warm start применял импульс от старой точки к новому
//! рычагу, и пара рывками разбрасывала тела. Импульс ищется по локальным
//! координатам точек (как в Jolt), поэтому после касания покой не нарушается.

use fulcrum::CollisionGroup;
use fulcrum::recorder::{SaveState, StateRecorder};
use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, ConvexHullShape, Fixed, MotionType, PhysicsSystem,
	PlaneShape, Quat, Vec3,
};

const STEPS: usize = 300;

fn hull() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

fn scene() -> (PhysicsSystem, BodyId, BodyId) {
	let mut w = PhysicsSystem::new();
	w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		shape: PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
		position: Vec3::zero(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	for x in [-3.0, -1.5, 1.5, 3.0] {
		w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Static,
			position: Vec3::new(Fixed::from_f64(x), Fixed::ONE, Fixed::ZERO),
			shape: BoxShape::new(Vec3::splat(Fixed::HALF)).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		});
	}
	let hull_id = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_f64(1.5), Fixed::ZERO),
		rotation: Quat::from_axis_angle(
			Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::ONE), Fixed::from_f64(0.3)),
		mass: Fixed::ONE,
		shape: hull().into(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let box_id = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::from_f64(0.35), Fixed::from_int(5), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.4))).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	(w, hull_id, box_id)
}

#[derive(Debug)]
struct Metrics {
	hash: u64,
	max_depth: f64,
	max_speed_sq_after_rest: f64,
	rest_at: Option<usize>,
	disturbed_after_rest: bool,
	final_box_y: f64,
}

fn run(verbose: bool) -> Metrics {
	let (mut w, hull_id, box_id) = scene();
	let mut m = Metrics {
		hash: 0,
		max_depth: 0.0,
		max_speed_sq_after_rest: 0.0,
		rest_at: None,
		disturbed_after_rest: false,
		final_box_y: 0.0,
	};
	for step in 0..STEPS {
		w.step();
		for manifold in w.collect_manifolds() {
			if (manifold.a == hull_id && manifold.b == box_id)
				|| (manifold.a == box_id && manifold.b == hull_id)
			{
				for p in &manifold.points {
					m.max_depth = m.max_depth.max(p.penetration.to_f64());
				}
			}
		}
		let h = w.bodies.get(hull_id);
		let b = w.bodies.get(box_id);
		let speed_sq = |id: BodyId| {
			let body = w.bodies.get(id);
			body.motion.map(|motion| {
				motion.linear_velocity.length_squared()
					+ motion.angular_velocity.length_squared()
			}).unwrap_or(Fixed::ZERO).to_f64()
		};
		let v2_h = speed_sq(hull_id);
		let v2_b = speed_sq(box_id);
		if m.rest_at.is_none() && v2_h == 0.0 && v2_b == 0.0 && !h.is_active && !b.is_active {
			m.rest_at = Some(step);
		}
		if let Some(rest) = m.rest_at {
			if step > rest + 1 {
				let worst = v2_h.max(v2_b);
				m.max_speed_sq_after_rest = m.max_speed_sq_after_rest.max(worst);
				if worst > 0.001 {
					m.disturbed_after_rest = true;
				}
			}
		}
		m.final_box_y = b.position.y.to_f64();
		if verbose && step % 20 == 0 {
			println!("шаг {step}: hull={:.4} box={:.4} speeds=({:.6},{:.6})",
				h.position.y.to_f64(), m.final_box_y, v2_h, v2_b);
		}
	}
	m.hash = w.state_hash();
	m
}

#[test]
fn box_landing_on_hull_slope_stays_asleep_and_is_bit_deterministic() {
	let m = run(true);
	println!("метрики: {m:?}");
	assert!(m.max_depth < 0.5, "слишком глубокая точка контакта: {}", m.max_depth);
	assert!(m.rest_at.is_some_and(|s| s < 220), "пара не засыпает: {m:?}");
	assert!(!m.disturbed_after_rest,
		"тело выпрыгнуло после покоя: v²={}", m.max_speed_sq_after_rest);
	assert!(m.final_box_y > 0.5 && m.final_box_y < 2.5,
		"ящик улетел/провалился: y={}", m.final_box_y);
	let again = run(false);
	assert_eq!(m.hash, again.hash, "два прогона разошлись в битах");
}

#[test]
fn general_warm_start_cache_survives_save_restore() {
	let (mut continuous, _, _) = scene();
	for _ in 0..120 {
		continuous.step();
	}
	let mut rec = StateRecorder::new();
	continuous.save_state(&mut rec);
	let bytes = rec.bytes().to_vec();

	let (mut replay, _, _) = scene();
	let mut input = StateRecorder::new();
	input.write_bytes(&bytes);
	replay.restore_state(&mut input).unwrap();
	assert!(input.is_eof(), "секция кэша прочитана не полностью");
	assert_eq!(continuous.contacts.cache_len(), replay.contacts.cache_len());

	for _ in 0..180 {
		continuous.step();
		replay.step();
	}
	assert_eq!(continuous.state_hash(), replay.state_hash(),
		"restore с общим кэшем разошёлся с непрерывной симуляцией");
}
