//! Фаза 5: редкий случай из снимка демо — оболочка «повисла на ребре» куба.
//! Раньше единственная точка контакта прыгала между почти равными вершинами
//! тетраэдра (z=−2.63…−0.33) и warm start раскачивал тело. Теперь генерация
//! даёт все опорные точки ребра, и они стабильны из тика в тик.

use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, ConvexHullShape, Fixed, MotionType, PhysicsSystem,
	PlaneShape, Quat, Vec3,
};

const STEPS: usize = 120;

fn hull_shape() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

/// Точное состояние из `fulcrum_snapshot.bin` (тела 1 и 6): пол, первый куб
/// и оболочка. Остальные тела сцены на этот инвариант не влияют.
fn scene() -> (PhysicsSystem, BodyId, BodyId) {
	let mut w = PhysicsSystem::new();
	w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		shape: Some(PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into()),
		..Default::default()
	});
	let f = |v: f64| Fixed::from_f64(v);
	let cube = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::new(f(-0.042922973633), f(1.996536254883), f(-0.337295532227)),
		rotation: Quat::new(
			f(-0.000350952148), f(-0.039245605469), f(-0.000137329102), f(0.999237060547)),
		shape: Some(BoxShape::new(Vec3::splat(Fixed::ONE)).into()),
		..Default::default()
	});
	let hull = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(f(0.124847412109), f(3.441284179688), f(-1.295837402344)),
		rotation: Quat::new(
			f(-0.527084350586), f(-0.031204223633), f(-0.021102905273), f(0.848999023438)),
		linear_velocity: Vec3::new(f(-0.001144409180), f(-0.151077270508), f(-0.024429321289)),
		angular_velocity: Vec3::new(f(-0.205093383789), f(0.019729614258), f(0.006851196289)),
		mass: Fixed::ONE,
		shape: Some(hull_shape().into()),
		..Default::default()
	});
	(w, cube, hull)
}

#[derive(Debug)]
struct Metrics {
	hash: u64,
	max_v2: f64,
	max_w2: f64,
	min_points_early: usize,
	settled_at: Option<usize>,
	final_y: f64,
}

fn run(verbose: bool) -> Metrics {
	let (mut w, cube, hull_id) = scene();
	let mut m = Metrics {
		hash: 0,
		max_v2: 0.0,
		max_w2: 0.0,
		min_points_early: usize::MAX,
		settled_at: None,
		final_y: 0.0,
	};
	for step in 0..STEPS {
		w.step();
		if let Some(manifold) = w.collect_manifolds().into_iter().find(|m|
			(m.a == cube && m.b == hull_id) || (m.a == hull_id && m.b == cube))
		{
			if step < 10 {
				m.min_points_early = m.min_points_early.min(manifold.points.len());
			}
		}
		let body = w.bodies.get(hull_id);
		m.final_y = body.position.y.to_f64();
		if let Some(motion) = body.motion {
			let v2 = motion.linear_velocity.length_squared().to_f64();
			let w2 = motion.angular_velocity.length_squared().to_f64();
			m.max_v2 = m.max_v2.max(v2);
			m.max_w2 = m.max_w2.max(w2);
			if m.settled_at.is_none() && v2 == 0.0 && w2 == 0.0 && !body.is_active {
				m.settled_at = Some(step);
			}
			if verbose && step < 20 {
				println!("шаг {step}: y={:.6} v²={v2:.6} w²={w2:.6}", m.final_y);
			}
		}
	}
	m.hash = w.state_hash();
	m
}

#[test]
fn hull_balancing_on_cube_edge_has_stable_contacts_and_stops_jittering() {
	let m = run(true);
	println!("метрики: {m:?}");
	assert!(m.min_points_early >= 2, "опорное ребро даёт одну точку: {}", m.min_points_early);
	assert!(m.max_v2 < 0.06, "v² всплеск: {}", m.max_v2);
	assert!(m.max_w2 < 0.03, "w² всплеск: {}", m.max_w2);
	assert!(m.settled_at.is_some_and(|s| s < 60), "hull не засыпает: {m:?}");
	assert!((m.final_y - 3.44).abs() < 0.1, "hull улетел/упал: y={}", m.final_y);
}

#[test]
fn edge_balance_replay_is_bit_deterministic() {
	let a = run(false);
	let b = run(false);
	assert_eq!(a.hash, b.hash, "два прогона разошлись в битах");
}
