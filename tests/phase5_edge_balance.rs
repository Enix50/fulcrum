//! Фаза 5: hull на ребре куба не должен зависать.
//!
//! Раньше тест закреплял обратное: опорная вершина оболочки за пределами
//! верхней грани куба давала фантомный контакт, COM оказывался внутри
//! фиктивного полигона, а сон замораживал позу. Теперь legacy-точки вне
//! реальной грани отбрасываются, и тело опрокидывается через край.

use fulcrum::CollisionGroup;
use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, ConvexHullShape, Fixed, MotionType, PhysicsSystem,
	PlaneShape, Quat, Vec3,
};

const STEPS: usize = 300;

fn hull_shape() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

/// Точное состояние из старого `fulcrum_snapshot.bin` (тела 1 и 6): пол,
/// первый куб и оболочка. Остальные тела сцены на инвариант не влияют.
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
	let f = |v: f64| Fixed::from_f64(v);
	let cube = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::new(f(-0.042922973633), f(1.996536254883), f(-0.337295532227)),
		rotation: Quat::new(
			f(-0.000350952148), f(-0.039245605469), f(-0.000137329102), f(0.999237060547)),
		shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let hull = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(f(0.124847412109), f(3.441284179688), f(-1.295837402344)),
		rotation: Quat::new(
			f(-0.527084350586), f(-0.031204223633), f(-0.021102905273), f(0.848999023438)),
		linear_velocity: Vec3::new(f(-0.001144409180), f(-0.151077270508), f(-0.024429321289)),
		angular_velocity: Vec3::new(f(-0.205093383789), f(0.019729614258), f(0.006851196289)),
		mass: Fixed::ONE,
		shape: hull_shape().into(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	(w, cube, hull)
}

#[derive(Debug)]
struct Metrics {
	hash: u64,
	/// Контакты вне верхней грани куба (фантомная опора).
	off_face_points: usize,
	/// Тело уснуло, не покинув опору: зависание.
	slept_above_edge: bool,
	min_y: f64,
	final_y: f64,
}

fn run(verbose: bool) -> Metrics {
	let (mut w, cube, hull_id) = scene();
	let mut m = Metrics {
		hash: 0,
		off_face_points: 0,
		slept_above_edge: false,
		min_y: f64::MAX,
		final_y: 0.0,
	};
	for step in 0..STEPS {
		w.step();
		let cube_body = w.bodies.get(cube);
		let inv = cube_body.rotation.conjugate();
		for manifold in w.collect_manifolds().into_iter().filter(|m|
			(m.a == cube && m.b == hull_id) || (m.a == hull_id && m.b == cube))
		{
			for p in &manifold.points {
				let local = inv.rotate_vec3(p.position - cube_body.position);
				let edge = Fixed::from_f64(0.02);
				if local.x.abs() > Fixed::ONE + edge
					|| local.z.abs() > Fixed::ONE + edge
					|| (local.y.abs() - Fixed::ONE).abs() > edge
				{
					m.off_face_points += 1;
				}
			}
		}
		let body = w.bodies.get(hull_id);
		m.final_y = body.position.y.to_f64();
		m.min_y = m.min_y.min(m.final_y);
		if !body.is_active && m.final_y > 3.0 {
			m.slept_above_edge = true;
		}
		if verbose && step % 30 == 0 {
			println!("шаг {step}: y={:.6} active={}", m.final_y, body.is_active);
		}
	}
	m.hash = w.state_hash();
	m
}

#[test]
fn hull_over_cube_edge_tips_instead_of_hovering() {
	let m = run(true);
	println!("метрики: {m:?}");
	assert_eq!(m.off_face_points, 0, "контакт вне грани куба даёт фантомную опору");
	assert!(!m.slept_above_edge, "hull уснул над опорой: {m:?}");
	assert!(m.min_y < 3.0, "hull не сошёл с ребра: min_y={}", m.min_y);
	assert!(m.final_y < 1.0, "hull не упал на пол: y={}", m.final_y);
}

#[test]
fn edge_tip_replay_is_bit_deterministic() {
	let a = run(false);
	let b = run(false);
	assert_eq!(a.hash, b.hash, "два прогона разошлись в битах");
	assert_eq!(a.final_y, b.final_y);
}
