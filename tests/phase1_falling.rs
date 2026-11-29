//! Фаза 1: сцена падающих тел — детерминизм, сон, бродфаза.
//!
//! Golden-цепочка сравнивает ДВА прогона в одном процессе и запечённый
//! `FALLING_GOLDEN` — защита от незаметной смены битов интеграции/состояния.
//! Cross-platform инвариант обеспечен целочисленностью (см. determinism_golden).

use fulcrum::{BodyCreationSettings, BodyId, BoxShape, CollisionGroup, MotionType, PhysicsSystem, Quat, Vec3};
use fulcrum::{FIXED_DT, Fixed, MAX_CATCHUP_TICKS};

/// Детерминированный LCG вместо рандома — сцена воспроизводима бит-в-бит.
struct Lcg(u64);
impl Lcg {
	fn next(&mut self) -> u64 {
		self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
		self.0 >> 33
	}
	fn range(&mut self, lo: f64, hi: f64) -> f64 {
		lo + (hi - lo) * (self.next() as f64 / (1u64 << 31) as f64)
	}
}

fn make_world(seed: u64, gravity: bool) -> (PhysicsSystem, Vec<BodyId>) {
	let mut world = PhysicsSystem::new();
	if !gravity {
		world.settings.gravity = Vec3::zero();
	}
	let mut rng = Lcg(seed);
	let mut ids = Vec::new();
	for _ in 0..60 {
		let pos = Vec3::new(Fixed::from_f64(rng.range(-5.0, 5.0)), Fixed::from_f64(rng.range(2.0, 12.0)), Fixed::from_f64(rng.range(-5.0, 5.0)));
		let id = world.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: pos,
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
			shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
		});
		ids.push(id);
	}
	(world, ids)
}

const STEPS: usize = 600;
/// Physics-golden версии 2: перепечатан после удаления `Option<Shape>` —
/// безформенные тела Фазы 1 заменены явными `BoxShape` по тем же bounds.
/// При осознанной смене физики перепечатывается вместе с версией и записью
/// в docs/PLAN.md; два прогона обязаны совпадать всегда.
const FALLING_GOLDEN: u64 = 12794424453598389548;

fn run_chain(gravity: bool) -> Vec<u64> {
	let (mut world, _) = make_world(0xC0FFEE, gravity);
	let mut chain = Vec::new();
	for step in 0..STEPS {
		world.step();
		if step % 10 == 0 {
			chain.push(world.state_hash());
		}
	}
	chain
}

#[test]
fn falling_bodies_bit_deterministic() {
	fulcrum::prim::reset_overflow_count();
	let (mut world, ids) = make_world(0xC0FFEE, true);
	let start_y: Vec<f64> = ids.iter().map(|id| world.bodies.get(*id).position.y.to_f64()).collect();

	let mut last = 0u64;
	for _ in 0..STEPS {
		world.step();
		last = world.state_hash();
	}

	// Упали вниз, никто не взлетел.
	for (i, id) in ids.iter().enumerate() {
		let y = world.bodies.get(*id).position.y.to_f64();
		assert!(y < start_y[i], "тело {i} не упало: {y} >= {}", start_y[i]);
	}
	// Переполнений формата за 600 шагов с гравитацией — ноль.
	assert_eq!(fulcrum::prim::overflow_count(), 0, "переполнения Fixed в чистой сцене");

	// Два прогона — одни биты.
	let a = run_chain(true);
	let b = run_chain(true);
	assert_eq!(a, b, "хеш-цепочки двух прогонов разошлись");
	assert_eq!(last, FALLING_GOLDEN, "биты интеграции/состояния изменились");
}

#[test]
fn bodies_fall_asleep_without_disturbance() {
	// Нет гравитации и нет контактов: тела расставлены сеткой 3 м (bounds 1 м).
	// Затухание гасит скорость, таймер сна накапливается, тела засыпают.
	let mut world = PhysicsSystem::new();
	world.settings.gravity = Vec3::zero();
	let mut ids = Vec::new();
	for i in 0..60 {
		let pos = Vec3::new(
			Fixed::from_int(-5 + (i % 4) as i64 * 3),
			Fixed::from_int(2 + ((i / 4) % 4) as i64 * 3),
			Fixed::from_int(-5 + (i / 16) as i64 * 3),
		);
		ids.push(world.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: pos,
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
			shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
		}));
	}
	for _ in 0..180 {
		world.step();
	}
	let asleep = ids.iter().filter(|id| !world.bodies.get(**id).is_active).count();
	assert_eq!(asleep, ids.len(), "все тела должны уснуть без возмущений");
}

#[test]
fn broadphase_reports_overlaps_only() {
	let mut world = PhysicsSystem::new();
	world.settings.gravity = Vec3::zero();
	let mk = |world: &mut PhysicsSystem, x: f64| {
		world.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: Vec3::new(Fixed::from_f64(x), Fixed::ZERO, Fixed::ZERO),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
			shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
		})
	};
	mk(&mut world, 0.0);
	mk(&mut world, 1.0); // пересекается с первым (extent 1 + 1, зазор 1)
	mk(&mut world, 10.0); // далеко

	let mut pairs = Vec::new();
	world.collect_pairs(&mut pairs);
	assert_eq!(pairs.len(), 1, "ровно одна пересекающаяся пара");
	assert_eq!((pairs[0].a.index(), pairs[0].b.index()), (0, 1));
}

#[test]
fn accumulator_catches_up_and_caps_after_freeze() {
	let mut world = PhysicsSystem::new();
	let half_tick = Fixed::from_raw(FIXED_DT.raw() / 2);

	assert_eq!(world.advance(half_tick), 0);
	assert_eq!(world.advance(Fixed::from_raw(FIXED_DT.raw() / 2 + 1)), 1);

	// Фриз на 60 тиков: делаем не больше MAX_CATCHUP_TICKS, хвост отбрасываем.
	let freeze = Fixed::from_raw(FIXED_DT.raw() * 60);
	assert_eq!(world.advance(freeze), MAX_CATCHUP_TICKS);
	assert_eq!(world.advance(half_tick), 0, "хвост после фриза не должен тикать снова");
}
