//! PhysicsSystem — фасад шага симуляции (аналог JPH PhysicsSystem).
//!
//! Порядок стадий v0 (последовательно; TODO(phase8): JobSystem-батчи):
//!   ApplyGravity -> SolveVelocityConstraints(пусто, Фаза 2)
//!   -> IntegratePositions -> UpdateSleepState.
//! Broad phase пока не хранит состояние: `collect_pairs()` считает пары по
//! запросу. TODO(phase2): FindCollisions внутри step() + контактный солвер.
//!
//! Времени внутри движка нет: один тик = `FIXED_DT` из корня крейта.
//! `step()` не принимает аргументов; `advance(elapsed)` вызывается один раз
//! на кадр, копит несимулированную часть real time и делает до
//! `MAX_CATCHUP_TICKS` тиков, отбрасывая хвост после долгого фриза.
//!
//! Интеграция — симплектический Эйлер (Jolt): сначала скорости, потом позиции.

use crate::body::{BodyId, MotionType};
use crate::body_manager::BodyManager;
use crate::broad_phase::{BodyPair, BroadPhase};
use crate::hash::{FNV_OFFSET, StableHash};
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;
use crate::{FIXED_DT, FIXED_DT_RAW, MAX_CATCHUP_TICKS};

/// Настройки мира (аналог JPH PhysicsSettings).
#[derive(Clone, Debug)]
pub struct PhysicsSettings {
	pub gravity: Vec3,
	/// Пороги сна: скорости НИЖЕ этих значений накапливают таймер.
	pub sleep_linear_velocity: Fixed,
	pub sleep_angular_velocity: Fixed,
	/// Сколько секунд ниже порога — до засыпания.
	pub sleep_time: Fixed,
}

impl Default for PhysicsSettings {
	fn default() -> Self {
		Self {
			gravity: Vec3::new(Fixed::ZERO, -Fixed::from_f64(9.81), Fixed::ZERO),
			sleep_linear_velocity: Fixed::from_f64(0.05),
			sleep_angular_velocity: Fixed::from_f64(0.1),
			sleep_time: Fixed::from_f64(0.5),
		}
	}
}

pub struct PhysicsSystem {
	pub bodies: BodyManager,
	pub broad_phase: BroadPhase,
	pub settings: PhysicsSettings,
	/// Локальные bounds тел (пока нет форм — TODO(phase2): shape хранит свои).
	local_bounds: Vec<(BodyId, crate::aabox::AABox)>,
	/// Накопленная часть реального времени, ещё не превращённая в тики: [0, FIXED_DT).
	accumulator: Fixed,
}

impl PhysicsSystem {
	pub fn new() -> Self {
		Self {
			bodies: BodyManager::with_capacity(1024),
			broad_phase: BroadPhase::new(),
			settings: PhysicsSettings::default(),
			local_bounds: Vec::new(),
			accumulator: Fixed::ZERO,
		}
	}

	pub fn create_body(&mut self, settings: &crate::body::BodyCreationSettings) -> BodyId {
		let id = self.bodies.create_body(settings);
		self.local_bounds.push((id, settings.bounds));
		id
	}

	pub fn destroy_body(&mut self, id: BodyId) {
		if self.bodies.destroy_body(id).is_some() {
			self.local_bounds.retain(|(bid, _)| *bid != id);
		}
	}

	/// Один фиксированный тик. Время не принимается: шаг = `FIXED_DT`.
	/// Детерминизм: порядок обхода тел — порядок слотов (индексы).
	pub fn step(&mut self) {
		self.apply_gravity();
		// TODO(phase2): SolveVelocityConstraints — контактный солвер.
		self.integrate_velocities();
		self.integrate_positions();
		self.update_sleep_state();
	}

	/// Граница с реальным временем: один вызов на кадр. Внутрь движка dt не уходит.
	/// Возвращает число выполненных фиксированных тиков.
	pub fn advance(&mut self, elapsed: Fixed) -> u32 {
		assert!(elapsed >= Fixed::ZERO, "advance: elapsed не может быть отрицательным");
		self.accumulator = self.accumulator + elapsed;

		let missed = self.accumulator.raw() / FIXED_DT_RAW;
		let steps = missed.min(MAX_CATCHUP_TICKS as i64) as u32;
		for _ in 0..steps {
			self.step();
		}
		self.accumulator =
			Fixed::from_raw(self.accumulator.raw() - steps as i64 * FIXED_DT_RAW);
		// Фриз длиннее лимита: хвост отбрасывается, иначе кадр никогда не догонит.
		if self.accumulator >= FIXED_DT {
			self.accumulator = Fixed::from_raw(self.accumulator.raw() % FIXED_DT_RAW);
		}
		steps
	}

	/// Все активные динамические тела получают гравитацию.
	/// TODO(phase8): батчами по JobSystem (Jolt: ApplyGravity job).
	fn apply_gravity(&mut self) {
		let g = self.settings.gravity * FIXED_DT;
		for body in self.bodies.iter_mut() {
			if body.is_active && body.motion_type == MotionType::Dynamic {
				if let Some(motion) = &mut body.motion {
					motion.linear_velocity = motion.linear_velocity + g;
				}
			}
		}
	}

	/// Затухание (Jolt: v *= clamp(1 - c*FIXED_DT, 0, 1)).
	fn integrate_velocities(&mut self) {
		let one = Fixed::ONE;
		for body in self.bodies.iter_mut() {
			if !body.is_active {
				continue;
			}
			if let Some(motion) = &mut body.motion {
				let ld = (one - motion.linear_damping * FIXED_DT).clamp(Fixed::ZERO, one);
				let ad = (one - motion.angular_damping * FIXED_DT).clamp(Fixed::ZERO, one);
				motion.linear_velocity = motion.linear_velocity * ld;
				motion.angular_velocity = motion.angular_velocity * ad;
			}
		}
	}

	/// Симплектический Эйлер: позиции из уже обновлённых скоростей.
	/// Ориентация: q' = normalize(q + ½·FIXED_DT·Ω(ω)·q), Ω(ω) = quat(ω, 0).
	/// TODO(phase8): перенормировка по величине дрейфа, не каждый шаг.
	fn integrate_positions(&mut self) {
		let half_dt = FIXED_DT * Fixed::HALF;
		for body in self.bodies.iter_mut() {
			if !body.is_active {
				continue;
			}
			let (lv, av) = match &body.motion {
				Some(m) => (m.linear_velocity, m.angular_velocity),
				None => continue, // кинематические v0 не двигаем (TODO(phase9): Character)
			};
			body.position = body.position + lv * FIXED_DT;
			let omega = Quat::new(av.x, av.y, av.z, Fixed::ZERO);
			let dq = omega.mul(body.rotation) * half_dt;
			body.rotation = (body.rotation + dq).normalized();
			// Bounds: локальные bounds + позиция (без поворота — TODO(phase2)).
			if let Some((_, lb)) = self.local_bounds.iter().find(|(id, _)| *id == body.id) {
				body.world_bounds = lb.translated(body.position);
			}
		}
	}

	/// Сон v0: скалярный таймер. TODO(phase2): алгоритм Jolt — близость
	/// bounding-сфер к положению N шагов назад; пробуждение соседей по парам.
	fn update_sleep_state(&mut self) {
		let lv2 = self.settings.sleep_linear_velocity * self.settings.sleep_linear_velocity;
		let av2 = self.settings.sleep_angular_velocity * self.settings.sleep_angular_velocity;
		for body in self.bodies.iter_mut() {
			if !body.is_active {
				continue;
			}
			let motion = match &mut body.motion {
				Some(m) => m,
				None => continue,
			};
			let quiet = motion.linear_velocity.length_squared() < lv2 && motion.angular_velocity.length_squared() < av2;
			if quiet {
				motion.sleep_timer = motion.sleep_timer + FIXED_DT;
				if motion.sleep_timer >= self.settings.sleep_time {
					body.is_active = false;
					motion.linear_velocity = Vec3::zero();
					motion.angular_velocity = Vec3::zero();
				}
			} else {
				motion.sleep_timer = Fixed::ZERO;
			}
		}
	}

	/// Пары кандидатов на narrow phase (бродфаза за шаг).
	pub fn collect_pairs(&self, out: &mut Vec<BodyPair>) {
		let refs: Vec<_> = self.bodies.iter().collect();
		self.broad_phase.find_colliding_pairs(&refs, out);
	}

	/// Хеш состояния мира — хеш-цепочки детерминизма (Jolt: DeterminismLog).
	/// Порядок: по индексам слотов (не по порядку создания — по плотности).
	pub fn state_hash(&self) -> u64 {
		let mut h = FNV_OFFSET;
		for body in self.bodies.iter() {
			body.stable_hash(&mut h);
		}
		h
	}
}

impl Default for PhysicsSystem {
	fn default() -> Self {
		Self::new()
	}
}
