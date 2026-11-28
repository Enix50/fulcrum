//! PhysicsSystem — фасад шага симуляции (аналог JPH PhysicsSystem).
//!
//! Порядок стадий v2 (последовательно; TODO(phase8): JobSystem-батчи):
//!   Wake -> Gravity -> Damping -> FindCollisions -> SolveVelocity
//!   -> IntegratePositions -> SolvePosition(NGS) -> UpdateSleepState.
//! Broad phase не хранит состояние: `collect_pairs()` считает пары по запросу.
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
use crate::collision_filter::{
	AcceptAllGroupFilter, AcceptAllObjectLayerPairFilter, AcceptAllObjectVsBroadPhaseLayerFilter,
	GroupFilter, ObjectLayerPairFilter, ObjectVsBroadPhaseLayerFilter,
};
use crate::hash::{FNV_OFFSET, StableHash};
use crate::narrowphase::dispatch::CollisionDispatch;
use crate::narrowphase::manifold::ContactManifold;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::shapes::{
	CompoundChild, HeightFieldShape, HeightFieldStore, MeshShape, MeshStore, MeshTriangle,
	ShapeStores, StaticCompoundShape, StaticCompoundStore,
};
use crate::solver::{ContactConstraintManager, ContactSettings, Islands};
use crate::vec3::Vec3;
use crate::{FIXED_DT, FIXED_DT_RAW, MAX_CATCHUP_TICKS};

/// Настройки мира (аналог JPH PhysicsSettings).
#[derive(Clone, Debug)]
pub struct PhysicsSettings {
	pub gravity: Vec3,
	/// Зазор broad-phase для пробуждения (JPH mSpeculativeContactDistance).
	pub speculative_contact_distance: Fixed,
	/// Порог движения контрольных точек сна (JPH mPointVelocitySleepThreshold).
	pub sleep_point_velocity: Fixed,
	/// Сколько секунд сферы остаются в пороге — до засыпания.
	pub sleep_time: Fixed,
	/// Параметры контактного солвера (трение, slop, итерации).
	pub contact: ContactSettings,
}

impl Default for PhysicsSettings {
	fn default() -> Self {
		Self {
			gravity: Vec3::new(Fixed::ZERO, -Fixed::from_f64(9.81), Fixed::ZERO),
			speculative_contact_distance: Fixed::from_f64(0.02),
			sleep_point_velocity: Fixed::from_f64(0.03),
			sleep_time: Fixed::from_f64(0.5),
			contact: ContactSettings::default(),
		}
	}
}

pub struct PhysicsSystem {
	pub bodies: BodyManager,
	pub broad_phase: BroadPhase,
	/// Таблица парных функций; v1 покрывает box/sphere/plane через swap-обёртки.
	pub dispatch: CollisionDispatch,
	/// Фильтры Jolt: вызываются на пару тел до узкой фазы. По умолчанию всё
	/// разрешено — старые golden-цепочки не зависят от фильтрации.
	pub object_layer_pair_filter: Box<dyn ObjectLayerPairFilter>,
	pub object_vs_broad_phase_filter: Box<dyn ObjectVsBroadPhaseLayerFilter>,
	pub group_filter: Box<dyn GroupFilter>,
	pub settings: PhysicsSettings,
	/// Двойной кэш контактов (warm starting). Не входит в state_hash: чисто
	/// производное состояние, но сохраняется в StateRecorder для реплеев.
	pub contacts: ContactConstraintManager,
	/// Дети статических compound-форм. Статическая конфигурация сцены: не
	/// входит в `state_hash` и не сериализуется в `SaveState`.
	pub compounds: StaticCompoundStore,
	/// append-only store'ы mesh/heightfield: тоже статическая конфигурация,
	/// поэтому FORM-handle в `Shape` остаётся `Copy`, а хеши не меняются.
	pub meshes: MeshStore,
	pub height_fields: HeightFieldStore,
	/// Накопленная часть реального времени, ещё не превращённая в тики: [0, FIXED_DT).
	accumulator: Fixed,
}

impl PhysicsSystem {
	pub fn new() -> Self {
		Self {
			bodies: BodyManager::with_capacity(1024),
			broad_phase: BroadPhase::new(),
			dispatch: CollisionDispatch::new(),
			object_layer_pair_filter: Box::new(AcceptAllObjectLayerPairFilter),
			object_vs_broad_phase_filter: Box::new(AcceptAllObjectVsBroadPhaseLayerFilter),
			group_filter: Box::new(AcceptAllGroupFilter),
			settings: PhysicsSettings::default(),
			contacts: ContactConstraintManager::new(),
			compounds: StaticCompoundStore::new(),
			meshes: MeshStore::new(),
			height_fields: HeightFieldStore::new(),
			accumulator: Fixed::ZERO,
		}
	}

	pub fn create_body(&mut self, settings: &crate::body::BodyCreationSettings) -> BodyId {
		self.bodies.create_body(settings)
	}

	/// Добавить детей в store и вернуть `Copy`-хендл составной формы.
	/// Порядок детей фиксирует `SubShapeID` и порядок будущего обхода.
	pub fn create_static_compound(&mut self, children: &[CompoundChild]) -> StaticCompoundShape {
		self.compounds.add(children)
	}

	/// Добавить triangles в store и вернуть `Copy`-хендл mesh-формы.
	/// Порядок triangles фиксирует их `SubShapeID`.
	pub fn create_mesh(&mut self, triangles: &[MeshTriangle]) -> MeshShape {
		self.meshes.add(triangles)
	}

	/// Добавить сетку высот в store и вернуть `Copy`-хендл формы.
	pub fn create_height_field(
		&mut self,
		nx: u32,
		nz: u32,
		heights: &[Fixed],
		origin: Vec3,
		step: Vec3,
	) -> HeightFieldShape {
		self.height_fields.add(nx, nz, heights, origin, step)
	}

	/// Заменить фильтр пар object layer. Предикат должен быть симметричным;
	/// движок дополнительно вызывает его в обе стороны пары.
	pub fn set_object_layer_pair_filter(&mut self, filter: impl ObjectLayerPairFilter + 'static) {
		self.object_layer_pair_filter = Box::new(filter);
	}

	pub fn set_object_vs_broad_phase_filter(
		&mut self,
		filter: impl ObjectVsBroadPhaseLayerFilter + 'static,
	) {
		self.object_vs_broad_phase_filter = Box::new(filter);
	}

	pub fn set_group_filter(&mut self, filter: impl GroupFilter + 'static) {
		self.group_filter = Box::new(filter);
	}

	pub fn destroy_body(&mut self, id: BodyId) {
		self.bodies.destroy_body(id);
		self.contacts.drop_body(id);
	}

	/// Один фиксированный тик. Время не принимается: шаг = `FIXED_DT`.
	/// Детерминизм: порядок пар — (a, b) по raw id, порядок точек — сортировка
	/// в многообразии, порядок тел — слоты BodyManager.
	pub fn step(&mut self) {
		self.wake_from_broadphase();
		self.apply_gravity();
		self.integrate_velocities(); // затухание до солвера, как в Jolt

		let settings = self.settings.contact;
		let manifolds = self.collect_manifolds();
		self.contacts.solve_velocity(&mut self.bodies, &manifolds, &settings);

		self.integrate_positions();
		// NGS: пересчитываем многообразия под новые позиции на каждую итерацию.
		// Если все точки уже в slop, solve_position_once всё равно ничего не
		// сделает — не тратим на это полный проход narrow phase.
		for _ in 0..settings.position_iterations {
			let current = self.collect_manifolds();
			let needs_correction = current
				.iter()
				.any(|m| m.points.iter().any(|p| p.penetration > settings.slop));
			if !needs_correction {
				break;
			}
			self.contacts.solve_position_once(&mut self.bodies, &current, &settings);
		}

		self.update_sleep_state(&manifolds);
		self.contacts.finish();
	}

	/// Граница с реальным временем: один вызов на кадр. Внутрь движка dt не уходит.
	/// Возвращает число выполненных фиксированных тиков.
	pub fn advance(&mut self, elapsed: Fixed) -> u32 {
		assert!(elapsed >= Fixed::ZERO, "advance: elapsed не может быть отрицательным");
		self.accumulator = self.accumulator + elapsed;

		let missed = (self.accumulator.raw() / FIXED_DT_RAW) as u32;
		let steps = missed.min(MAX_CATCHUP_TICKS);
		for _ in 0..steps {
			self.step();
		}
		self.accumulator = Fixed::from_raw(self.accumulator.raw() - steps as i64 * FIXED_DT_RAW);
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
			// Bounds из формы (8 углов с поворотом) или запасных локальных.
			let bounds = body.compute_world_bounds();
			body.world_bounds = bounds;
		}
	}

	/// Все фильтры пары тела. Как в Jolt, отклонённая пара не попадает ни в
	/// узкую фазу, ни в пробуждение спящих. Симметричные предикаты (пары слоёв
	/// и групп) вызываются в обе стороны: BroadPhase канонизирует пары по id,
	/// а narrow phase — по MotionType/id. Направленный object-vs-broadphase
	/// вызывается активным телом относительно дерева другой стороны, как в Jolt.
	fn pair_allowed(&self, pair: BodyPair) -> bool {
		let a = self.bodies.get(pair.a);
		let b = self.bodies.get(pair.b);
		let (query, target) = if a.is_static() && !b.is_static() {
			(b, a)
		} else if b.is_static() && !a.is_static() {
			(a, b)
		} else {
			(a, b)
		};
		self.object_layer_pair_filter.should_collide(a.object_layer, b.object_layer)
			&& self.object_layer_pair_filter.should_collide(b.object_layer, a.object_layer)
			&& self.object_vs_broad_phase_filter
				.should_collide(query.object_layer, self.broad_phase.layer_of(target))
			&& self.group_filter.can_collide(a.collision_group, b.collision_group)
			&& self.group_filter.can_collide(b.collision_group, a.collision_group)
	}

	/// Пробуждение по бродфазе: спящее динамическое тело, пересекающее активное,
	/// просыпается до узкой фазы. Порядок пар детерминирован.
	fn wake_from_broadphase(&mut self) {
		let refs: Vec<_> = self.bodies.iter().collect();
		let mut pairs = Vec::new();
		self.broad_phase.find_pairs_with_margin(&refs, self.settings.speculative_contact_distance, &mut pairs);
		pairs.retain(|&pair| self.pair_allowed(pair));
		for pair in pairs {
			let a_active = self.bodies.get(pair.a).is_active;
			let b_active = self.bodies.get(pair.b).is_active;
			let a_dyn = self.bodies.get(pair.a).is_dynamic();
			let b_dyn = self.bodies.get(pair.b).is_dynamic();
			if a_active && !b_active && b_dyn {
				let b = self.bodies.get_mut(pair.b);
				b.is_active = true;
				b.reset_sleep_tracking();
			} else if b_active && !a_active && a_dyn {
				let a = self.bodies.get_mut(pair.a);
				a.is_active = true;
				a.reset_sleep_tracking();
			}
		}
	}

	/// Пары → многообразия. Статичные пары и пары спящих тел не решаем.
	pub fn collect_manifolds(&self) -> Vec<ContactManifold> {
		let mut pairs = Vec::new();
		self.collect_pairs(&mut pairs);
		let mut out = Vec::with_capacity(pairs.len());
		for pair in pairs {
			let a = self.bodies.get(pair.a);
			let b = self.bodies.get(pair.b);
			// Спящие динамические тела не участвуют в солвере: их будит
			// бродфаза до узкой фазы. Static/kinematic не спят по is_active.
			if (a.is_dynamic() && !a.is_active) || (b.is_dynamic() && !b.is_active) {
				continue;
			}
			if !a.is_dynamic() && !b.is_dynamic() {
				continue;
			}
			let stores = ShapeStores::new(&self.compounds, &self.meshes, &self.height_fields);
			out.extend(self.dispatch.collide_all_in(stores, a, b));
		}
		out
	}

	/// Сон по островам: всё дерево засыпает только когда все его тела готовы.
	/// Для одиночного тела повторяет v0 побитно (golden Фазы 1 не сдвигается).
	fn update_sleep_state(&mut self, manifolds: &[ContactManifold]) {
		let mut islands = Islands::new(self.bodies.slot_len());
		for m in manifolds {
			let a = self.bodies.get(m.a);
			let b = self.bodies.get(m.b);
			if a.is_active && b.is_active && a.is_dynamic() && b.is_dynamic() {
				islands.union(a.id.index(), b.id.index());
			}
		}

		let max_movement = self.settings.sleep_point_velocity * self.settings.sleep_time;
		let slots = self.bodies.slot_len();
		let mut ready = vec![true; slots];
		for body in self.bodies.iter_mut() {
			if !body.is_active || !body.is_dynamic() {
				continue;
			}
			let quiet = body.update_sleep_tracking(max_movement);
			let motion = body.motion.as_mut().expect("динамическое тело без motion");
			if quiet {
				motion.sleep_timer = motion.sleep_timer + FIXED_DT;
			}
			ready[body.id.index() as usize] = quiet && motion.sleep_timer >= self.settings.sleep_time;
		}

		let mut island_ready = vec![true; slots];
		for body in self.bodies.iter() {
			if !body.is_active || !body.is_dynamic() {
				continue;
			}
			let root = islands.root(body.id.index()) as usize;
			island_ready[root] &= ready[body.id.index() as usize];
		}
		for body in self.bodies.iter_mut() {
			if !body.is_active || !body.is_dynamic() {
				continue;
			}
			let root = islands.root(body.id.index()) as usize;
			if island_ready[root] {
				body.is_active = false;
				let m = body.motion.as_mut().expect("динамическое тело без motion");
				m.linear_velocity = Vec3::zero();
				m.angular_velocity = Vec3::zero();
			}
		}
	}

	/// Пары кандидатов на narrow phase (бродфаза за шаг). Отклонённые фильтрами
	/// пары здесь уже отсутствуют: их не видит ни солвер, ни слушатели контактов.
	pub fn collect_pairs(&self, out: &mut Vec<BodyPair>) {
		let refs: Vec<_> = self.bodies.iter().collect();
		self.broad_phase.find_colliding_pairs(&refs, out);
		out.retain(|&pair| self.pair_allowed(pair));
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

impl SaveState for PhysicsSystem {
	/// Снимок для реплея/rollback. Настройки и формы — статическая конфигурация
	/// сцены, они воссоздаются до restore_state. Накопитель времени сохраняется.
	fn save_state(&self, recorder: &mut StateRecorder) {
		self.bodies.save_state(recorder);
		self.contacts.save_state(recorder);
		self.accumulator.save_state(recorder);
	}

	fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
		self.bodies.restore_state(recorder)?;
		self.contacts.restore_state(recorder)?;
		self.accumulator.restore_state(recorder)?;
		Ok(())
	}
}
