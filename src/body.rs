//! Тела — аналог JPH Physics/Body/*.
//!
//! Дихотомия Settings/Runtime (приём Jolt): BodyCreationSettings — что сказал
//! пользователь; Body — рантайм-состояние. BodyId = [generation:8 | index:24]
//! (Jolt: 24-битный индекс, 8-битная последовательность) — инвалидированные
//! ссылки отсекаются по поколению, не по догадке.
//!
//! Отступление от плана: BodyInterface не вводим — граница API в одном крейте
//! это модульная видимость. TODO(phase8): вернуться при параллелизме.

use crate::aabox::AABox;
use crate::collision_filter::CollisionGroup;
use crate::hash::{FNV_OFFSET, StableHash};
use crate::prim::{isqrt_u128, Fixed};
use crate::quat::Quat;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::shapes::Shape;
use crate::vec3::Vec3;

/// Максимум тел: 2^24 (как Jolt cMaxBodies).
pub const MAX_BODY_INDEX: u32 = 0x00FF_FFFF;

/// Идентификатор тела. Биты: [generation:8 | index:24].
#[derive(Copy, Clone, PartialEq, Eq, Hash, Debug)]
pub struct BodyId(u32);

impl BodyId {
	pub const INVALID: Self = Self(u32::MAX);

	#[inline]
	pub const fn new(index: u32, generation: u8) -> Self {
		assert!(index <= MAX_BODY_INDEX, "BodyId: index за пределами 24 бит");
		let raw = ((generation as u32) << 24) | index;
		assert!(Self(raw).is_valid(), "BodyId: зарезервированное значение INVALID");
		Self(raw)
	}

	/// Упакованное значение [generation:8 | index:24] — для детерминированной
	/// сортировки пар. Поле закрыто: некорректный generation нельзя сконструировать.
	#[inline]
	pub const fn raw(self) -> u32 {
		self.0
	}

	#[inline]
	pub const fn index(self) -> u32 {
		self.0 & MAX_BODY_INDEX
	}

	#[inline]
	pub const fn generation(self) -> u8 {
		(self.0 >> 24) as u8
	}

	#[inline]
	pub const fn is_invalid(self) -> bool {
		self.0 == u32::MAX
	}

	/// `INVALID` зарезервирован: он не может быть ключом слота/пары.
	#[inline]
	pub const fn is_valid(self) -> bool {
		!self.is_invalid()
	}

	/// Чтение с валидацией, не мутирует получателя до успеха.
	pub fn read_state(recorder: &mut StateRecorder) -> Result<Self, StateError> {
		let raw = recorder.read_u32()?;
		if !Self(raw).is_valid() {
			return Err(StateError::InvalidBodyId(raw));
		}
		Ok(Self(raw))
	}
}

impl StableHash for BodyId {
	#[inline]
	fn stable_hash(&self, h: &mut u64) {
		self.0.stable_hash(h);
	}
}

impl SaveState for BodyId {
	fn save_state(&self, recorder: &mut StateRecorder) {
		recorder.write_u32(self.0);
	}
	fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
		*self = BodyId::read_state(recorder)?;
		Ok(())
	}
}

/// Статичное / кинематическое / динамическое. Порядок = сериализация: не менять.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum MotionType {
	Static = 0,
	Kinematic = 1,
	Dynamic = 2,
}

impl StableHash for MotionType {
	#[inline]
	fn stable_hash(&self, h: &mut u64) {
		(*self as u8).stable_hash(h);
	}
}

/// Настройки создания тела (аналог JPH BodyCreationSettings).
#[derive(Clone, Debug)]
pub struct BodyCreationSettings {
	pub motion_type: MotionType,
	pub position: Vec3,
	/// Должен быть единичным (debug_assert в Body::new).
	pub rotation: Quat,
	pub linear_velocity: Vec3,
	pub angular_velocity: Vec3,
	/// Масса динамического тела; <= 0 -> трактуем как static (политика Jolt).
	pub mass: Fixed,
	/// Форма тела обязательна: bounds и инерция всегда берутся из неё
	/// (Jolt: Settings → Shape). Никаких бескодовых тел с одними AABB.
	pub shape: Shape,
	pub object_layer: u16,
	/// Группа для `GroupFilter`. INVALID — сталкивается со всеми.
	pub collision_group: CollisionGroup,
}

/// Сфера отслеживания покоя (аналог `JPH::Sphere` в `mSleepTestSpheres`).
/// Jolt расширяет sphere до текущей контрольной точки; если радиус превысил
/// `mPointVelocitySleepThreshold * mTimeBeforeSleep`, таймер сбрасывается.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SleepSphere {
	pub center: Vec3,
	pub radius: Fixed,
}

impl SleepSphere {
	#[inline]
	pub fn at(point: Vec3) -> Self {
		Self { center: point, radius: Fixed::ZERO }
	}

	/// Минимальная сфера, включающая предыдущую sphere и `point`.
	pub fn encapsulate(&mut self, point: Vec3) {
		let dx = point.x.raw() - self.center.x.raw();
		let dy = point.y.raw() - self.center.y.raw();
		let dz = point.z.raw() - self.center.z.raw();
		let d2 = (dx as i128).saturating_mul(dx as i128)
			.saturating_add((dy as i128).saturating_mul(dy as i128))
			.saturating_add((dz as i128).saturating_mul(dz as i128));
		let r = self.radius.raw() as i128;
		if d2 <= r.saturating_mul(r) {
			return;
		}
		let d = isqrt_u128(d2 as u128) as i64;
		let new_radius = (self.radius.raw() + d) / 2;
		let delta = new_radius - self.radius.raw();
		// (delta / d) без двойного округления: всё в целых raw-единицах Q16.16.
		let scale = Fixed::from_raw((((delta as i128) << 16) / d as i128) as i64);
		self.center = self.center + (point - self.center) * scale;
		self.radius = Fixed::from_raw(new_radius);
	}
}

impl SaveState for SleepSphere {
	fn save_state(&self, recorder: &mut StateRecorder) {
		self.center.save_state(recorder);
		self.radius.save_state(recorder);
	}

	fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
		self.center.restore_state(recorder)?;
		self.radius.restore_state(recorder)?;
		Ok(())
	}
}

impl StableHash for SleepSphere {
	fn stable_hash(&self, h: &mut u64) {
		self.center.stable_hash(h);
		self.radius.stable_hash(h);
	}
}

/// Динамические свойства движения (аналог JPH MotionProperties).
/// У static/kinematic — None: их нельзя разгонять импульсами.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionProperties {
	pub linear_velocity: Vec3,
	pub angular_velocity: Vec3,
	pub inverse_mass: Fixed,
	pub inverse_inertia: Vec3,
	pub linear_damping: Fixed,
	pub angular_damping: Fixed,
	/// Накопленное время ниже порога сна; сон решается по островам.
	pub sleep_timer: Fixed,
	/// Три контрольные точки покоя: COM и концы двух главных осей bounds.
	pub sleep_spheres: [SleepSphere; 3],
}

impl SaveState for MotionProperties {
    /// Порядок зафиксирован: скорости, обратные массы/инерции, демпфирование,
    /// таймер сна, три сферы покоя. Демпфирование — static-конфиг, но хранится
    /// для точного реплея.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.linear_velocity.save_state(recorder);
        self.angular_velocity.save_state(recorder);
        self.inverse_mass.save_state(recorder);
        self.inverse_inertia.save_state(recorder);
        self.linear_damping.save_state(recorder);
        self.angular_damping.save_state(recorder);
        self.sleep_timer.save_state(recorder);
        for sphere in &self.sleep_spheres {
            sphere.save_state(recorder);
        }
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        self.linear_velocity.restore_state(recorder)?;
        self.angular_velocity.restore_state(recorder)?;
        self.inverse_mass.restore_state(recorder)?;
        self.inverse_inertia.restore_state(recorder)?;
        self.linear_damping.restore_state(recorder)?;
        self.angular_damping.restore_state(recorder)?;
        self.sleep_timer.restore_state(recorder)?;
        for sphere in &mut self.sleep_spheres {
            sphere.restore_state(recorder)?;
        }
        Ok(())
    }
}

/// Рантайм-состояние тела.
#[derive(Clone, Debug)]
pub struct Body {
	pub id: BodyId,
	pub motion_type: MotionType,
	pub object_layer: u16,
	/// Группа для `GroupFilter`. Как и форма, относится к статической
	/// конфигурации сцены: не входит в `StableHash` и `SaveState`. Это свойство
	/// модели, а не попытка сохранить physics-golden.
	pub collision_group: CollisionGroup,
	/// Форма обязательна (Jolt: BodySettings::mShape). Статичные данные,
	/// в хеш состояния не входят.
	pub shape: Shape,
	/// Позиция центра масс (v0: совпадает с origin).
	/// TODO(phase5): OffsetCenterOfMassShape разводит COM и origin.
	pub position: Vec3,
	pub rotation: Quat,
	/// Локальные bounds: из формы, либо запасные из Settings.
	pub local_bounds: AABox,
	/// Мировые bounds (обновляются интеграцией).
	pub world_bounds: AABox,
	/// Some только у динамических тел.
	pub motion: Option<MotionProperties>,
	/// Активные тела интегрируются; спящие — нет.
	pub is_active: bool,
}

impl Body {
	pub fn new(id: BodyId, settings: &BodyCreationSettings) -> Self {
		assert!(
			(settings.rotation.length_squared() - Fixed::ONE).abs() <= Fixed::from_raw(4),
			"Body::new: rotation не единичный (допуск 4 ulp)"
		);
		// Третьего состояния нет: Dynamic без положительной массы — это Static.
		// Иначе is_static() == false при отсутствии motion, и тело уходит в
		// broad phase/совершение пар как «движущееся», но не решается солвером.
		let motion_type = if settings.motion_type == MotionType::Dynamic && settings.mass <= Fixed::ZERO {
			MotionType::Static
		} else {
			settings.motion_type
		};
		let dynamic = motion_type == MotionType::Dynamic;
		assert!(
			!dynamic || !matches!(
				settings.shape,
				Shape::Plane(_)
					| Shape::StaticCompound(_)
					| Shape::Mesh(_)
					| Shape::HeightField(_)
					| Shape::Triangle(_)
			),
			"Body::new: plane/mesh/heightfield/static compound не могут быть динамическими (JPH MustBeStatic)"
		);
		let local_bounds = settings.shape.local_bounds();
		let world_bounds = settings.shape.world_bounds(settings.position, settings.rotation);
		let motion = dynamic.then(|| {
			let inverse_mass = Fixed::ONE / settings.mass;
			let inverse_inertia = settings.shape.inverse_inertia(settings.mass);
			MotionProperties {
				linear_velocity: settings.linear_velocity,
				angular_velocity: settings.angular_velocity,
				inverse_mass,
				inverse_inertia,
				linear_damping: Fixed::from_f64(0.05),
				angular_damping: Fixed::from_f64(0.05),
				sleep_timer: Fixed::ZERO,
				sleep_spheres: [SleepSphere::at(Vec3::zero()); 3],
			}
		});
		let mut body = Self {
			id,
			motion_type,
			object_layer: settings.object_layer,
			collision_group: settings.collision_group,
			shape: settings.shape,
			position: settings.position,
			rotation: settings.rotation,
			local_bounds,
			world_bounds,
			motion,
			is_active: dynamic,
		};
		body.reset_sleep_tracking();
		body
	}

	#[inline]
	pub fn is_static(&self) -> bool {
		self.motion_type == MotionType::Static
	}

	#[inline]
	pub fn is_dynamic(&self) -> bool {
		self.motion.is_some()
	}

	#[inline]
	pub fn is_kinematic(&self) -> bool {
		self.motion_type == MotionType::Kinematic
	}

	/// Мировые bounds из формы (8 повёрнутых углов).
	pub fn compute_world_bounds(&self) -> AABox {
		self.shape.world_bounds(self.position, self.rotation)
	}

	/// Три точки сна Jolt: COM и концы двух главных осей локальных bounds.
	/// Ось с минимальным extent исключается; tie-break повторяет
	/// `Vec3::GetLowestComponentIndex()` (x < y ? ... : ...).
	pub fn sleep_test_points(&self) -> [Vec3; 3] {
		let e = self.local_bounds.extent();
		let skip = if e.x < e.y {
			if e.z < e.x { 2 } else { 0 }
		} else if e.z < e.y {
			2
		} else {
			1
		};
		let axes = [Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
			Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO),
			Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::ONE)];
		let mut points = [self.position; 3];
		let mut slot = 1;
		for (index, (axis, extent)) in axes.iter().zip([e.x, e.y, e.z]).enumerate() {
			if index == skip {
				continue;
			}
			points[slot] = self.position + self.rotation.rotate_vec3(*axis * extent);
			slot += 1;
		}
		points
	}

	/// Пробуждение/создание: spheres нулевого радиуса вокруг текущих точек.
	pub fn reset_sleep_tracking(&mut self) {
		let points = self.sleep_test_points();
		if let Some(m) = self.motion.as_mut() {
			m.sleep_timer = Fixed::ZERO;
			for (sphere, point) in m.sleep_spheres.iter_mut().zip(points) {
				*sphere = SleepSphere::at(point);
			}
		}
	}

	/// Шаг отслеживания покоя. `false` — кто-то вышел за лимит движения,
	/// spheres и таймер уже сброшены (аналог `Body::UpdateSleepStateInternal`).
	pub fn update_sleep_tracking(&mut self, max_movement: Fixed) -> bool {
		let points = self.sleep_test_points();
		let m = self.motion.as_mut().expect("динамическое тело без motion");
		for i in 0..3 {
			m.sleep_spheres[i].encapsulate(points[i]);
			if m.sleep_spheres[i].radius > max_movement {
				for (sphere, point) in m.sleep_spheres.iter_mut().zip(points) {
					*sphere = SleepSphere::at(point);
				}
				m.sleep_timer = Fixed::ZERO;
				return false;
			}
		}
		true
	}
}

impl Body {
    /// `id` уже прочитан и проверен `BodyManager`; остальные поля идут строго
    /// в том же порядке, что и в `save_state`. При ошибке `self` не меняется.
    pub(crate) fn restore_fields(&mut self, recorder: &mut StateRecorder, id: BodyId) -> Result<(), StateError> {
        let slot = id.index();
        let motion_type = match recorder.read_u8()? {
            0 => MotionType::Static,
            1 => MotionType::Kinematic,
            2 => MotionType::Dynamic,
            tag => return Err(StateError::InvalidTag(tag)),
        };
        let object_layer = recorder.read_u32()? as u16;

        // Форма и группа — статическая сцена. Они не сериализуются телами,
        // но их подпись обязана совпадать с заранее созданной сценой.
        let mut saved_shape = 0u64;
        saved_shape.restore_state(recorder)?;
        let mut scene_shape = FNV_OFFSET;
        self.shape.stable_hash(&mut scene_shape);
        if saved_shape != scene_shape {
            return Err(StateError::SceneMismatch { slot, field: "форма" });
        }
        let mut saved_group = CollisionGroup::INVALID;
        saved_group.restore_state(recorder)?;
        if saved_group != self.collision_group {
            return Err(StateError::SceneMismatch { slot, field: "группа" });
        }

        let mut position = Vec3::zero();
        position.restore_state(recorder)?;
        let mut rotation = Quat::identity();
        rotation.restore_state(recorder)?;
        if (rotation.length_squared() - Fixed::ONE).abs() > Fixed::from_raw(4) {
            return Err(StateError::InvalidBodyState { slot });
        }
        let mut local_bounds = AABox::zero();
        local_bounds.restore_state(recorder)?;
        let mut world_bounds = AABox::zero();
        world_bounds.restore_state(recorder)?;
        let is_active = recorder.read_bool()?;
        let has_motion = recorder.read_bool()?;
        if (motion_type == MotionType::Dynamic) != has_motion {
            return Err(StateError::InvalidBodyState { slot });
        }
        let motion = if has_motion {
            let mut m = MotionProperties {
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                inverse_mass: Fixed::ZERO,
                inverse_inertia: Vec3::zero(),
                linear_damping: Fixed::ZERO,
                angular_damping: Fixed::ZERO,
                sleep_timer: Fixed::ZERO,
                sleep_spheres: [SleepSphere::at(Vec3::zero()); 3],
            };
            m.restore_state(recorder)?;
            Some(m)
        } else {
            None
        };

        self.id = id;
        self.motion_type = motion_type;
        self.object_layer = object_layer;
        self.position = position;
        self.rotation = rotation;
        self.local_bounds = local_bounds;
        self.world_bounds = world_bounds;
        self.is_active = is_active;
        self.motion = motion;
        Ok(())
    }
}

impl SaveState for Body {
    /// В снимке лежат id, динамические поля и подпись статической сцены.
    /// Сама форма и группа телом не сериализуются: они воссоздаются заранее
    /// и сверяются при restore, чтобы не было тихой подмены геометрии.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.id.save_state(recorder);
        recorder.write_u8(self.motion_type as u8);
        recorder.write_u32(self.object_layer as u32);
        let mut shape = FNV_OFFSET;
        self.shape.stable_hash(&mut shape);
        shape.save_state(recorder);
        self.collision_group.save_state(recorder);
        self.position.save_state(recorder);
        self.rotation.save_state(recorder);
        self.local_bounds.save_state(recorder);
        self.world_bounds.save_state(recorder);
        recorder.write_bool(self.is_active);
        recorder.write_bool(self.motion.is_some());
        if let Some(m) = &self.motion {
            m.save_state(recorder);
        }
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        let id = BodyId::read_state(recorder)?;
        self.restore_fields(recorder, id)
    }
}

impl StableHash for Body {
	/// Порядок полей фиксирован: id, motion_type, layer, position, rotation,
	/// bounds, active, motion (if any).
	fn stable_hash(&self, h: &mut u64) {
		self.id.stable_hash(h);
		self.motion_type.stable_hash(h);
		self.object_layer.stable_hash(h);
		self.position.stable_hash(h);
		self.rotation.stable_hash(h);
		self.world_bounds.stable_hash(h);
		self.is_active.stable_hash(h);
		match &self.motion {
			Some(m) => {
				true.stable_hash(h);
				m.linear_velocity.stable_hash(h);
				m.angular_velocity.stable_hash(h);
				m.inverse_mass.stable_hash(h);
				m.inverse_inertia.stable_hash(h);
				m.sleep_timer.stable_hash(h);
				for sphere in &m.sleep_spheres {
					sphere.stable_hash(h);
				}
			}
			None => false.stable_hash(h),
		}
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn isqrt_exact_on_squares_and_floor_between() {
		for n in [0u128, 1, 4, 9, 100, 1_000_000, 1 << 40] {
			let root = isqrt_u128(n);
			assert!(root * root <= n && (root + 1) * (root + 1) > n, "isqrt({n}) = {root}");
		}
		assert_eq!(isqrt_u128(15), 3);
	}

	#[test]
	fn sleep_sphere_grows_to_half_distance() {
		let mut sphere = SleepSphere::at(Vec3::zero());
		let point = Vec3::new(Fixed::from_raw(1024), Fixed::ZERO, Fixed::ZERO);
		sphere.encapsulate(point);
		assert_eq!(sphere.radius, Fixed::from_raw(512));
		let before = sphere;
		sphere.encapsulate(point);
		assert_eq!(sphere, before, "точка внутри sphere не меняет её");

		sphere.encapsulate(Vec3::new(Fixed::from_raw(2048), Fixed::ZERO, Fixed::ZERO));
		assert_eq!(sphere.radius, Fixed::from_raw(1024), "дальняя точка расширяет sphere");
	}

	fn settings(motion: MotionType, mass: Fixed, rotation: Quat) -> BodyCreationSettings {
		BodyCreationSettings {
			motion_type: motion,
			position: Vec3::zero(),
			rotation,
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass,
			shape: crate::shapes::BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		}
	}

	#[test]
	fn body_id_never_uses_reserved_invalid_value() {
		let ok = BodyId::new(MAX_BODY_INDEX, 254);
		assert!(ok.is_valid());
		assert!(
			std::panic::catch_unwind(|| BodyId::new(MAX_BODY_INDEX, u8::MAX)).is_err(),
			"индекс MAX + generation 255 — зарезервированное значение INVALID"
		);

		let mut r = StateRecorder::new();
		r.write_u32(u32::MAX);
		assert!(matches!(
			BodyId::read_state(&mut r),
			Err(StateError::InvalidBodyId(u32::MAX))
		));
	}

	#[test]
	fn dynamic_mass_non_positive_is_static() {
		for mass in [Fixed::ZERO, Fixed::from_int(-1)] {
			let body = Body::new(BodyId::new(0, 1), &settings(MotionType::Dynamic, mass, Quat::identity()));
			assert!(body.is_static(), "Dynamic с массой {mass:?} не должен оставаться Dynamic");
			assert!(!body.is_dynamic());
			assert!(body.motion.is_none());
		}
	}

	#[test]
	fn rotation_tolerance_is_four_ulp() {
		let id = BodyId::new(0, 1);
		// length_squared даёт 2 ulp на 1 ulp компоненты w: 2 → ровно предел.
		let at_limit = Quat::new(Fixed::ZERO, Fixed::ZERO, Fixed::ZERO, Fixed::ONE + Fixed::from_raw(2));
		let body = Body::new(id, &settings(MotionType::Static, Fixed::ONE, at_limit));
		assert_eq!(body.rotation.length_squared(), Fixed::ONE + Fixed::from_raw(4));

		let too_loose = Quat::new(Fixed::ZERO, Fixed::ZERO, Fixed::ZERO, Fixed::ONE + Fixed::from_raw(3));
		assert!(
			std::panic::catch_unwind(|| Body::new(id, &settings(MotionType::Static, Fixed::ONE, too_loose))).is_err(),
			"допуск 4.0 больше не разрешён"
		);
	}
}
