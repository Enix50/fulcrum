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
use crate::hash::StableHash;
use crate::prim::Fixed;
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
		Self(((generation as u32) << 24) | index)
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
		*self = BodyId(recorder.read_u32()?);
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
	/// Запасные bounds, если форма не задана.
	pub bounds: AABox,
	/// Форма тела: если Some, bounds и инерция берутся из неё (Jolt: Settings → Shape).
	pub shape: Option<Shape>,
	pub object_layer: u16,
	/// Группа для `GroupFilter`. По умолчанию INVALID — сталкивается со всеми.
	pub collision_group: CollisionGroup,
}

impl Default for BodyCreationSettings {
	fn default() -> Self {
		Self {
			motion_type: MotionType::Static,
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			bounds: AABox::zero(),
			shape: None,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		}
	}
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

/// Целочисленный квадратный корень без float и без переполнения i128.
fn isqrt_u128(n: u128) -> u128 {
	if n == 0 {
		return 0;
	}
	let bits = 128 - n.leading_zeros();
	let mut x = 1u128 << ((bits + 1) / 2);
	loop {
		let y = (x + n / x) >> 1;
		if y >= x {
			break;
		}
		x = y;
	}
	while x > n / x.max(1) {
		x -= 1;
	}
	while (x + 1) <= n / (x + 1) {
		x += 1;
	}
	x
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
	/// конфигурации сцены: не входит в `StableHash` и `SaveState`, поэтому
	/// формат FCL1 и golden-хеши остаются прежними.
	pub collision_group: CollisionGroup,
	/// Форма (box/sphere/plane). Статичные данные, в хеш состояния не входят.
	pub shape: Option<Shape>,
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
		debug_assert!((settings.rotation.length_squared() - Fixed::ONE).abs() <= Fixed::from_int(4), "Body::new: rotation не единичный");
		let dynamic = settings.motion_type == MotionType::Dynamic && settings.mass > Fixed::ZERO;
		debug_assert!(
			!dynamic || !matches!(
				settings.shape,
				Some(
					Shape::Plane(_)
						| Shape::StaticCompound(_)
						| Shape::Mesh(_)
						| Shape::HeightField(_)
						| Shape::Triangle(_)
				)
			),
			"Body::new: plane/mesh/heightfield/static compound не могут быть динамическими (JPH MustBeStatic)"
		);
		let local_bounds = match settings.shape {
			Some(shape) => shape.local_bounds(),
			None => settings.bounds,
		};
		let world_bounds = match settings.shape {
			Some(shape) => shape.world_bounds(settings.position, settings.rotation),
			None => local_bounds.translated(settings.position),
		};
		let motion = dynamic.then(|| {
			let inverse_mass = Fixed::ONE / settings.mass;
			let inverse_inertia = match settings.shape {
				Some(shape) => shape.inverse_inertia(settings.mass),
				None => {
					// Запасной путь без формы: инерция по bounds (Фаза 1).
					let e = settings.bounds.extent();
					let twelve = Fixed::from_int(12);
					Vec3::new(
						inverse_mass * twelve / (e.y * e.y + e.z * e.z).max(Fixed::EPSILON),
						inverse_mass * twelve / (e.x * e.x + e.z * e.z).max(Fixed::EPSILON),
						inverse_mass * twelve / (e.x * e.x + e.y * e.y).max(Fixed::EPSILON),
					)
				}
			};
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
			motion_type: settings.motion_type,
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

	/// Мировые bounds из формы (8 углов) или из запасных локальных bounds.
	pub fn compute_world_bounds(&self) -> AABox {
		match self.shape {
			Some(shape) => shape.world_bounds(self.position, self.rotation),
			None => self.local_bounds.translated(self.position),
		}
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

impl SaveState for Body {
    /// Форма не сохраняется: это статическая конфигурация сцены, которая
    /// воссоздаётся созданием тел до restore_state.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.id.save_state(recorder);
        recorder.write_u8(self.motion_type as u8);
        recorder.write_u32(self.object_layer as u32);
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
        self.id.restore_state(recorder)?;
        self.motion_type = match recorder.read_u8()? {
            0 => MotionType::Static,
            1 => MotionType::Kinematic,
            2 => MotionType::Dynamic,
            tag => return Err(StateError::InvalidTag(tag)),
        };
        self.object_layer = recorder.read_u32()? as u16;
        self.position.restore_state(recorder)?;
        self.rotation.restore_state(recorder)?;
        self.local_bounds.restore_state(recorder)?;
        self.world_bounds.restore_state(recorder)?;
        self.is_active = recorder.read_bool()?;
        let has_motion = recorder.read_bool()?;
        if has_motion {
            let mut m = self.motion.unwrap_or(MotionProperties {
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                inverse_mass: Fixed::ZERO,
                inverse_inertia: Vec3::zero(),
                linear_damping: Fixed::ZERO,
                angular_damping: Fixed::ZERO,
                sleep_timer: Fixed::ZERO,
                sleep_spheres: [SleepSphere::at(Vec3::zero()); 3],
            });
            m.restore_state(recorder)?;
            self.motion = Some(m);
        } else {
            self.motion = None;
        }
        Ok(())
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
}
