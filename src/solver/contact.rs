//! ContactConstraintManager — SI-солвер (Erin Catto) + двойной кэш Jolt.
//!
//! Течение одного тика:
//!   1) read-cache → начальные импульсы контактов (warm starting);
//!   2) N итераций нормали + 2D-трения с кулоновским конусом;
//!   3) write-cache становится read-cache на следующем шаге.
//!
//! Всё в Fixed: k-коэффициенты считаются в Q48.16, никаких float-ветвлений.
//! Псевдо-скоростной position pass (NGS) идёт отдельно и в кэш не пишется.

use std::collections::BTreeMap;

use crate::body::{Body, BodyId};
use crate::body_manager::BodyManager;
use crate::narrowphase::manifold::ContactManifold;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::shapes::ShapeType;
use crate::vec3::Vec3;
use crate::FIXED_DT;

/// Ключ кэша: упорядоченная пара + индекс точки в отсортированном многообразии.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ContactKey {
	pub a: u32,
	pub b: u32,
	pub index: u16,
}

/// Накопленные импульсы точки. Хранятся в Q48.16 — запаса хватает для стека.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ContactCache {
	pub normal_impulse: Fixed,
	pub tangent_impulse: [Fixed; 2],
}

impl Default for ContactCache {
	fn default() -> Self {
		Self { normal_impulse: Fixed::ZERO, tangent_impulse: [Fixed::ZERO; 2] }
	}
}

/// Идентичность точки для общих пар — локальные координаты на обеих телах.
/// Jolt переносит накопленный импульс, только если обе координаты совпадают
/// с прошлым шагом в пределах 1 см (`mContactPointPreserveLambdaMaxDistSq`).
/// Локальные координаты едут вместе с телом, поэтому swap manifold не ломает
/// сопоставление (в отличие от индекса в массиве точек).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ContactIdentity {
	pub local_a: Vec3,
	pub local_b: Vec3,
}

#[derive(Copy, Clone, Debug)]
struct GeneralCachedPoint {
	identity: ContactIdentity,
	cache: ContactCache,
}

/// Общий кэш для пар с ConvexHull/Capsule/StaticCompound: `(raw a, raw b)` → точки.
type GeneralCache = BTreeMap<(u32, u32), Vec<GeneralCachedPoint>>;

const PRESERVE_DIST_SQ: Fixed = Fixed::from_f64(0.0001); // (1 см)²
/// Маркер дополнительной секции в `StateRecorder`: старые снимки его не имеют
/// (там сразу идёт накопитель времени), поэтому секция читается по peek.
const GENERAL_CACHE_MAGIC: u32 = 0x4643_4C31; // "FCL1"

/// Глубокое перекрытие (спавн тел в одной точке) не должно уходить в скорость:
/// баумгарт давал до 4 м/с и «выстреливал» тела, добавляя ~4 Дж кинетики.
/// Сейчас политика включена только для general-пар (ConvexHull/Capsule);
/// глубокую часть разбирает NGS. Расширение на box/sphere/plane и compound —
/// осознанная смена физики с перепечаткой physics-golden (см. docs/PLAN.md).
const DEEP_OVERLAP: Fixed = Fixed::from_f64(0.05);
const DEEP_BIAS_CAP: Fixed = Fixed::from_f64(0.5);
const DEEP_POSITION_CAP: Fixed = Fixed::from_f64(0.05);

/// Параметры солвера версии 0: трение 0.5, упругость выключена (стек),
/// slop 1 мм, баумгарт 0.2, мягкий шаг на малых проникновениях. Значения —
/// версионируемый physics-golden контракт, а не запрет на смену механики.
#[derive(Copy, Clone, Debug)]
pub struct ContactSettings {
	pub friction: Fixed,
	pub restitution: Fixed,
	/// Ниже этой скорости упругость не применяется (анти-дребезг).
	pub restitution_threshold: Fixed,
	pub slop: Fixed,
	pub baumgarte: Fixed,
	pub max_bias: Fixed,
	/// Добавляется к эффективной массе в зоне slop.
	pub softness: Fixed,
	pub iterations: usize,
	pub position_iterations: usize,
}

impl Default for ContactSettings {
	fn default() -> Self {
		Self {
			friction: Fixed::from_f64(0.5),
			restitution: Fixed::ZERO,
			restitution_threshold: Fixed::ONE,
			slop: Fixed::from_f64(0.001),
			baumgarte: Fixed::from_f64(0.2),
			max_bias: Fixed::from_int(4),
			softness: Fixed::from_f64(0.01),
			iterations: 8,
			position_iterations: 2,
		}
	}
}

#[derive(Clone, Debug)]
struct Constraint {
	key: ContactKey,
	a: BodyId,
	b: BodyId,
	r_a: Vec3,
	r_b: Vec3,
	normal: Vec3,
	tangents: [Vec3; 2],
	penetration: Fixed,
	initial_vn: Fixed,
	k_n: Fixed,
	k_t: [Fixed; 2],
	inv_mass_a: Fixed,
	inv_mass_b: Fixed,
	inv_inertia_a: Vec3,
	inv_inertia_b: Vec3,
	rotation_a: Quat,
	rotation_b: Quat,
	normal_impulse: Fixed,
	tangent_impulse: [Fixed; 2],
	/// Сколько точек в многообразии: NGS делит коррекцию поровну между ними,
	/// иначе 4 точки с одинаковой глубиной дают 4-кратное разведение тел.
	n_points: usize,
	/// Политика глубокого проникновения: сейчас только ConvexHull/Capsule.
	/// Расширение на остальные пары требует новой версии physics-golden.
	deep_policy: bool,
	/// Для general/sub-shape пар импульс ищется по локальным точкам, а не по
	/// индексу. Для остальных пар пока активен индексный ключ FCL1; перевод
	/// всех пар на identity — отдельная версия кэша (FCL2).
	identity: Option<ContactIdentity>,
}

/// I⁻¹ в мире: поворот в локальную систему, диагональное масштабирование,
/// поворот обратно. Инверсия инерции хранится в локальных осях тела.
#[inline]
fn world_inv_inertia(rotation: Quat, inv: Vec3, v: Vec3) -> Vec3 {
	let local = rotation.conjugate().rotate_vec3(v);
	let scaled = Vec3::new(local.x * inv.x, local.y * inv.y, local.z * inv.z);
	rotation.rotate_vec3(scaled)
}

#[inline]
fn one_k(inv_mass: Fixed, inv_inertia: Vec3, rotation: Quat, r: Vec3, dir: Vec3) -> Fixed {
	let rn = r.cross(dir);
	inv_mass + world_inv_inertia(rotation, inv_inertia, rn).dot(rn)
}

#[inline]
fn point_velocity(body: &Body, r: Vec3) -> Vec3 {
	match &body.motion {
		Some(m) => m.linear_velocity + m.angular_velocity.cross(r),
		None => Vec3::zero(),
	}
}

fn tangent_basis(n: Vec3) -> [Vec3; 2] {
	let ax = if n.x.abs() <= n.y.abs() && n.x.abs() <= n.z.abs() {
		Vec3::axis_x()
	} else if n.y.abs() <= n.z.abs() {
		Vec3::axis_y()
	} else {
		Vec3::axis_z()
	};
	let t1 = n.cross(ax).normalized();
	let t2 = n.cross(t1).normalized();
	[t1, t2]
}

fn inertia_of(body: &Body) -> (Fixed, Vec3) {
	match &body.motion {
		Some(m) => (m.inverse_mass, m.inverse_inertia),
		None => (Fixed::ZERO, Vec3::zero()),
	}
}

#[inline]
fn local_point(body: &Body, world: Vec3) -> Vec3 {
	body.rotation.conjugate().rotate_vec3(world - body.position)
}

/// По Jolt ищем старую точку по обеим локальным координатам. Ближайшая
/// в пределах 1 см по каждой из них забирает накопленный импульс; при равенстве
/// расстояний побеждает первая в детерминированном порядке обхода.
fn general_cached(
	cache: &GeneralCache,
	pair: (u32, u32),
	identity: ContactIdentity,
) -> Option<ContactCache> {
	let entries = cache.get(&pair)?;
	let mut best: Option<(Fixed, ContactCache)> = None;
	for entry in entries {
		let da = (identity.local_a - entry.identity.local_a).length_squared();
		if da > PRESERVE_DIST_SQ {
			continue;
		}
		let db = (identity.local_b - entry.identity.local_b).length_squared();
		if db > PRESERVE_DIST_SQ {
			continue;
		}
		let d2 = da + db;
		if best.map_or(true, |(bd, _)| d2 < bd) {
			best = Some((d2, entry.cache));
		}
	}
	best.map(|(_, c)| c)
}

/// Канал manifold → constraint: вход — `ContactManifold` любой формы (box,
/// sphere, plane); солвер не знает о типе формы и работает только с точками,
/// нормалью и массами. TODO(phase7): добавить общие joint-ограничения.
fn build(
	bodies: &BodyManager,
	manifolds: &[ContactManifold],
	cache: &BTreeMap<ContactKey, ContactCache>,
	general_cache: &GeneralCache,
) -> Vec<Constraint> {
	let mut out = Vec::new();
	for m in manifolds {
		let (ba, bb) = (bodies.get(m.a), bodies.get(m.b));
		let general = |body: &Body| matches!(
			body.shape.shape_type(),
			ShapeType::ConvexHull | ShapeType::Capsule);
		// У compound/mesh/heightfield одна пара тел даёт несколько многообразий;
		// индекс точки в них не совпадает. Локальные координаты едут с
		// родителем, поэтому по ним импульсы разных под-форм не склеиваются.
		let positional = |body: &Body| matches!(
			body.shape.shape_type(),
			ShapeType::ConvexHull | ShapeType::Capsule);
		let has_sub_shape = !m.sub_a.is_empty() || !m.sub_b.is_empty();
		let deep_policy = general(ba) || general(bb);
		let use_identity = positional(ba) || positional(bb) || has_sub_shape;
		let pair = (m.a.raw(), m.b.raw());
		let n = m.normal.normalized();
		let tangents = tangent_basis(n);
		let (ima, iia) = inertia_of(ba);
		let (imb, iib) = inertia_of(bb);
		for (index, p) in m.points.iter().enumerate() {
			let key = ContactKey { a: pair.0, b: pair.1, index: index as u16 };
			let identity = if use_identity {
				Some(ContactIdentity {
					local_a: local_point(ba, p.position),
					local_b: local_point(bb, p.position),
				})
			} else {
				None
			};
			// Для под-форм индексный ключ не уникален: он сбрасывается в 0 в
			// каждом manifold. Старый FCL1-кэш остаётся только для обычных пар.
			let cached = if has_sub_shape {
				identity
					.and_then(|id| general_cached(general_cache, pair, id))
					.unwrap_or_default()
			} else {
				identity
					.and_then(|id| general_cached(general_cache, pair, id))
					.or_else(|| cache.get(&key).copied())
					.unwrap_or_default()
			};
			let r_a = p.position - ba.position;
			let r_b = p.position - bb.position;
			let initial_vn = (point_velocity(bb, r_b) - point_velocity(ba, r_a)).dot(n);
			out.push(Constraint {
				key,
				a: m.a,
				b: m.b,
				r_a,
				r_b,
				normal: n,
				tangents,
				penetration: p.penetration,
				initial_vn,
				k_n: one_k(ima, iia, ba.rotation, r_a, n)
					+ one_k(imb, iib, bb.rotation, r_b, n),
				k_t: tangents.map(|t| {
					one_k(ima, iia, ba.rotation, r_a, t)
						+ one_k(imb, iib, bb.rotation, r_b, t)
				}),
				inv_mass_a: ima,
				inv_mass_b: imb,
				inv_inertia_a: iia,
				inv_inertia_b: iib,
				rotation_a: ba.rotation,
				rotation_b: bb.rotation,
				normal_impulse: cached.normal_impulse,
				tangent_impulse: cached.tangent_impulse,
				n_points: m.points.len(),
				deep_policy,
				identity,
			});
		}
	}
	out
}

/// Импульс всегда прикладывается к B со знаком +, к A со знаком −.
fn apply_impulse(bodies: &mut BodyManager, c: &Constraint, impulse: Vec3) {
	{
		let b = bodies.get_mut(c.b);
		if let Some(m) = &mut b.motion {
			m.linear_velocity = m.linear_velocity + impulse * c.inv_mass_b;
			let dw = world_inv_inertia(c.rotation_b, c.inv_inertia_b, c.r_b.cross(impulse));
			m.angular_velocity = m.angular_velocity + dw;
		}
	}
	{
		let a = bodies.get_mut(c.a);
		if let Some(m) = &mut a.motion {
			m.linear_velocity = m.linear_velocity - impulse * c.inv_mass_a;
			let dw = world_inv_inertia(c.rotation_a, c.inv_inertia_a, c.r_a.cross(impulse));
			m.angular_velocity = m.angular_velocity - dw;
		}
	}
}

fn relative_velocity(bodies: &BodyManager, c: &Constraint) -> Vec3 {
	point_velocity(bodies.get(c.b), c.r_b) - point_velocity(bodies.get(c.a), c.r_a)
}

/// Псевдо-импульс меняет только позицию/ориентацию, не скорости (NGS).
fn apply_position_correction(bodies: &mut BodyManager, c: &Constraint, impulse: Vec3) {
	{
		let b = bodies.get_mut(c.b);
		b.position = b.position + impulse * c.inv_mass_b;
		// NGS v0: только линейные псевдо-импульсы. Вращательные не применяются —
		// без совместного решения по якорям они раскачивают стек.
		b.world_bounds = b.compute_world_bounds();
	}
	{
		let a = bodies.get_mut(c.a);
		a.position = a.position - impulse * c.inv_mass_a;
		a.world_bounds = a.compute_world_bounds();
	}
}

#[derive(Clone, Debug)]
pub struct ContactConstraintManager {
	read: BTreeMap<ContactKey, ContactCache>,
	write: BTreeMap<ContactKey, ContactCache>,
	/// Общие формы: импульс привязан к локальным точкам, а не к индексу.
	general_read: GeneralCache,
	general_write: GeneralCache,
}

impl Default for ContactConstraintManager {
	fn default() -> Self {
		Self::new()
	}
}

impl ContactConstraintManager {
	pub fn new() -> Self {
		Self {
			read: BTreeMap::new(),
			write: BTreeMap::new(),
			general_read: BTreeMap::new(),
			general_write: BTreeMap::new(),
		}
	}

	#[inline]
	pub fn cache_len(&self) -> usize {
		self.read.len()
	}

	#[inline]
	pub fn cached(&self, key: ContactKey) -> Option<ContactCache> {
		self.read.get(&key).copied()
	}

	/// Удалить все записи уничтоженного тела (иначе карта растёт мёртвым грузом).
	pub fn drop_body(&mut self, id: BodyId) {
		self.invalidate_body(id);
	}

	/// Jolt `InvalidateContactCacheForBody`: смена формы делает warm-start
	/// недействительным. Используется и при удалении тела.
	pub fn invalidate_body(&mut self, id: BodyId) {
		let raw = id.raw();
		self.read.retain(|k, _| k.a != raw && k.b != raw);
		self.write.retain(|k, _| k.a != raw && k.b != raw);
		self.general_read.retain(|p, _| p.0 != raw && p.1 != raw);
		self.general_write.retain(|p, _| p.0 != raw && p.1 != raw);
	}

	/// Один полный velocity pass: warm start → итерации → подготовка write-кэша.
	/// Для отрицательной `penetration` солвер ограничивает сближение до
	/// `gap / FIXED_DT`, не создавая позиционного импульса.
	pub fn solve_velocity(
		&mut self,
		bodies: &mut BodyManager,
		manifolds: &[ContactManifold],
		settings: &ContactSettings,
	) {
		let mut cs = build(bodies, manifolds, &self.read, &self.general_read);
		for c in &cs {
			let warm = c.normal * c.normal_impulse
				+ c.tangents[0] * c.tangent_impulse[0]
				+ c.tangents[1] * c.tangent_impulse[1];
			apply_impulse(bodies, c, warm);
		}

		for _ in 0..settings.iterations {
			for c in &mut cs {
				if c.k_n <= Fixed::ZERO {
					continue;
				}
				let rel = relative_velocity(bodies, c);
				let vn = rel.dot(c.normal);
				let baum = settings.baumgarte
					* (c.penetration - settings.slop).max(Fixed::ZERO)
					/ FIXED_DT;
				let restitution = if c.initial_vn < -settings.restitution_threshold {
					-settings.restitution * c.initial_vn
				} else {
					Fixed::ZERO
				};
				let cap = if c.deep_policy && c.penetration > DEEP_OVERLAP {
					DEEP_BIAS_CAP
				} else {
					settings.max_bias
				};
				let mut bias = (baum + restitution).min(cap);
				if c.penetration < Fixed::ZERO {
					// Наш якобиан — (v_b - v_a)·n, поэтому цель = min(0, p/dt).
					// lambda >= 0 означает: пока сближение медленнее цели,
					// импульс не вводится; при быстром сближении скорость
					// ограничивается так, чтобы дойти ровно до поверхности.
					let spec_target = (c.penetration / FIXED_DT).min(Fixed::ZERO);
					bias = bias + spec_target;
				}
				let k = if c.penetration <= settings.slop { c.k_n + settings.softness } else { c.k_n };
				let lambda = (bias - vn) / k;
				let next = (c.normal_impulse + lambda).max(Fixed::ZERO);
				let delta = next - c.normal_impulse;
				c.normal_impulse = next;
				apply_impulse(bodies, c, c.normal * delta);

				let limit = settings.friction * c.normal_impulse;
				for i in 0..2 {
					if c.k_t[i] <= Fixed::ZERO {
						continue;
					}
					let vt = relative_velocity(bodies, c).dot(c.tangents[i]);
					let lambda_t = -vt / c.k_t[i];
					let next_t = (c.tangent_impulse[i] + lambda_t).clamp(-limit, limit);
					let delta_t = next_t - c.tangent_impulse[i];
					c.tangent_impulse[i] = next_t;
					apply_impulse(bodies, c, c.tangents[i] * delta_t);
				}
			}
		}

		self.write.clear();
		self.general_write.clear();
		for c in cs {
			let cache = ContactCache {
				normal_impulse: c.normal_impulse,
				tangent_impulse: c.tangent_impulse,
			};
			self.write.insert(c.key, cache);
			// Индексная запись остаётся для совместимости формата и диагностики;
			// общие пары дополнительно привязываются к локальным точкам.
			if let Some(identity) = c.identity {
				self.general_write
					.entry((c.a.raw(), c.b.raw()))
					.or_default()
					.push(GeneralCachedPoint { identity, cache });
			}
		}
	}

	/// Одна NGS-итерация. Многообразия должны быть пересчитаны под текущие
	/// позиции — PhysicsSystem делает это перед каждым вызовом.
	pub fn solve_position_once(
		&self,
		bodies: &mut BodyManager,
		manifolds: &[ContactManifold],
		settings: &ContactSettings,
	) {
		// Пустой кэш: псевдо-импульсы не связаны с warm starting и не пишутся в кэш.
		let empty = BTreeMap::new();
		let empty_general = BTreeMap::new();
		for c in build(bodies, manifolds, &empty, &empty_general) {
			let depth = c.penetration - settings.slop;
			if depth <= Fixed::ZERO || c.k_n <= Fixed::ZERO {
				continue;
			}
			let share = Fixed::from_int(c.n_points as i64);
			let cap = if c.deep_policy && depth > DEEP_OVERLAP {
				DEEP_POSITION_CAP
			} else {
				settings.slop * Fixed::from_int(8)
			};
			let lambda = (depth / c.k_n / share).min(cap);
			apply_position_correction(bodies, &c, c.normal * lambda);
		}
	}

	/// Jolt: поменять кэши местами в конце шага.
	pub fn finish(&mut self) {
		std::mem::swap(&mut self.read, &mut self.write);
		std::mem::swap(&mut self.general_read, &mut self.general_write);
		self.write.clear();
		self.general_write.clear();
	}
}

impl SaveState for ContactConstraintManager {
	/// Кэш — часть детерминированного состояния: без него реплей с середины
	/// шага разойдётся по битам. Порядок — sorted BTreeMap по ключу.
	/// Секция общих пар добавлена с маркером: старые снимки читаются как есть.
	fn save_state(&self, recorder: &mut StateRecorder) {
		recorder.write_u32(self.read.len() as u32);
		for (key, cache) in &self.read {
			recorder.write_u32(key.a);
			recorder.write_u32(key.b);
			recorder.write_u32(key.index as u32);
			recorder.write_i64(cache.normal_impulse.raw());
			recorder.write_i64(cache.tangent_impulse[0].raw());
			recorder.write_i64(cache.tangent_impulse[1].raw());
		}

		recorder.write_u32(GENERAL_CACHE_MAGIC);
		let count = self.general_read.values().map(Vec::len).sum::<usize>();
		recorder.write_u32(count as u32);
		let write_vec = |r: &mut StateRecorder, v: Vec3| {
			r.write_i64(v.x.raw());
			r.write_i64(v.y.raw());
			r.write_i64(v.z.raw());
		};
		for (&pair, entries) in &self.general_read {
			for (index, entry) in entries.iter().enumerate() {
				recorder.write_u32(pair.0);
				recorder.write_u32(pair.1);
				recorder.write_u32(index as u32);
				write_vec(recorder, entry.identity.local_a);
				write_vec(recorder, entry.identity.local_b);
				recorder.write_i64(entry.cache.normal_impulse.raw());
				recorder.write_i64(entry.cache.tangent_impulse[0].raw());
				recorder.write_i64(entry.cache.tangent_impulse[1].raw());
			}
		}
	}

	fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
		let len = recorder.read_u32()? as usize;
		self.read.clear();
		self.write.clear();
		self.general_read.clear();
		self.general_write.clear();
		for _ in 0..len {
			let key = ContactKey {
				a: recorder.read_u32()?,
				b: recorder.read_u32()?,
				index: recorder.read_u32()? as u16,
			};
			let cache = ContactCache {
				normal_impulse: Fixed::from_raw(recorder.read_i64()?),
				tangent_impulse: [
					Fixed::from_raw(recorder.read_i64()?),
					Fixed::from_raw(recorder.read_i64()?),
				],
			};
			self.read.insert(key, cache);
		}

		// Старый снимок продолжается накопителем времени: его первое u32 не
		// равен маркеру, поэтому секцию не трогаем и оставляем general-кэш пустым.
		if recorder.peek_u32() == Ok(GENERAL_CACHE_MAGIC) {
			recorder.read_u32()?;
			let count = recorder.read_u32()? as usize;
			let read_vec = |r: &mut StateRecorder| -> Result<Vec3, StateError> {
				Ok(Vec3::new(
					Fixed::from_raw(r.read_i64()?),
					Fixed::from_raw(r.read_i64()?),
					Fixed::from_raw(r.read_i64()?),
				))
			};
			for _ in 0..count {
				let pair = (recorder.read_u32()?, recorder.read_u32()?);
				recorder.read_u32()?; // индекс в manifolds — только для отладки
				let identity = ContactIdentity {
					local_a: read_vec(recorder)?,
					local_b: read_vec(recorder)?,
				};
				let cache = ContactCache {
					normal_impulse: Fixed::from_raw(recorder.read_i64()?),
					tangent_impulse: [
						Fixed::from_raw(recorder.read_i64()?),
						Fixed::from_raw(recorder.read_i64()?),
					],
				};
				self.general_read.entry(pair).or_default()
					.push(GeneralCachedPoint { identity, cache });
			}
		}
		Ok(())
	}
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
	use super::*;

	#[test]
	fn cache_roundtrip() {
		let mut m = ContactConstraintManager::new();
		let key = ContactKey { a: 3, b: 7, index: 2 };
		m.write.insert(
			key,
			ContactCache { normal_impulse: Fixed::from_f64(1.25), tangent_impulse: [Fixed::ZERO; 2] },
		);
		m.finish();

		let mut rec = StateRecorder::new();
		m.save_state(&mut rec);
		let mut rec2 = StateRecorder::with_capacity(rec.bytes().len());
		rec2.write_bytes(rec.bytes());
		let mut restored = ContactConstraintManager::new();
		restored.restore_state(&mut rec2).unwrap();
		assert_eq!(restored.cached(key), m.cached(key));
		assert!(rec2.is_eof());
	}

	#[test]
	fn general_cache_matches_by_local_position_not_by_index() {
		let id = ContactIdentity {
			local_a: Vec3::new(Fixed::from_f64(0.5), Fixed::ZERO, Fixed::from_f64(-1.0)),
			local_b: Vec3::new(Fixed::from_f64(0.25), Fixed::ZERO, Fixed::ZERO),
		};
		let near = ContactIdentity {
			local_a: Vec3::new(Fixed::from_f64(0.505), Fixed::ZERO, Fixed::from_f64(-1.0)),
			local_b: Vec3::new(Fixed::from_f64(0.25), Fixed::ZERO, Fixed::from_f64(0.001)),
		};
		let far = ContactIdentity {
			local_a: id.local_a + Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
			local_b: id.local_b,
		};
		let cache = ContactCache {
			normal_impulse: Fixed::from_int(2),
			tangent_impulse: [Fixed::ZERO; 2],
		};
		let far_cache = ContactCache {
			normal_impulse: Fixed::from_int(9),
			tangent_impulse: [Fixed::ZERO; 2],
		};
		let mut general = GeneralCache::new();
		general.insert((3, 7), vec![
			GeneralCachedPoint { identity: far, cache: far_cache },
			GeneralCachedPoint { identity: near, cache },
		]);
		assert_eq!(general_cached(&general, (3, 7), id), Some(cache));

		let moved = ContactIdentity {
			local_a: id.local_a + Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
			local_b: id.local_b,
		};
		assert_eq!(general_cached(&general, (3, 7), moved), Some(far_cache));
		let lost = ContactIdentity {
			local_a: id.local_a + Vec3::new(Fixed::from_int(2), Fixed::ZERO, Fixed::ZERO),
			local_b: id.local_b,
		};
		assert_eq!(general_cached(&general, (3, 7), lost), None);
	}

	#[test]
	fn general_cache_roundtrip() {
		let mut manager = ContactConstraintManager::new();
		let identity = ContactIdentity {
			local_a: Vec3::new(Fixed::from_f64(0.25), Fixed::ZERO, Fixed::from_f64(-0.5)),
			local_b: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.75), Fixed::ZERO),
		};
		let cache = ContactCache {
			normal_impulse: Fixed::from_f64(1.25),
			tangent_impulse: [Fixed::from_f64(-0.5), Fixed::from_f64(0.125)],
		};
		manager.general_write.entry((3, 7)).or_default()
			.push(GeneralCachedPoint { identity, cache });
		manager.finish();

		let mut rec = StateRecorder::new();
		manager.save_state(&mut rec);
		let mut rec2 = StateRecorder::with_capacity(rec.bytes().len());
		rec2.write_bytes(rec.bytes());
		let mut restored = ContactConstraintManager::new();
		restored.restore_state(&mut rec2).unwrap();
		assert_eq!(general_cached(&restored.general_read, (3, 7), identity), Some(cache));
		assert!(rec2.is_eof());
	}

	#[test]
	fn build_matches_impulse_by_local_point_when_order_swaps() {
		use crate::{BodyCreationSettings, BoxShape, ConvexHullShape, MotionType};
		use crate::narrowphase::manifold::ContactPoint;

		let mut bodies = BodyManager::new();
		let hull = ConvexHullShape::new(&[
			Vec3::new(-Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
			Vec3::new(Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
			Vec3::new(Fixed::ZERO, Fixed::ONE, -Fixed::ONE),
			Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE),
		]);
		let a = bodies.create_body(&BodyCreationSettings {
			motion_type: MotionType::Static,
			shape: hull.into(),
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
});
		let b = bodies.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			mass: Fixed::ONE,
			shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
});

		// Две точки с разными рычагами: в следующем тике порядок в manifolds
		// поменялся. Индексный кэш перепутал бы импульсы, позиционный — нет.
		let far = Vec3::new(Fixed::from_f64(-0.8), Fixed::ZERO, Fixed::ZERO);
		let near = Vec3::new(Fixed::from_f64(0.2), Fixed::ZERO, Fixed::ZERO);
		let identity = |p: Vec3| ContactIdentity {
			local_a: local_point(bodies.get(a), p),
			local_b: local_point(bodies.get(b), p),
		};
		let impulse = |v: Fixed| ContactCache { normal_impulse: v, tangent_impulse: [Fixed::ZERO; 2] };
		let mut general = GeneralCache::new();
		general.insert((a.raw(), b.raw()), vec![
			GeneralCachedPoint { identity: identity(far), cache: impulse(Fixed::ONE) },
			GeneralCachedPoint { identity: identity(near), cache: impulse(Fixed::ZERO) },
		]);
		let manifold = ContactManifold {
			a,
			b,
			sub_a: crate::shapes::SubShapeId::EMPTY,
			sub_b: crate::shapes::SubShapeId::EMPTY,
			normal: Vec3::axis_y(),
			points: vec![
				ContactPoint::new(near, Fixed::from_f64(0.01)),
				ContactPoint::new(far, Fixed::from_f64(0.01)),
			],
		};
		let cs = build(&bodies, &[manifold], &BTreeMap::new(), &general);
		assert_eq!(cs.len(), 2);
		assert_eq!(cs[0].normal_impulse, Fixed::ZERO, "ближняя точка получила чужой импульс");
		assert_eq!(cs[1].normal_impulse, Fixed::ONE, "дальняя точка потеряла свой импульс");
	}

	#[test]
	fn sub_shape_manifold_does_not_reuse_index_cache_across_triangles() {
		use crate::narrowphase::manifold::ContactPoint;
		use crate::{
			BodyCreationSettings, BoxShape, MeshTriangle, MotionType, PhysicsSystem, SubShapeId,
		};

		let mut world = PhysicsSystem::new();
		let mesh = world.create_mesh(&[MeshTriangle::new(
			Vec3::new(-Fixed::ONE, Fixed::ZERO, -Fixed::ONE),
			Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ONE),
			Vec3::new(-Fixed::ONE, Fixed::ZERO, Fixed::ONE),
		)]);
		let mut bodies = BodyManager::new();
		let floor = bodies.create_body(&BodyCreationSettings {
			motion_type: MotionType::Static,
			shape: mesh.into(),
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
});
		let box_body = bodies.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			mass: Fixed::ONE,
			position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.49), Fixed::ZERO),
			shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
});

		// Индекс 0 в FCL1-кэше принадлежит другому triangle: раньше он выдавал
		// его импульс новому triangle, потому что ключ `(a,b,index)` общий.
		let key = ContactKey { a: floor.raw(), b: box_body.raw(), index: 0 };
		let mut old = BTreeMap::new();
		old.insert(key, ContactCache {
			normal_impulse: Fixed::from_int(7),
			tangent_impulse: [Fixed::ZERO; 2],
		});
		let manifold = ContactManifold {
			a: floor,
			b: box_body,
			sub_a: SubShapeId::from_raw(1),
			sub_b: SubShapeId::EMPTY,
			normal: Vec3::axis_y(),
			points: vec![ContactPoint::new(
				Vec3::new(Fixed::from_f64(0.25), Fixed::from_f64(0.5), Fixed::ZERO),
				Fixed::from_f64(0.01),
			)],
		};

		let cs = build(&bodies, &[manifold], &old, &BTreeMap::new());
		assert_eq!(cs.len(), 1);
		assert_eq!(
			cs[0].normal_impulse,
			Fixed::ZERO,
			"импульс другого triangle не должен попасть в новый контакт"
		);
	}

	#[test]
	fn old_snapshot_without_general_section_leaves_cache_empty() {
		let mut rec = StateRecorder::new();
		rec.write_u32(0); // старая секция индексного кэша пуста
		rec.write_i64(1234); // следующий байт — накопитель времени
		let mut manager = ContactConstraintManager::new();
		manager.restore_state(&mut rec).unwrap();
		assert!(manager.general_read.is_empty());
		assert_eq!(rec.read_i64().unwrap(), 1234);
		assert!(rec.is_eof());
	}
}
