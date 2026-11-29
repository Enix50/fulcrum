//! BodyManager — аналог JPH BodyManager: плотный массив слотов,
//! монотонные индексы, freelist. Индекс тела — его позиция в массиве
//! (Jolt: mBodyID предсказуем, указатели не храним).

use crate::body::{Body, BodyCreationSettings, BodyId, MotionType};
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::vec3::Vec3;

struct Slot {
    generation: u8,
    body: Option<Body>,
}

pub struct BodyManager {
    slots: Vec<Slot>,
    free: Vec<u32>,
}

impl BodyManager {
    pub fn new() -> Self {
        Self { slots: Vec::new(), free: Vec::new() }
    }

    /// Jolt: резервируем диапазон id при старте — плотность массива.
    pub fn with_capacity(cap: usize) -> Self {
        Self { slots: Vec::with_capacity(cap), free: Vec::new() }
    }

    pub fn create_body(&mut self, settings: &BodyCreationSettings) -> BodyId {
        if let Some(index) = self.free.pop() {
            let slot = &mut self.slots[index as usize];
            debug_assert!(slot.body.is_none());
            let generation = slot.generation.wrapping_add(1).max(1);
            slot.generation = generation;
            let id = BodyId::new(index, generation);
            slot.body = Some(Body::new(id, settings));
            id
        } else {
            let index = self.slots.len() as u32;
            assert!(index <= crate::body::MAX_BODY_INDEX, "BodyManager: лимит тел исчерпан");
            let generation = 1u8; // 0 — маркер свежего слота
            let id = BodyId::new(index, generation);
            self.slots.push(Slot { generation, body: Some(Body::new(id, settings)) });
            id
        }
    }

    /// Деструктор возвращает тело (Jolt возвращает Body&&). None — невалидный id.
    pub fn destroy_body(&mut self, id: BodyId) -> Option<Body> {
        let slot = self.slots.get_mut(id.index() as usize)?;
        if slot.generation != id.generation() || slot.body.is_none() {
            return None; // чужое поколение — повторный destroy, игнорируем
        }
        let body = slot.body.take();
        slot.generation = slot.generation.wrapping_add(1).max(1);
        self.free.push(id.index());
        body
    }

    /// Паника на невалидном id — явный фейл вместо молчаливой порчи.
    #[inline]
    pub fn get(&self, id: BodyId) -> &Body {
        let slot = &self.slots[id.index() as usize];
        assert!(slot.generation == id.generation(), "BodyManager::get: невалидный BodyId (поколение)");
        slot.body.as_ref().expect("BodyManager::get: слот пуст")
    }

    #[inline]
    pub fn get_mut(&mut self, id: BodyId) -> &mut Body {
        let slot = &mut self.slots[id.index() as usize];
        assert!(slot.generation == id.generation(), "BodyManager::get_mut: невалидный BodyId (поколение)");
        slot.body.as_mut().expect("BodyManager::get_mut: слот пуст")
    }

    #[inline]
    pub fn try_get(&self, id: BodyId) -> Option<&Body> {
        let slot = self.slots.get(id.index() as usize)?;
        if slot.generation == id.generation() { slot.body.as_ref() } else { None }
    }

    pub fn iter(&self) -> impl Iterator<Item = &Body> {
        self.slots.iter().filter_map(|s| s.body.as_ref())
    }

    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut Body> {
        self.slots.iter_mut().filter_map(|s| s.body.as_mut())
    }

    pub fn len(&self) -> usize {
        self.slots.iter().filter(|s| s.body.is_some()).count()
    }

    /// Число слотов (включая пустые) — размер массива островов/hash-таблиц.
    #[inline]
    pub fn slot_len(&self) -> usize {
        self.slots.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl Default for BodyManager {
    fn default() -> Self {
        Self::new()
    }
}

impl StableHash for BodyManager {
    /// Структура слотов — часть состояния детерминизма: generation пустых
    /// слотов и порядок freelist определяют следующий `BodyId`, а значит и
    /// ключи contact cache. Хешируется всегда, без «плотных» исключений.
    fn stable_hash(&self, h: &mut u64) {
        (self.slots.len() as u32).stable_hash(h);
        for slot in &self.slots {
            slot.generation.stable_hash(h);
            slot.body.is_some().stable_hash(h);
            if let Some(body) = &slot.body {
                body.stable_hash(h);
            }
        }
        (self.free.len() as u32).stable_hash(h);
        for index in &self.free {
            index.stable_hash(h);
        }
    }
}

impl SaveState for BodyManager {
    /// Слоты (включая дыры) и generation важны для реплея: BodyId должен
    /// остаться тем же, иначе ключи contact cache не совпадут.
    fn save_state(&self, recorder: &mut StateRecorder) {
        recorder.write_u32(self.slots.len() as u32);
        for slot in &self.slots {
            recorder.write_u8(slot.generation);
            recorder.write_bool(slot.body.is_some());
            if let Some(body) = &slot.body {
                body.save_state(recorder);
            }
        }
        recorder.write_u32(self.free.len() as u32);
        for index in &self.free {
            recorder.write_u32(*index);
        }
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        let slots_raw = recorder.read_u32()?;
        let slots = slots_raw as usize;
        if slots > crate::body::MAX_BODY_INDEX as usize + 1 {
            return Err(StateError::InvalidFreelist { slot: 0, slots: slots_raw });
        }
        // Форма/группа/слой — статическая конфигурация сцены; берём их до
        // очистки слотов и сверяем с подписью в потоке.
        let scene: Vec<_> = self
            .slots
            .iter()
            .map(|slot| slot.body.as_ref().map(|body| (body.shape, body.collision_group, body.object_layer)))
            .collect();
        self.slots.clear();
        self.free.clear();
        for index in 0..slots {
            let generation = recorder.read_u8()?;
            let has_body = recorder.read_bool()?;
            if generation == u8::MAX && index as u32 == crate::body::MAX_BODY_INDEX {
                return Err(StateError::InvalidBodyId(u32::MAX));
            }
            let expected = BodyId::new(index as u32, generation);
            let body = if has_body {
                // id пишется только для живых тел; у пустого слота в потоке
                // есть только generation и has_body.
                let saved_id = BodyId::read_state(recorder)?;
                if saved_id != expected {
                    return Err(StateError::BodyIdMismatch {
                        slot: index as u32,
                        expected: expected.raw(),
                        got: saved_id.raw(),
                    });
                }
                let (shape, group, layer) = scene
                    .get(index)
                    .copied()
                    .flatten()
                    .ok_or(StateError::SceneMismatch { slot: index as u32, field: "тело" })?;
                let mut body = Body::new(
                    expected,
                    &BodyCreationSettings {
                        motion_type: MotionType::Static,
                        position: Vec3::zero(),
                        rotation: Quat::identity(),
                        linear_velocity: Vec3::zero(),
                        angular_velocity: Vec3::zero(),
                        mass: Fixed::ONE,
                        shape,
                        object_layer: layer,
                        collision_group: group,
                    },
                );
                body.restore_fields(recorder, expected)?;
                Some(body)
            } else {
                None
            };
            self.slots.push(Slot { generation, body });
        }
        let free_len = recorder.read_u32()? as usize;
        if free_len > slots {
            return Err(StateError::InvalidFreelist { slot: free_len as u32, slots: slots_raw });
        }
        let mut in_free = vec![false; slots];
        for _ in 0..free_len {
            let index = recorder.read_u32()?;
            let slot = index as usize;
            if slot >= slots || self.slots[slot].body.is_some() || in_free[slot] {
                return Err(StateError::InvalidFreelist { slot: index, slots: slots_raw });
            }
            in_free[slot] = true;
            self.free.push(index);
        }
        for (index, slot) in self.slots.iter().enumerate() {
            if slot.body.is_none() && !in_free[index] {
                return Err(StateError::InvalidFreelist { slot: index as u32, slots: slots_raw });
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision_filter::CollisionGroup;
    use crate::hash::FNV_OFFSET;
    use crate::shapes::{BoxShape, SphereShape};

    fn settings() -> BodyCreationSettings {
        BodyCreationSettings {
            motion_type: MotionType::Dynamic,
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            mass: Fixed::ONE,
            shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        }
    }

    #[test]
    fn create_destroy_reuse_bumps_generation() {
        let mut m = BodyManager::new();
        let a = m.create_body(&settings());
        let b = m.create_body(&settings());
        assert_eq!(a.index(), 0);
        assert_eq!(b.index(), 1);

        let body = m.destroy_body(a).expect("тело было");
        assert_eq!(body.id, a);
        assert!(m.try_get(a).is_none());
        assert!(m.destroy_body(a).is_none(), "повторный destroy — None");

        let c = m.create_body(&settings());
        assert_eq!(c.index(), 0, "индекс переиспользован");
        assert_ne!(c.generation(), a.generation(), "поколение сдвинуто");
        assert!(m.try_get(a).is_none(), "старый id инвалидирован");
        assert_eq!(m.get(b).id, b);
    }

    #[test]
    fn get_panics_on_stale_id() {
        let mut m = BodyManager::new();
        let a = m.create_body(&settings());
        m.destroy_body(a);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| m.get(a)));
        assert!(result.is_err(), "get по чужому поколению — паника");
    }

    fn hash(m: &BodyManager) -> u64 {
        let mut h = FNV_OFFSET;
        m.stable_hash(&mut h);
        h
    }

    fn snapshot(m: &BodyManager) -> Vec<u8> {
        let mut r = StateRecorder::new();
        m.save_state(&mut r);
        r.bytes().to_vec()
    }

    #[test]
    fn stable_hash_includes_generations_and_holes() {
        let mut dense = BodyManager::new();
        dense.create_body(&settings());

        let mut reused = BodyManager::new();
        let a = reused.create_body(&settings());
        reused.destroy_body(a);
        reused.create_body(&settings());
        assert_ne!(hash(&dense), hash(&reused), "generation живых тел входит в хеш всегда");

        let mut sparse = BodyManager::new();
        sparse.create_body(&settings());
        let b = sparse.create_body(&settings());
        sparse.destroy_body(b);
        assert_ne!(hash(&dense), hash(&sparse), "дыра и freelist входят в хеш");
    }

    #[test]
    fn restore_rejects_foreign_id() {
        let mut source = BodyManager::new();
        source.create_body(&settings());
        source.create_body(&settings());
        let mut bytes = snapshot(&source);
        // slots.len (4) + generation (1) + has_body (1) = id первого тела.
        bytes[6..10].copy_from_slice(&BodyId::new(1, 1).raw().to_le_bytes());

        let mut target = BodyManager::new();
        target.create_body(&settings());
        target.create_body(&settings());
        let mut r = StateRecorder::new();
        r.write_bytes(&bytes);
        let err = target.restore_state(&mut r).unwrap_err();
        assert!(matches!(err, StateError::BodyIdMismatch { slot: 0, .. }), "{err:?}");
    }

    #[test]
    fn restore_rejects_reserved_id() {
        let mut source = BodyManager::new();
        source.create_body(&settings());
        let mut bytes = snapshot(&source);
        bytes[6..10].copy_from_slice(&u32::MAX.to_le_bytes());

        let mut target = BodyManager::new();
        target.create_body(&settings());
        let mut r = StateRecorder::new();
        r.write_bytes(&bytes);
        assert!(matches!(
            target.restore_state(&mut r),
            Err(StateError::InvalidBodyId(u32::MAX))
        ));
    }

    #[test]
    fn restore_rejects_foreign_scene_group_and_shape() {
        let mut source = BodyManager::new();
        source.create_body(&settings());
        let bytes = snapshot(&source);

        let mut by_group = BodyManager::new();
        let mut s = settings();
        s.collision_group = CollisionGroup::new(7, 1);
        by_group.create_body(&s);
        let mut r = StateRecorder::new();
        r.write_bytes(&bytes);
        let err = by_group.restore_state(&mut r).unwrap_err();
        assert!(matches!(err, StateError::SceneMismatch { slot: 0, field: "группа" }), "{err:?}");

        let mut by_shape = BodyManager::new();
        let mut s = settings();
        s.shape = SphereShape::new(Fixed::ONE).into();
        by_shape.create_body(&s);
        let mut r = StateRecorder::new();
        r.write_bytes(&bytes);
        let err = by_shape.restore_state(&mut r).unwrap_err();
        assert!(matches!(err, StateError::SceneMismatch { slot: 0, field: "форма" }), "{err:?}");
    }

    #[test]
    fn restore_rejects_invalid_freelist() {
        let mut source = BodyManager::new();
        let a = source.create_body(&settings());
        source.destroy_body(a);
        let mut bytes = snapshot(&source);
        let n = bytes.len();
        bytes[n - 4..].copy_from_slice(&1u32.to_le_bytes()); // слот 1 вне диапазона

        let mut target = BodyManager::new();
        target.create_body(&settings());
        let mut r = StateRecorder::new();
        r.write_bytes(&bytes);
        let result = target.restore_state(&mut r);
        assert!(matches!(result, Err(StateError::InvalidFreelist { slot: 1, slots: 1 })), "получено {result:?}");
    }
}
