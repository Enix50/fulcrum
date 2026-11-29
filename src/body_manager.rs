//! BodyManager — аналог JPH BodyManager: плотный массив слотов,
//! монотонные индексы, freelist. Индекс тела — его позиция в массиве
//! (Jolt: mBodyID предсказуем, указатели не храним).

use crate::body::{Body, BodyCreationSettings, BodyId, MotionType};
use crate::collision_filter::CollisionGroup;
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
        let slots = recorder.read_u32()? as usize;
        // Формы — статическая конфигурация сцены; сохраняем их до очистки слотов.
        let shapes: Vec<_> = self
            .slots
            .iter()
            .map(|slot| slot.body.as_ref().map(|body| body.shape))
            .collect();
        self.slots.clear();
        self.free.clear();
        for index in 0..slots {
            let generation = recorder.read_u8()?;
            let has_body = recorder.read_bool()?;
            let body = if has_body {
                // Форма — статическая конфигурация сцены: берём её из уже
                // созданного тела в том же слоте (снимок её не хранит).
                let shape = shapes
                    .get(index)
                    .copied()
                    .flatten()
                    .expect("снимок: нет формы для тела в слоте");
                let mut body = Body::new(
                    BodyId::new(index as u32, generation),
                    &BodyCreationSettings {
                        motion_type: MotionType::Static,
                        position: Vec3::zero(),
                        rotation: Quat::identity(),
                        linear_velocity: Vec3::zero(),
                        angular_velocity: Vec3::zero(),
                        mass: Fixed::ONE,
                        shape,
                        object_layer: 0,
                        collision_group: CollisionGroup::INVALID,
                    },
                );
                body.restore_state(recorder)?;
                Some(body)
            } else {
                None
            };
            self.slots.push(Slot { generation, body });
        }
        let free_len = recorder.read_u32()? as usize;
        for _ in 0..free_len {
            self.free.push(recorder.read_u32()?);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::BoxShape;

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
}
