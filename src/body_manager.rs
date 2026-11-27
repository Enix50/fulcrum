//! BodyManager — аналог JPH BodyManager: плотный массив слотов,
//! монотонные индексы, freelist. Индекс тела — его позиция в массиве
//! (Jolt: mBodyID предсказуем, указатели не храним).

use crate::body::{Body, BodyCreationSettings, BodyId};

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

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl Default for BodyManager {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::MotionType;
    use crate::prim::Fixed;

    fn settings() -> BodyCreationSettings {
        BodyCreationSettings {
            motion_type: MotionType::Dynamic,
            mass: Fixed::ONE,
            ..Default::default()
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
