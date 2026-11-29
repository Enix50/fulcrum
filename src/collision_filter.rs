//! Фильтры коллизий по образцу Jolt 5.7.0: ObjectLayerPairFilter,
//! ObjectVsBroadPhaseLayerFilter, query-фильтры и CollisionGroup/GroupFilter.
//!
//! Парные фильтры вызываются один раз на каноническую пару до narrow phase.
//! Пары, отклонённые здесь, не попадают ни в `collect_pairs()`, ни в
//! пробуждение спящих тел (Jolt: `QuadTree.cpp`,
//! `Body.inl::sFindCollidingPairsCanCollide`). Предикаты обязаны быть
//! симметричными: канонический порядок пары не должен влиять на результат.

use crate::broad_phase::BroadPhaseLayer;
use crate::body::BodyId;
use crate::recorder::{SaveState, StateError, StateRecorder};

/// `JPH::ObjectLayerPairFilter`: решает, могут ли два object layer сталкиваться.
/// Jolt вызывает его при поиске пар в broad phase, до узкой фазы.
pub trait ObjectLayerPairFilter {
    fn should_collide(&self, a: u16, b: u16) -> bool;
}

/// Разрешает все пары. Это Jolt-совместимый default: сцена без явной
/// фильтрации, а не попытка сохранить старые хеши.
#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllObjectLayerPairFilter;

impl ObjectLayerPairFilter for AcceptAllObjectLayerPairFilter {
    #[inline]
    fn should_collide(&self, _: u16, _: u16) -> bool {
        true
    }
}

/// `JPH::ObjectLayerPairFilterTable`: симметричная треугольная таблица.
/// Как в Jolt, новые пары по умолчанию запрещены и включаются явно.
#[derive(Clone, Debug)]
pub struct ObjectLayerPairFilterTable {
    num_layers: u16,
    bits: Vec<u64>,
}

impl ObjectLayerPairFilterTable {
    pub fn new(num_layers: u16) -> Self {
        let bit_count = (num_layers as usize) * (num_layers as usize + 1) / 2;
        Self { num_layers, bits: vec![0; bit_count.div_ceil(64)] }
    }

    /// Jolt нормализует пару так, чтобы больший слой был вторым.
    fn index(&self, a: u16, b: u16) -> Option<usize> {
        if a >= self.num_layers || b >= self.num_layers {
            return None;
        }
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        Some((hi as usize) * (hi as usize + 1) / 2 + lo as usize)
    }

    pub fn enable_collision(&mut self, a: u16, b: u16) {
        if let Some(i) = self.index(a, b) {
            self.bits[i / 64] |= 1u64 << (i % 64);
        }
    }

    pub fn disable_collision(&mut self, a: u16, b: u16) {
        if let Some(i) = self.index(a, b) {
            self.bits[i / 64] &= !(1u64 << (i % 64));
        }
    }

    #[inline]
    pub fn is_collision_enabled(&self, a: u16, b: u16) -> bool {
        match self.index(a, b) {
            Some(i) => self.bits[i / 64] & (1u64 << (i % 64)) != 0,
            None => false,
        }
    }
}

impl ObjectLayerPairFilter for ObjectLayerPairFilterTable {
    #[inline]
    fn should_collide(&self, a: u16, b: u16) -> bool {
        self.is_collision_enabled(a, b)
    }
}

/// `JPH::ObjectVsBroadPhaseLayerFilter`: отсекает целые деревья broad phase
/// для данного object layer. В отличие от фильтра пар, предикат направленный:
/// активное тело проверяет дерево, в котором лежит другое тело.
pub trait ObjectVsBroadPhaseLayerFilter {
    fn should_collide(&self, object_layer: u16, broad_phase_layer: BroadPhaseLayer) -> bool;
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllObjectVsBroadPhaseLayerFilter;

impl ObjectVsBroadPhaseLayerFilter for AcceptAllObjectVsBroadPhaseLayerFilter {
    #[inline]
    fn should_collide(&self, _: u16, _: BroadPhaseLayer) -> bool {
        true
    }
}

/// `JPH::ObjectLayerFilter` для одиночного тела в query. Отличается от
/// `ObjectLayerPairFilter`: здесь проверяется слой кандидата, а не пара.
pub trait ObjectLayerFilter {
	fn should_collide(&self, object_layer: u16) -> bool;
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllObjectLayerFilter;

impl ObjectLayerFilter for AcceptAllObjectLayerFilter {
	#[inline]
	fn should_collide(&self, _: u16) -> bool { true }
}

/// `JPH::BroadPhaseLayerFilter` для запроса: отсекает целые деревья.
pub trait BroadPhaseLayerFilter {
	fn should_collide(&self, layer: BroadPhaseLayer) -> bool;
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllBroadPhaseLayerFilter;

impl BroadPhaseLayerFilter for AcceptAllBroadPhaseLayerFilter {
	#[inline]
	fn should_collide(&self, _: BroadPhaseLayer) -> bool { true }
}

/// `JPH::BodyFilter` для запроса. В Jolt это BodyID, а не pair filter:
/// group-правило требует двух тел и к одиночному cast не применяется.
pub trait BodyFilter {
	fn should_collide(&self, id: BodyId) -> bool;
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllBodyFilter;

impl BodyFilter for AcceptAllBodyFilter {
	#[inline]
	fn should_collide(&self, _: BodyId) -> bool { true }
}

/// `JPH::CollisionGroup`: group id объединяет тела (например, цепочку),
/// sub group id различает её звенья. INVALID означает «вне группы» и всегда
/// сталкивается со всеми, как `JPH::CollisionGroup::cInvalidGroup`.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct CollisionGroup {
    pub group_id: u32,
    pub sub_group_id: u32,
}

impl CollisionGroup {
    pub const INVALID: Self = Self { group_id: u32::MAX, sub_group_id: u32::MAX };

    #[inline]
    pub const fn new(group_id: u32, sub_group_id: u32) -> Self {
        Self { group_id, sub_group_id }
    }

    #[inline]
    pub fn is_valid(&self) -> bool {
        self.group_id != u32::MAX
    }
}

impl SaveState for CollisionGroup {
    fn save_state(&self, recorder: &mut StateRecorder) {
        recorder.write_u32(self.group_id);
        recorder.write_u32(self.sub_group_id);
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        self.group_id = recorder.read_u32()?;
        self.sub_group_id = recorder.read_u32()?;
        Ok(())
    }
}

pub trait GroupFilter {
    fn can_collide(&self, a: CollisionGroup, b: CollisionGroup) -> bool;
}

#[derive(Copy, Clone, Debug, Default)]
pub struct AcceptAllGroupFilter;

impl GroupFilter for AcceptAllGroupFilter {
    #[inline]
    fn can_collide(&self, _: CollisionGroup, _: CollisionGroup) -> bool {
        true
    }
}

/// `JPH::GroupFilterTable`: треугольная таблица подгрупп внутри одной группы.
/// В отличие от ObjectLayerPairFilterTable, Jolt создаёт её со всеми битами
/// включёнными. Разные группы и невалидные группы всегда сталкиваются.
#[derive(Clone, Debug)]
pub struct GroupFilterTable {
    num_sub_groups: u32,
    bits: Vec<u64>,
}

impl GroupFilterTable {
    pub fn new(num_sub_groups: u32) -> Self {
        let n = num_sub_groups as usize;
        let bit_count = n * n.saturating_sub(1) / 2;
        Self { num_sub_groups, bits: vec![u64::MAX; bit_count.div_ceil(64)] }
    }

    /// Jolt нормализует подгруппы так, чтобы большая была второй.
    fn index(&self, a: u32, b: u32) -> Option<usize> {
        if a == b || a >= self.num_sub_groups || b >= self.num_sub_groups {
            return None;
        }
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        Some((hi as usize) * (hi as usize - 1) / 2 + lo as usize)
    }

    pub fn enable_collision(&mut self, a: u32, b: u32) {
        if let Some(i) = self.index(a, b) {
            self.bits[i / 64] |= 1u64 << (i % 64);
        }
    }

    pub fn disable_collision(&mut self, a: u32, b: u32) {
        if let Some(i) = self.index(a, b) {
            self.bits[i / 64] &= !(1u64 << (i % 64));
        }
    }

    #[inline]
    pub fn is_collision_enabled(&self, a: u32, b: u32) -> bool {
        match self.index(a, b) {
            Some(i) => self.bits[i / 64] & (1u64 << (i % 64)) != 0,
            None => false,
        }
    }
}

impl GroupFilter for GroupFilterTable {
    fn can_collide(&self, a: CollisionGroup, b: CollisionGroup) -> bool {
        if !a.is_valid() || !b.is_valid() || a.group_id != b.group_id {
            return true;
        }
        self.is_collision_enabled(a.sub_group_id, b.sub_group_id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn object_layer_table_is_symmetric_and_starts_disabled() {
        let mut table = ObjectLayerPairFilterTable::new(4);
        assert!(!table.should_collide(0, 1));
        table.enable_collision(0, 1);
        assert!(table.should_collide(0, 1));
        assert!(table.should_collide(1, 0));
        assert!(!table.should_collide(2, 3));
        table.disable_collision(1, 0);
        assert!(!table.should_collide(0, 1));
        assert!(!table.should_collide(4, 0), "слой вне таблицы не сталкивается");
    }

    #[test]
    fn group_table_follows_jolt_rules() {
        let mut table = GroupFilterTable::new(3);
        let a = CollisionGroup::new(7, 0);
        let b = CollisionGroup::new(7, 1);
        assert!(table.can_collide(a, b), "Jolt включает все пары по умолчанию");
        assert!(!table.can_collide(a, CollisionGroup::new(7, 0)));
        assert!(table.can_collide(a, CollisionGroup::new(8, 0)));
        assert!(table.can_collide(a, CollisionGroup::INVALID));
        table.disable_collision(1, 0);
        assert!(!table.can_collide(a, b));
        assert!(!table.can_collide(b, a), "таблица симметрична");
    }
}
