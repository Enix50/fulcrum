//! `StaticCompoundShape` — аналог JPH `StaticCompoundShape` в плоском варианте.
//!
//! Полная иерархия Jolt хранит дети рекурсивно и кодирует путь к каждому
//! под-телу битовым `SubShapeID`. Здесь compounded-форма — компактный `Copy`-
//! хендл в `StaticCompoundStore`, который принадлежит `PhysicsSystem`. Так
//! `Shape` остаётся `Copy`, а массив из 1000 деревьев не тащит за собой
//! копии всех дочерних форм.
//!
//! Источник: `Jolt/Physics/Collision/Shape/CompoundShape.*`,
//! `Jolt/Physics/Collision/Shape/SubShapeID.h` (Jolt 5.5.1). Для первой версии
//! compound плоский: `SubShapeID` — младшие `bits = ceil(log2(len))` бит
//! индекса ребёнка, `EMPTY = u32::MAX` как в Jolt.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{BoxShape, Shape, ShapeType};

/// Максимум детей в одном статическом compound. Значение фиксировано и
/// проверяется при создании — детерминированный порядок обхода важнее
/// произвольного размера.
pub const MAX_COMPOUND_CHILDREN: usize = 16;

/// Путь к под-форме внутри составной формы. Jolt использует `u32` с битовым
/// путём от корня; `EMPTY` (`u32::MAX`) означает «нет под-формы». Мы сохраняем
/// те же младшие биты пути, но не заполняем старшие единицами: незаписанные
/// биты равны нулю, поэтому пустой путь — валидный ID `0`, а не `EMPTY`.
/// Побитовая совместимость с Jolt для сырого значения не требуется.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SubShapeId(u32);

impl SubShapeId {
    /// Jolt `SubShapeID::cEmpty`.
    pub const EMPTY: Self = Self(u32::MAX);
    pub const INVALID: Self = Self::EMPTY;

    #[inline]
    pub const fn from_raw(raw: u32) -> Self { Self(raw) }

    /// Число битов, которое Jolt отводит под индекс на этом уровне:
    /// `32 - CountLeadingZeros(len - 1)`.
    pub const fn bits_for_len(len: usize) -> u32 {
        let n = (len - 1) as u32;
        32 - n.leading_zeros()
    }

    /// Плоский `PushID(index, bits_for_len(len))`.
    pub const fn from_index(index: usize, len: usize) -> Self {
        let bits = Self::bits_for_len(len);
        let mask = if bits == 32 { u32::MAX } else { (1u32 << bits) - 1 };
        Self((index as u32) & mask)
    }

    #[inline]
    pub const fn raw(self) -> u32 { self.0 }

    #[inline]
    pub const fn is_empty(self) -> bool { self.0 == Self::EMPTY.0 }

    /// Jolt `SubShapeIDCreator::PushID`:(parent-биты уже заняты `parent_bits`,
    /// локальный ID записывается выше них. `EMPTY` означает «нет под-формы»
    /// и в путь не входит, поэтому на младших битах будет ноль.
    #[inline]
    pub const fn with_parent(parent: Self, parent_bits: u32, local: Self) -> Self {
        let parent_raw = if parent.is_empty() { 0 } else { parent.0 };
        let local_raw = if local.is_empty() { 0 } else { local.0 };
        if parent_bits >= 32 {
            Self(parent_raw)
        } else {
            Self(parent_raw | (local_raw << parent_bits))
        }
    }
}

impl Default for SubShapeId {
    #[inline]
    fn default() -> Self { Self::EMPTY }
}

impl StableHash for SubShapeId {
    #[inline]
    fn stable_hash(&self, h: &mut u64) { self.0.stable_hash(h); }
}

/// Один ребёнок составной формы. `shape` намеренно `Shape`, а не отдельный
/// `LeafShape`: `StaticCompoundShape` не хранит детей внутри себя, поэтому
/// рекурсии по размеру типа нет.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompoundChild {
    pub shape: Shape,
    /// Сдвиг в локальных осях родителя (до его поворота).
    pub translation: Vec3,
    /// Поворот в локальных осях родителя.
    pub rotation: Quat,
    /// Заполняется `StaticCompoundStore::add`, не задаётся вручную.
    pub id: SubShapeId,
}

impl CompoundChild {
    pub fn new(shape: Shape, translation: Vec3, rotation: Quat) -> Self {
        Self { shape, translation, rotation, id: SubShapeId::EMPTY }
    }

    /// AABB ребёнка в локальных координатах родителя.
    pub fn local_bounds(&self) -> AABox {
        transform_bounds(self.shape.local_bounds(), self.translation, self.rotation)
    }

    /// COM ребёнка в мире: сначала локальный поворот, затем родительский.
    pub fn world_position(&self, position: Vec3, rotation: Quat) -> Vec3 {
        position + rotation.rotate_vec3(self.translation)
    }

    /// Мировая ориентация ребёнка: `q_parent * q_child`.
    pub fn world_rotation(&self, rotation: Quat) -> Quat {
        rotation.mul(self.rotation)
    }
}

impl StableHash for CompoundChild {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.id.stable_hash(h);
        self.translation.stable_hash(h);
        self.rotation.stable_hash(h);
        self.shape.stable_hash(h);
    }
}

/// `Copy`-хендл на непрерывный диапазон детей в store.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticCompoundShape {
    first_child: u32,
    len: u16,
    /// Кэш локальных bounds: `Body::new` не имеет доступа к store.
    local_bounds: AABox,
}

impl StaticCompoundShape {
    #[inline]
    pub fn len(self) -> usize { self.len as usize }

    #[inline]
    pub fn local_bounds(self) -> AABox { self.local_bounds }

    /// Поворот кэшированного AABB по 8 углам — тот же путь, что у `BoxShape`.
    /// Для выпуклых детей это консервативная оценка (Jolt тоже считает
    /// `GetWorldSpaceBounds` через 8 углов локального AABB).
    pub fn world_bounds(self, position: Vec3, rotation: Quat) -> AABox {
        transform_bounds(self.local_bounds, position, rotation)
    }

    /// Инерция по union-AABB детей: та же аппроксимация, что у `ConvexHullShape`
    /// в Фазе 5. Точные массовые свойства compound — отдельный этап.
    pub fn inverse_inertia(self, mass: Fixed) -> Vec3 {
        let half = self.local_bounds.extent() * Fixed::HALF;
        BoxShape::new(half).inverse_inertia(mass)
    }

    fn new(first_child: usize, len: usize, local_bounds: AABox) -> Self {
        Self {
            first_child: first_child as u32,
            len: len as u16,
            local_bounds,
        }
    }
}

impl StableHash for StaticCompoundShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        (self.first_child as u64).stable_hash(h);
        (self.len as u64).stable_hash(h);
        self.local_bounds.stable_hash(h);
    }
}

/// append-only хранилище детей. Порядок вставки фиксирует `SubShapeID`
/// и порядок обхода в narrow phase / ray cast.
#[derive(Debug, Default)]
pub struct StaticCompoundStore {
    children: Vec<CompoundChild>,
}

impl StaticCompoundStore {
    pub fn new() -> Self { Self::default() }

    /// Добавить детей и вернуть хендл составной формы. ID назначаются
    /// автоматически по индексу, поэтому порядок вызова `add` детерминирован.
    pub fn add(&mut self, children: &[CompoundChild]) -> StaticCompoundShape {
        assert!(!children.is_empty(), "StaticCompoundStore: compound без детей");
        assert!(
            children.len() <= MAX_COMPOUND_CHILDREN,
            "StaticCompoundStore: больше {MAX_COMPOUND_CHILDREN} детей"
        );
        for child in children {
            assert!(
                child.shape.shape_type() != ShapeType::StaticCompound,
                "StaticCompoundStore: вложенные compound пока не поддерживаются"
            );
        }

        let first_child = self.children.len();
        let mut local_bounds = AABox::big_invalid();
        for (index, child) in children.iter().enumerate() {
            let mut stored = *child;
            stored.id = SubShapeId::from_index(index, children.len());
            let bounds = stored.local_bounds();
            local_bounds.expand_to_include_point(bounds.min);
            local_bounds.expand_to_include_point(bounds.max);
            self.children.push(stored);
        }
        StaticCompoundShape::new(first_child, children.len(), local_bounds)
    }

    #[inline]
    pub fn children_of(&self, shape: StaticCompoundShape) -> &[CompoundChild] {
        let from = shape.first_child as usize;
        let to = from + shape.len();
        &self.children[from..to]
    }

    #[inline]
    pub fn is_empty(&self) -> bool { self.children.is_empty() }

    #[inline]
    pub fn len(&self) -> usize { self.children.len() }
}

/// АABB локальной под-формы -> AABB в координатах родителя.
fn transform_bounds(bounds: AABox, translation: Vec3, rotation: Quat) -> AABox {
    let center = bounds.center();
    let half = bounds.extent() * Fixed::HALF;
    let signs = [Fixed::ONE, -Fixed::ONE];
    let mut out = AABox::big_invalid();
    for sx in signs {
        for sy in signs {
            for sz in signs {
                let local = center + Vec3::new(half.x * sx, half.y * sy, half.z * sz);
                out.expand_to_include_point(rotation.rotate_vec3(local) + translation);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::BoxShape;

    #[test]
    fn sub_shape_ids_are_stable() {
        assert_eq!(SubShapeId::EMPTY.raw(), u32::MAX);
        assert_eq!(SubShapeId::bits_for_len(1), 0);
        assert_eq!(SubShapeId::bits_for_len(2), 1);
        assert_eq!(SubShapeId::bits_for_len(5), 3);
        assert_eq!(SubShapeId::bits_for_len(16), 4);
        assert_eq!(SubShapeId::from_index(3, 5).raw(), 3);
        assert!(SubShapeId::EMPTY.is_empty());
    }

    #[test]
    fn store_assigns_ids_and_union_bounds() {
        let mut store = StaticCompoundStore::new();
        let a = CompoundChild::new(
            BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
            Vec3::new(-Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
            Quat::identity(),
        );
        let b = CompoundChild::new(
            BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
            Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
            Quat::identity(),
        );
        let handle = store.add(&[a, b]);
        let children = store.children_of(handle);
        assert_eq!(children.len(), 2);
        assert_eq!(children[0].id.raw(), 0);
        assert_eq!(children[1].id.raw(), 1);
        assert_eq!(handle.local_bounds().min.x, -Fixed::from_f64(1.5));
        assert_eq!(handle.local_bounds().max.x, Fixed::from_f64(1.5));
    }
}
