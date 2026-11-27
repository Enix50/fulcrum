//! BroadPhase — аналог JPH BroadPhase. API финальный, реализация v0:
//! O(n²) по телам (план: замена на quadtree в Фазе 5 без смены API).
//!
//! Jolt-граф шага: UpdatePrepare -> ... -> UpdateFinalize. У нас v0 — один
//! проход за шаг. TODO(phase5): квадродерево на слой (static/moving),
//! инкрементальная перестройка (prepare/finalize), 4 потомка под SIMD.

use crate::aabox::AABox;
use crate::body::{Body, BodyId};

/// Пара кандидатов на narrow phase.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BodyPair {
    pub a: BodyId,
    pub b: BodyId,
}

/// Фасад запросов бродфазы (аналог JPH BroadPhaseQuery).
pub struct BroadPhase;

impl BroadPhase {
    pub fn new() -> Self {
        Self
    }

    /// Все пары пересекающихся bounds. O(n²) — v0 намеренно примитивно:
    /// правильность API и семантики важнее скорости на этом этапе.
    ///
    /// Статичные пары отсекаются сразу. TODO(phase5): object/broad-phase layer
    /// фильтры (Jolt: BroadPhaseLayerInterface).
    pub fn find_colliding_pairs(&self, bodies: &[&Body], out: &mut Vec<BodyPair>) {
        out.clear();
        for i in 0..bodies.len() {
            for j in (i + 1)..bodies.len() {
                let (a, b) = (bodies[i], bodies[j]);
                if a.is_static() && b.is_static() {
                    continue; // статичный статичному не нужен контакт
                }
                if a.world_bounds.intersects(&b.world_bounds) {
                    // Меньший id первым — детерминированный порядок пар.
                    let (first, second) = if a.id.raw() <= b.id.raw() { (a.id, b.id) } else { (b.id, a.id) };
                    out.push(BodyPair { a: first, b: second });
                }
            }
        }
        // Сортировка по (a, b): порядок пар — часть детерминизма (план, Фаза 8).
        out.sort_by_key(|p| (p.a.raw(), p.b.raw()));
    }

    /// Тела, чьи bounds пересекают запрос (для пробуждения и будущих кастов).
    pub fn intersect_aabb(&self, query: &AABox, bodies: &[&Body], out: &mut Vec<BodyId>) {
        out.clear();
        for b in bodies {
            if b.world_bounds.intersects(query) {
                out.push(b.id);
            }
        }
    }
}

impl Default for BroadPhase {
    fn default() -> Self {
        Self::new()
    }
}
