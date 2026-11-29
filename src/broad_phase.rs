//! BroadPhase — аналог JPH BroadPhase v1: квадродерево в XZ с четырьмя
//! потомками, слоями static/moving и детерминированным порядком пар.
//!
//! Дерево строится заново из текущих bounds по запросу (v1, без инкрементальных
//! UpdatePrepare/UpdateFinalize — они вынесены в `DEFERRED_GAPS.md`, D-005).
//! Фильтры и layer interface проверяются до генерации пар. Канонический ключ
//! пары — motion rank + индекс слота, а не `BodyId::raw()` с generation.

use std::cmp::Ordering;

use crate::aabox::AABox;
use crate::body::{Body, BodyId, MotionType};
use crate::collision_filter::{
    AcceptAllBodyFilter, AcceptAllBroadPhaseLayerFilter, AcceptAllGroupFilter,
    AcceptAllObjectLayerFilter, AcceptAllObjectLayerPairFilter,
    AcceptAllObjectVsBroadPhaseLayerFilter, BodyFilter, BroadPhaseLayerFilter, GroupFilter,
    ObjectLayerFilter, ObjectLayerPairFilter, ObjectVsBroadPhaseLayerFilter,
};
use crate::prim::Fixed;
use crate::vec3::Vec3;

/// Слои broadphase по образцу Jolt: статичный мир отдельно от движущихся тел.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BroadPhaseLayer {
    Static = 0,
    Moving = 1,
}

impl BroadPhaseLayer {
    #[inline]
    pub const fn from_index(index: usize) -> Self {
        match index { 0 => Self::Static, _ => Self::Moving }
    }
}

/// `BroadPhaseLayerInterface` из Jolt. Реализация по умолчанию выводит слой из
/// `MotionType`, не меняя `Body` и его `StableHash`.
pub trait BroadPhaseLayerInterface {
    fn layer_of(&self, body: &Body) -> BroadPhaseLayer;
}

pub struct DefaultBroadPhaseLayerInterface;

impl BroadPhaseLayerInterface for DefaultBroadPhaseLayerInterface {
    #[inline]
    fn layer_of(&self, body: &Body) -> BroadPhaseLayer {
        if body.is_static() { BroadPhaseLayer::Static } else { BroadPhaseLayer::Moving }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BroadPhaseSettings {
    pub max_depth: usize,
    pub leaf_capacity: usize,
}

impl BroadPhaseSettings {
    #[inline]
    pub fn validate(&self) {
        assert!(self.max_depth > 0, "BroadPhaseSettings: max_depth должен быть > 0");
        assert!(self.leaf_capacity > 0, "BroadPhaseSettings: leaf_capacity должен быть > 0");
    }
}

impl Default for BroadPhaseSettings {
    fn default() -> Self {
        Self { max_depth: 8, leaf_capacity: 8 }
    }
}

/// Пара кандидатов на narrow phase.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BodyPair {
    pub a: BodyId,
    pub b: BodyId,
}

/// Ключ сортировки пары: Static < Kinematic < Dynamic, затем индекс слота,
/// затем raw. Такой порядок сохраняет физический путь уже зафиксированных
/// сцен: смена generation при переиспользовании слота не влияет на пару.
/// Направление обхода в Jolt обратное (активное тело первым); здесь важен
/// не он, а детерминированный ключ, поэтому расхождение зафиксировано в
/// `DEFERRED_GAPS.md` (D-010).
type OrderKey = (u8, u32, u32);

#[inline]
fn order_key(body: &Body) -> OrderKey {
    let rank = match body.motion_type {
        MotionType::Static => 0,
        MotionType::Kinematic => 1,
        MotionType::Dynamic => 2,
    };
    (rank, body.id.index(), body.id.raw())
}

/// Порядок пар Jolt: «более динамичное» тело первым, при равенстве — меньший
/// индекс. Это замена нестабильного `BodyId::raw()`-порядка из старой версии.
#[inline]
pub fn body_order(a: &Body, b: &Body) -> Ordering {
    order_key(a).cmp(&order_key(b))
}

#[inline]
pub fn canonical_pair(a: &Body, b: &Body) -> BodyPair {
    if body_order(a, b) == Ordering::Greater {
        BodyPair { a: b.id, b: a.id }
    } else {
        BodyPair { a: a.id, b: b.id }
    }
}

/// Jolt `sFindCollidingPairsCanCollide`: без dynamic и без kinematic-vs-sensor
/// пары нет. Сенсоры пока не реализованы (D-004).
#[inline]
fn motion_pair_allowed(a: &Body, b: &Body) -> bool {
    (a.is_dynamic() || b.is_dynamic())
        && !(a.is_static() && b.is_static())
}

#[derive(Clone, Debug)]
struct Node {
    min_x: Fixed,
    max_x: Fixed,
    min_z: Fixed,
    max_z: Fixed,
    entries: Vec<usize>,
    children: Vec<Node>,
}

impl Node {
    fn new(min_x: Fixed, max_x: Fixed, min_z: Fixed, max_z: Fixed) -> Self {
        Self { min_x, max_x, min_z, max_z, entries: Vec::new(), children: Vec::new() }
    }

    #[inline]
    fn overlaps(&self, b: &Node) -> bool {
        self.min_x <= b.max_x && b.min_x <= self.max_x
            && self.min_z <= b.max_z && b.min_z <= self.max_z
    }

    fn split(&mut self) {
        // Половина через i128: ни переполнения, ни ошибки округления к нулю
        // для отрицательных координат (-3 и -3 дают -3, а не -2).
        let mx = Fixed::from_raw(((self.min_x.raw() as i128 + self.max_x.raw() as i128) / 2) as i64);
        let mz = Fixed::from_raw(((self.min_z.raw() as i128 + self.max_z.raw() as i128) / 2) as i64);
        self.children = vec![
            Node::new(self.min_x, mx, self.min_z, mz),
            Node::new(mx, self.max_x, self.min_z, mz),
            Node::new(self.min_x, mx, mz, self.max_z),
            Node::new(mx, self.max_x, mz, self.max_z),
        ];
    }
}

#[inline]
fn node_of(bounds: &AABox) -> Node {
    Node::new(bounds.min.x, bounds.max.x, bounds.min.z, bounds.max.z)
}

fn insert(node: &mut Node, idx: usize, nodes: &[Node], settings: &BroadPhaseSettings, depth: usize) {
    let body_node = &nodes[idx];
    if !node.overlaps(body_node) {
        return;
    }
    if node.children.is_empty() {
        if node.entries.len() < settings.leaf_capacity || depth >= settings.max_depth {
            node.entries.push(idx);
            return;
        }
        node.split();
        let old = std::mem::take(&mut node.entries);
        for entry in old {
            insert_into_children(node, entry, nodes, settings, depth + 1);
        }
    }
    insert_into_children(node, idx, nodes, settings, depth + 1);
}

fn insert_into_children(node: &mut Node, idx: usize, nodes: &[Node], settings: &BroadPhaseSettings, depth: usize) {
    let body_node = &nodes[idx];
    for child in &mut node.children {
        if child.overlaps(body_node) {
            insert(child, idx, nodes, settings, depth);
        }
    }
}

fn query_tree(node: &Node, needle: &Node, out: &mut Vec<usize>) {
    if !node.overlaps(needle) {
        return;
    }
    out.extend_from_slice(&node.entries);
    for child in &node.children {
        query_tree(child, needle, out);
    }
}

/// Дерево для подмножества тел. Записи хранят глобальные индексы `bodies`,
/// чтобы запрос мог сразу брать `BodyId` без обратного поиска.
fn build_tree(bodies: &[&Body], indices: &[usize], margin: Vec3, settings: &BroadPhaseSettings) -> Node {
    let mut root = AABox::big_invalid();
    let empty = node_of(&AABox::zero());
    let mut nodes = vec![empty; bodies.len()];
    for &idx in indices {
        let expanded = bodies[idx].world_bounds.expanded(margin);
        root.expand_to_include_point(expanded.min);
        root.expand_to_include_point(expanded.max);
        nodes[idx] = node_of(&expanded);
    }
    if !root.is_valid() {
        root = AABox::zero();
    }
    let mut tree = node_of(&root);
    for &idx in indices {
        insert(&mut tree, idx, &nodes, settings, 0);
    }
    tree
}

/// Для маленьких сцен SMA-перебор дешевле построения дерева; результат
/// полностью совпадает с quadtree (порядок пар сортируется одинаково).
const SMALL_SCENE: usize = 64;

fn brute_force_pairs(
    bodies: &[&Body],
    margin: Vec3,
    pair_filter: &dyn ObjectLayerPairFilter,
    object_vs_bp: &dyn ObjectVsBroadPhaseLayerFilter,
    group_filter: &dyn GroupFilter,
    layers: &dyn BroadPhaseLayerInterface,
) -> Vec<(BodyPair, (OrderKey, OrderKey))> {
    let mut out = Vec::new();
    for i in 0..bodies.len() {
        for j in (i + 1)..bodies.len() {
            let (a, b) = (bodies[i], bodies[j]);
            if !motion_pair_allowed(a, b) {
                continue;
            }
            // Направленный object-vs-broadphase фильтр проверяется активным
            // телом относительно дерева цели, как в Jolt. Канонический
            // порядок пары при этом не меняется.
            let (query, target) = if a.is_static() && !b.is_static() {
                (b, a)
            } else if b.is_static() && !a.is_static() {
                (a, b)
            } else if order_key(a) <= order_key(b) {
                (a, b)
            } else {
                (b, a)
            };
            if !pair_filter.should_collide(a.object_layer, b.object_layer)
                || !object_vs_bp.should_collide(query.object_layer, layers.layer_of(target))
                || !group_filter.can_collide(a.collision_group, b.collision_group)
            {
                continue;
            }
            if a.world_bounds.expanded(margin).intersects(&b.world_bounds.expanded(margin)) {
                let pair = canonical_pair(a, b);
                let key = if order_key(a) <= order_key(b) {
                    (order_key(a), order_key(b))
                } else {
                    (order_key(b), order_key(a))
                };
                out.push((pair, key));
            }
        }
    }
    out.sort_by_key(|&(_, key)| key);
    out.dedup_by_key(|&mut (_, key)| key);
    out
}

/// Фасад запросов бродфазы (аналог JPH BroadPhaseQuery).
pub struct BroadPhase {
    layers: Box<dyn BroadPhaseLayerInterface>,
    settings: BroadPhaseSettings,
}

impl BroadPhase {
    pub fn new() -> Self {
        Self {
            layers: Box::new(DefaultBroadPhaseLayerInterface),
            settings: BroadPhaseSettings::default(),
        }
    }

    #[inline]
    pub fn layer_of(&self, body: &Body) -> BroadPhaseLayer {
        self.layers.layer_of(body)
    }

    /// Статическая конфигурация сцены: не входит в `state_hash` и снимок.
    pub fn set_layer_interface(&mut self, interface: impl BroadPhaseLayerInterface + 'static) {
        self.layers = Box::new(interface);
    }

    /// Прямая замена настроек дерева; невалидные значения отбрасываются сразу.
    pub fn set_settings(&mut self, settings: BroadPhaseSettings) {
        settings.validate();
        self.settings = settings;
    }

    /// Все пары пересекающихся bounds; результат отсортирован по канону.
    pub fn find_colliding_pairs(&self, bodies: &[&Body], out: &mut Vec<BodyPair>) {
        self.find_pairs_with_margin(bodies, Fixed::ZERO, out);
    }

    /// Пары в пределах зазора `margin` — пробуждение спящих тел по Jolt
    /// (broad-phase запрашивается с `mSpeculativeContactDistance`).
    pub fn find_pairs_with_margin(&self, bodies: &[&Body], margin: Fixed, out: &mut Vec<BodyPair>) {
        self.find_pairs_with_margin_filtered(
            bodies,
            margin,
            out,
            &AcceptAllObjectLayerPairFilter,
            &AcceptAllObjectVsBroadPhaseLayerFilter,
            &AcceptAllGroupFilter,
        );
    }

    /// Jolt-порядок проверок: BP-layer → object layer → pair filter →
    /// motion/sensor → group → финальный `Overlaps()`. Фильтры приходят
    /// сюда из `PhysicsSystem` и вызываются один раз на каноническую пару.
    pub fn find_pairs_with_margin_filtered(
        &self,
        bodies: &[&Body],
        margin: Fixed,
        out: &mut Vec<BodyPair>,
        pair_filter: &dyn ObjectLayerPairFilter,
        object_vs_bp: &dyn ObjectVsBroadPhaseLayerFilter,
        group_filter: &dyn GroupFilter,
    ) {
        self.settings.validate();
        assert!(margin >= Fixed::ZERO, "BroadPhase: отрицательный margin сужает bounds");
        out.clear();
        if bodies.is_empty() {
            return;
        }
        let margin_v = Vec3::splat(margin);
        if bodies.len() <= SMALL_SCENE {
            let pairs = brute_force_pairs(
                bodies, margin_v, pair_filter, object_vs_bp, group_filter, self.layers.as_ref(),
            );
            out.extend(pairs.into_iter().map(|(pair, _)| pair));
            return;
        }

        let mut indices = vec![Vec::new(); 2];
        for (index, body) in bodies.iter().enumerate() {
            indices[self.layers.layer_of(body) as usize].push(index);
        }
        let trees: Vec<Option<Node>> = indices
            .iter()
            .map(|idx| {
                if idx.is_empty() { None } else { Some(build_tree(bodies, idx, margin_v, &self.settings)) }
            })
            .collect();

        let mut pairs: Vec<(BodyPair, (OrderKey, OrderKey))> = Vec::new();
        let mut candidates = Vec::new();
        for active in 0..2 {
            for &i in &indices[active] {
                let body = bodies[i];
                // Jolt запрашивает дерево активным телом; статичное активным не бывает.
                if !body.is_dynamic() && !body.is_kinematic() {
                    continue;
                }
                let bounds = body.world_bounds.expanded(margin_v);
                let needle = node_of(&bounds);
                for target in 0..2 {
                    let target_layer = BroadPhaseLayer::from_index(target);
                    if !object_vs_bp.should_collide(body.object_layer, target_layer) {
                        continue;
                    }
                    let Some(tree) = &trees[target] else { continue };
                    candidates.clear();
                    query_tree(tree, &needle, &mut candidates);
                    for &j in &candidates {
                        if i == j {
                            continue;
                        }
                        let other = bodies[j];
                        if !motion_pair_allowed(body, other) {
                            continue;
                        }
                        if !pair_filter.should_collide(body.object_layer, other.object_layer)
                            || !group_filter.can_collide(body.collision_group, other.collision_group)
                        {
                            continue;
                        }
                        if !bounds.intersects(&other.world_bounds.expanded(margin_v)) {
                            continue;
                        }
                        let pair = canonical_pair(body, other);
                        let key = if order_key(body) <= order_key(other) {
                            (order_key(body), order_key(other))
                        } else {
                            (order_key(other), order_key(body))
                        };
                        pairs.push((pair, key));
                    }
                }
            }
        }
        pairs.sort_by_key(|&(_, key)| key);
        pairs.dedup_by_key(|&mut (_, key)| key);
        out.extend(pairs.into_iter().map(|(pair, _)| pair));
    }

    /// Тела, чьи bounds пересекают запрос. BP/object/body фильтры отсекают
    /// кандидатов до построения дерева, как в Jolt `BroadPhaseQuery`.
    pub fn intersect_aabb(&self, query: &AABox, bodies: &[&Body], out: &mut Vec<BodyId>) {
        self.intersect_aabb_filtered(
            query,
            bodies,
            out,
            &AcceptAllBroadPhaseLayerFilter,
            &AcceptAllObjectLayerFilter,
            &AcceptAllBodyFilter,
        );
    }

    pub fn intersect_aabb_filtered(
        &self,
        query: &AABox,
        bodies: &[&Body],
        out: &mut Vec<BodyId>,
        bp_filter: &dyn BroadPhaseLayerFilter,
        object_filter: &dyn ObjectLayerFilter,
        body_filter: &dyn BodyFilter,
    ) {
        self.settings.validate();
        out.clear();
        let indices: Vec<usize> = bodies
            .iter()
            .enumerate()
            .filter(|(_, body)| {
                bp_filter.should_collide(self.layers.layer_of(body))
                    && object_filter.should_collide(body.object_layer)
                    && body_filter.should_collide(body.id)
            })
            .map(|(index, _)| index)
            .collect();
        if indices.is_empty() {
            return;
        }
        let tree = build_tree(bodies, &indices, Vec3::zero(), &self.settings);
        let needle = node_of(query);
        let mut candidates = Vec::new();
        query_tree(&tree, &needle, &mut candidates);
        for idx in candidates {
            if query.intersects(&bodies[idx].world_bounds) {
                out.push(bodies[idx].id);
            }
        }
        out.sort_by_key(|id| (id.index(), id.raw()));
        out.dedup_by_key(|id| id.raw());
    }
}

impl Default for BroadPhase {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::BodyCreationSettings;
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use crate::shapes::BoxShape;

    fn body_at(id: BodyId, x: f64, z: f64, static_body: bool) -> Body {
        Body::new(
            id,
            &BodyCreationSettings {
                motion_type: if static_body { MotionType::Static } else { MotionType::Dynamic },
                position: Vec3::new(Fixed::from_f64(x), Fixed::ZERO, Fixed::from_f64(z)),
                mass: Fixed::ONE,
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        )
    }

    fn body(id: u32, x: f64, static_body: bool) -> Body {
        body_at(BodyId::new(id, 0), x, 0.0, static_body)
    }

    fn brute_force(bodies: &[&Body], margin: Fixed) -> Vec<BodyPair> {
        let pairs = brute_force_pairs(
            bodies,
            Vec3::splat(margin),
            &AcceptAllObjectLayerPairFilter,
            &AcceptAllObjectVsBroadPhaseLayerFilter,
            &AcceptAllGroupFilter,
            &DefaultBroadPhaseLayerInterface,
        );
        pairs.into_iter().map(|(pair, _)| pair).collect()
    }

    #[test]
    fn quadtree_matches_brute_force() {
        let owned = vec![
            body(0, 0.0, false),
            body(1, 1.0, false),
            body(2, 10.0, false),
            body(3, 10.5, false),
            body(4, -5.0, false),
            body(5, 0.0, true),
            body(6, 1.0, true),
            body(7, 100.0, false),
        ];
        let refs: Vec<_> = owned.iter().collect();
        let bp = BroadPhase::new();
        for margin in [Fixed::ZERO, Fixed::from_f64(0.5)] {
            let mut tree_pairs = Vec::new();
            bp.find_pairs_with_margin(&refs, margin, &mut tree_pairs);
            assert_eq!(tree_pairs, brute_force(&refs, margin));
        }
    }

    #[test]
    fn quadtree_large_scene_matches_brute_force() {
        // 100 тел > SMALL_SCENE: проверяем именно путь дерева, а не fallback.
        let owned: Vec<Body> = (0..100)
            .map(|id| {
                let col = (id % 10) as f64;
                let row = (id / 10) as f64;
                body_at(
                    BodyId::new(id, 0),
                    col * 1.5,
                    row * 1.5,
                    id % 17 == 0,
                )
            })
            .collect();
        let refs: Vec<_> = owned.iter().collect();
        let bp = BroadPhase::new();
        for margin in [Fixed::ZERO, Fixed::from_f64(0.25)] {
            let mut tree_pairs = Vec::new();
            bp.find_pairs_with_margin(&refs, margin, &mut tree_pairs);
            assert_eq!(tree_pairs, brute_force(&refs, margin));
        }
    }

    #[test]
    fn layers_come_from_motion_type() {
        let dynamic = body(0, 0.0, false);
        let static_body = body(1, 0.0, true);
        let bp = BroadPhase::new();
        assert_eq!(bp.layer_of(&dynamic), BroadPhaseLayer::Moving);
        assert_eq!(bp.layer_of(&static_body), BroadPhaseLayer::Static);
    }

    #[test]
    fn canonical_order_ignores_generation_and_uses_slot_index() {
        // Старый raw-порядок поставил бы gen=0 раньше gen=2, хотя это тот же слот.
        let reused = body_at(BodyId::new(0, 2), 0.0, 0.0, false);
        let other = body_at(BodyId::new(1, 0), 1.0, 0.0, false);
        assert_eq!(canonical_pair(&reused, &other).a, reused.id);
        assert_eq!(canonical_pair(&other, &reused).a, reused.id);

        let floor = body_at(BodyId::new(0, 0), 0.0, 0.0, true);
        let ball = body_at(BodyId::new(1, 0), 0.0, 0.0, false);
        assert_eq!(canonical_pair(&floor, &ball).a, floor.id, "Static первее Dynamic");
    }

    #[test]
    fn layer_interface_and_settings_are_configurable() {
        struct ByLayer;
        impl BroadPhaseLayerInterface for ByLayer {
            fn layer_of(&self, body: &Body) -> BroadPhaseLayer {
                if body.object_layer == 0 { BroadPhaseLayer::Static } else { BroadPhaseLayer::Moving }
            }
        }
        let owned = [body(0, 0.0, false), body(1, 1.0, false)];
        let mut bp = BroadPhase::new();
        assert_eq!(bp.layer_of(&owned[0]), BroadPhaseLayer::Moving);
        bp.set_layer_interface(ByLayer);
        assert_eq!(bp.layer_of(&owned[0]), BroadPhaseLayer::Static);

        bp.set_settings(BroadPhaseSettings { max_depth: 3, leaf_capacity: 2 });
        assert!(std::panic::catch_unwind(|| BroadPhaseSettings { max_depth: 0, leaf_capacity: 2 }.validate()).is_err());
        assert!(std::panic::catch_unwind(|| BroadPhaseSettings { max_depth: 3, leaf_capacity: 0 }.validate()).is_err());
    }

    #[test]
    fn intersect_aabb_returns_only_overlapping_bodies() {
        let owned = [body(0, 0.0, false), body(1, 10.0, true), body(2, 20.0, false)];
        let refs: Vec<_> = owned.iter().collect();
        let bp = BroadPhase::new();
        let mut out = Vec::new();
        bp.intersect_aabb(
            &AABox::from_center_half_extent(Vec3::zero(), Vec3::splat(Fixed::from_int(2))),
            &refs,
            &mut out,
        );
        assert_eq!(out, vec![owned[0].id]);
    }

    #[test]
    fn margin_is_validated() {
        let owned = [body(0, 0.0, false), body(1, 1.0, false)];
        let refs: Vec<_> = owned.iter().collect();
        let bp = BroadPhase::new();
        let mut out = Vec::new();
        assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            bp.find_pairs_with_margin(&refs, Fixed::from_int(-1), &mut out)
        })).is_err());
    }
}
