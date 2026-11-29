//! BroadPhase — аналог JPH BroadPhase v1: квадродерево в XZ с четырьмя
//! потомками, слоями static/moving и детерминированным порядком пар.
//!
//! Дерево строится заново из текущих bounds по запросу (v1, без инкрементальных
//! UpdatePrepare/UpdateFinalize — они придут вместе с job-графом Фазы 8).
//! API фасада не меняется: наружу тот же отсортированный список пар, что и у
//! O(n²)-версии. Это доказательная эквивалентность двух путей, а не догма о
//! неизменности physics-golden.

use crate::aabox::AABox;
use crate::body::{Body, BodyId};
use crate::prim::Fixed;
use crate::vec3::Vec3;

/// Слои broadphase по образцу Jolt: статичный мир отдельно от движущихся тел.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BroadPhaseLayer {
    Static = 0,
    Moving = 1,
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

#[derive(Clone, Copy, Debug)]
pub struct BroadPhaseSettings {
    pub max_depth: usize,
    pub leaf_capacity: usize,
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

#[derive(Debug)]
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

fn build_tree(bodies: &[&Body], margin: Vec3, settings: &BroadPhaseSettings) -> Node {
    let mut root = AABox::big_invalid();
    for body in bodies {
        root.expand_to_include_point(body.world_bounds.min - margin);
        root.expand_to_include_point(body.world_bounds.max + margin);
    }
    if !root.is_valid() {
        root = AABox::zero();
    }
    let mut tree = node_of(&root);
    let nodes: Vec<Node> = bodies.iter().map(|body| {
        let bounds = body.world_bounds;
        Node::new(
            bounds.min.x - margin.x, bounds.max.x + margin.x,
            bounds.min.z - margin.z, bounds.max.z + margin.z,
        )
    }).collect();
    for idx in 0..nodes.len() {
        insert(&mut tree, idx, &nodes, settings, 0);
    }
    tree
}

/// Для маленьких сцен SMA-перебор дешевле построения дерева; результат
/// полностью совпадает с quadtree (порядок пар сортируется одинаково).
const SMALL_SCENE: usize = 64;

fn brute_force_pairs(bodies: &[&Body], margin: Vec3) -> Vec<BodyPair> {
    let mut out = Vec::new();
    for i in 0..bodies.len() {
        for j in (i + 1)..bodies.len() {
            let (a, b) = (bodies[i], bodies[j]);
            if a.is_static() && b.is_static() {
                continue;
            }
            if a.world_bounds.expanded(margin).intersects(&b.world_bounds.expanded(margin)) {
                let (first, second) = if a.id.raw() <= b.id.raw() { (a.id, b.id) } else { (b.id, a.id) };
                out.push(BodyPair { a: first, b: second });
            }
        }
    }
    out.sort_by_key(|p| (p.a.raw(), p.b.raw()));
    out
}

/// Фасад запросов бродфазы (аналог JPH BroadPhaseQuery).
pub struct BroadPhase {
    layers: DefaultBroadPhaseLayerInterface,
    settings: BroadPhaseSettings,
}

impl BroadPhase {
    pub fn new() -> Self {
        Self { layers: DefaultBroadPhaseLayerInterface, settings: BroadPhaseSettings::default() }
    }

    #[inline]
    pub fn layer_of(&self, body: &Body) -> BroadPhaseLayer {
        self.layers.layer_of(body)
    }

    /// Все пары пересекающихся bounds; результат отсортирован по (a, b).
    pub fn find_colliding_pairs(&self, bodies: &[&Body], out: &mut Vec<BodyPair>) {
        self.find_pairs_with_margin(bodies, Fixed::ZERO, out);
    }

    /// Пары в пределах зазора `margin` — пробуждение спящих тел по Jolt
    /// (broad-phase запрашивается с `mSpeculativeContactDistance`).
    pub fn find_pairs_with_margin(&self, bodies: &[&Body], margin: Fixed, out: &mut Vec<BodyPair>) {
        out.clear();
        if bodies.is_empty() {
            return;
        }
        let margin_v = Vec3::splat(margin);
        if bodies.len() <= SMALL_SCENE {
            *out = brute_force_pairs(bodies, margin_v);
            return;
        }
        let tree = build_tree(bodies, margin_v, &self.settings);
        for (i, body) in bodies.iter().enumerate() {
            let bounds = body.world_bounds.expanded(margin_v);
            let needle = node_of(&bounds);
            let mut candidates = Vec::new();
            query_tree(&tree, &needle, &mut candidates);
            for j in candidates {
                if j == i {
                    continue;
                }
                let other = bodies[j];
                if body.is_static() && other.is_static() {
                    continue;
                }
                // Каждая пара генерируется один раз: меньший raw id первым.
                if body.id.raw() > other.id.raw()
                    || (body.id.raw() == other.id.raw() && i > j)
                {
                    continue;
                }
                if !bounds.intersects(&other.world_bounds.expanded(margin_v)) {
                    continue;
                }
                out.push(BodyPair { a: body.id, b: other.id });
            }
        }
        out.sort_by_key(|p| (p.a.raw(), p.b.raw()));
        out.dedup_by_key(|p| (p.a.raw(), p.b.raw()));
    }

    /// Тела, чьи bounds пересекают запрос (для пробуждения и будущих кастов).
    pub fn intersect_aabb(&self, query: &AABox, bodies: &[&Body], out: &mut Vec<BodyId>) {
        out.clear();
        if bodies.is_empty() {
            return;
        }
        let tree = build_tree(bodies, Vec3::zero(), &self.settings);
        let needle = node_of(query);
        let mut candidates = Vec::new();
        query_tree(&tree, &needle, &mut candidates);
        for idx in candidates {
            if query.intersects(&bodies[idx].world_bounds) {
                out.push(bodies[idx].id);
            }
        }
        out.sort_by_key(|id| id.raw());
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
    use crate::body::{BodyCreationSettings, MotionType};
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
    use crate::shapes::BoxShape;

    fn body_at(id: u32, x: f64, y: f64, z: f64, static_body: bool) -> Body {
        Body::new(
            BodyId::new(id, 0),
            &BodyCreationSettings {
                motion_type: if static_body { MotionType::Static } else { MotionType::Dynamic },
                position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::from_f64(z)),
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

    fn body(id: u32, x: f64, y: f64, static_body: bool) -> Body {
        body_at(id, x, y, 0.0, static_body)
    }

    fn brute_force(bodies: &[&Body], margin: Fixed) -> Vec<BodyPair> {
        let mut out = Vec::new();
        let m = Vec3::splat(margin);
        for i in 0..bodies.len() {
            for j in (i + 1)..bodies.len() {
                let (a, b) = (bodies[i], bodies[j]);
                if a.is_static() && b.is_static() {
                    continue;
                }
                if a.world_bounds.expanded(m).intersects(&b.world_bounds.expanded(m)) {
                    let (first, second) = if a.id.raw() <= b.id.raw() { (a.id, b.id) } else { (b.id, a.id) };
                    out.push(BodyPair { a: first, b: second });
                }
            }
        }
        out.sort_by_key(|p| (p.a.raw(), p.b.raw()));
        out
    }

    #[test]
    fn quadtree_matches_brute_force() {
        let owned = vec![
            body(0, 0.0, 0.0, false),
            body(1, 1.0, 0.0, false),
            body(2, 10.0, 0.0, false),
            body(3, 10.5, 0.0, false),
            body(4, -5.0, 4.0, false),
            body(5, 0.0, 0.0, true),
            body(6, 1.0, 0.0, true),
            body(7, 100.0, 0.0, false),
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
                body_at(id, col * 1.5, 0.0, row * 1.5, id % 17 == 0)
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
        let dynamic = body(0, 0.0, 0.0, false);
        let static_body = body(1, 0.0, 0.0, true);
        let bp = BroadPhase::new();
        assert_eq!(bp.layer_of(&dynamic), BroadPhaseLayer::Moving);
        assert_eq!(bp.layer_of(&static_body), BroadPhaseLayer::Static);
    }
}
