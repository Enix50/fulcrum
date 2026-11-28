//! CollisionDispatch v1 — таблица `collide_fn[ShapeTypeA][ShapeTypeB]`.
//! Аналог Jolt `CollisionDispatch::sCollideShapeVsShape`: известные пары
//! регистрируются явно, симметрию даёт swap-обёртка. Аналитические пары —
//! fast-path; ConvexHull и будущие выпуклые формы идут через GJK/EPA.

use crate::body::{Body, MotionType};
use crate::narrowphase::box_box::box_box_manifold;
use crate::narrowphase::box_plane::box_plane_manifold;
use crate::narrowphase::capsule_box::capsule_box_manifold;
use crate::narrowphase::capsule_capsule::capsule_capsule_manifold;
use crate::narrowphase::capsule_plane::capsule_plane_manifold;
use crate::narrowphase::capsule_sphere::capsule_sphere_manifold;
use crate::narrowphase::convex_hull_plane::convex_hull_plane_manifold;
use crate::narrowphase::convex_hull_sphere::convex_hull_sphere_manifold;
use crate::narrowphase::gjk_epa::{convex_convex_manifold, convex_convex_swapped};
use crate::narrowphase::manifold::ContactManifold;
use crate::narrowphase::sphere_box::sphere_box_manifold;
use crate::narrowphase::sphere_plane::sphere_plane_manifold;
use crate::narrowphase::sphere_sphere::sphere_sphere_manifold;
use crate::narrowphase::util::flip_manifold;
use crate::shapes::{CompoundChild, Shape, ShapeType, StaticCompoundStore, SubShapeId};

pub type CollideFn = fn(&Body, &Body) -> Option<ContactManifold>;

#[inline]
fn idx(t: ShapeType) -> usize {
    match t {
        ShapeType::Box => 0,
        ShapeType::Sphere => 1,
        ShapeType::Plane => 2,
        ShapeType::Capsule => 3,
        ShapeType::ConvexHull => 4,
        ShapeType::StaticCompound => 5,
    }
}

fn no_contact(_: &Body, _: &Body) -> Option<ContactManifold> { None }

fn box_sphere(a: &Body, b: &Body) -> Option<ContactManifold> {
    sphere_box_manifold(b, a).map(flip_manifold)
}
fn plane_sphere(a: &Body, b: &Body) -> Option<ContactManifold> {
    sphere_plane_manifold(b, a).map(flip_manifold)
}
fn plane_box(a: &Body, b: &Body) -> Option<ContactManifold> {
    box_plane_manifold(b, a).map(flip_manifold)
}
fn plane_capsule(a: &Body, b: &Body) -> Option<ContactManifold> {
    capsule_plane_manifold(b, a).map(flip_manifold)
}
fn sphere_capsule(a: &Body, b: &Body) -> Option<ContactManifold> {
    capsule_sphere_manifold(b, a).map(flip_manifold)
}
fn box_capsule(a: &Body, b: &Body) -> Option<ContactManifold> {
    capsule_box_manifold(b, a).map(flip_manifold)
}
/// Временное тело для ребёнка compound. `id`, `object_layer` и `collision_group`
/// берутся от родителя: солвер ищет тела по `m.a`/`m.b`, а под-форма — это часть
/// того же тела, а не самостоятельный объект. В `motion` геометрия не нуждается.
fn child_body(parent: &Body, child: &CompoundChild) -> Body {
    let position = child.world_position(parent.position, parent.rotation);
    let rotation = child.world_rotation(parent.rotation);
    Body {
        id: parent.id,
        motion_type: MotionType::Static,
        object_layer: parent.object_layer,
        collision_group: parent.collision_group,
        shape: Some(child.shape),
        position,
        rotation,
        local_bounds: child.shape.local_bounds(),
        world_bounds: child.shape.world_bounds(position, rotation),
        motion: None,
        is_active: false,
    }
}

fn plane_convex_hull(a: &Body, b: &Body) -> Option<ContactManifold> {
    convex_hull_plane_manifold(b, a).map(flip_manifold)
}
fn sphere_convex_hull(a: &Body, b: &Body) -> Option<ContactManifold> {
    convex_hull_sphere_manifold(b, a).map(flip_manifold)
}

/// Таблица collide_fn[A][B]. `None` в ячейке означает «пара не зарегистрирована» —
/// так обрабатывается только plane-plane (обе статичные формы).
pub struct CollisionDispatch {
    table: [[Option<CollideFn>; 6]; 6],
}

impl CollisionDispatch {
    pub fn new() -> Self {
        let mut out = Self { table: [[None; 6]; 6] };
        out.register(ShapeType::Box, ShapeType::Box, box_box_manifold);
        out.register(ShapeType::Sphere, ShapeType::Sphere, sphere_sphere_manifold);
        out.register(ShapeType::Plane, ShapeType::Plane, no_contact);
        out.register(ShapeType::Sphere, ShapeType::Box, sphere_box_manifold);
        out.register(ShapeType::Box, ShapeType::Sphere, box_sphere);
        out.register(ShapeType::Sphere, ShapeType::Plane, sphere_plane_manifold);
        out.register(ShapeType::Plane, ShapeType::Sphere, plane_sphere);
        out.register(ShapeType::Box, ShapeType::Plane, box_plane_manifold);
        out.register(ShapeType::Plane, ShapeType::Box, plane_box);
        // Капсула = отрезок ⊕ сфера: все четыре пары с ней аналитические.
        // GJK/EPA остаётся как общий путь для будущих выпуклых форм.
        out.register(ShapeType::Capsule, ShapeType::Capsule, capsule_capsule_manifold);
        out.register(ShapeType::Capsule, ShapeType::Box, capsule_box_manifold);
        out.register(ShapeType::Box, ShapeType::Capsule, box_capsule);
        out.register(ShapeType::Capsule, ShapeType::Sphere, capsule_sphere_manifold);
        out.register(ShapeType::Sphere, ShapeType::Capsule, sphere_capsule);
        out.register(ShapeType::Capsule, ShapeType::Plane, capsule_plane_manifold);
        out.register(ShapeType::Plane, ShapeType::Capsule, plane_capsule);
        // ConvexHull — новая форма Фазы 5. Против плоскости и сферы — аналитика;
        // против box и другой оболочки остаётся общий GJK/EPA.
        out.register(ShapeType::ConvexHull, ShapeType::ConvexHull, convex_convex_manifold);
        out.register(ShapeType::ConvexHull, ShapeType::Box, convex_convex_manifold);
        out.register(ShapeType::Box, ShapeType::ConvexHull, convex_convex_swapped);
        out.register(ShapeType::ConvexHull, ShapeType::Sphere, convex_hull_sphere_manifold);
        out.register(ShapeType::Sphere, ShapeType::ConvexHull, sphere_convex_hull);
        out.register(ShapeType::ConvexHull, ShapeType::Capsule, convex_convex_manifold);
        out.register(ShapeType::Capsule, ShapeType::ConvexHull, convex_convex_swapped);
        out.register(ShapeType::ConvexHull, ShapeType::Plane, convex_hull_plane_manifold);
        out.register(ShapeType::Plane, ShapeType::ConvexHull, plane_convex_hull);
        out
    }

    pub fn register(&mut self, a: ShapeType, b: ShapeType, f: CollideFn) {
        debug_assert!(
            !matches!(a, ShapeType::StaticCompound) && !matches!(b, ShapeType::StaticCompound),
            "compound раскрывается в collide_all, а не в таблице пар"
        );
        self.table[idx(a)][idx(b)] = Some(f);
    }

    #[inline]
    pub fn get(&self, a: ShapeType, b: ShapeType) -> Option<CollideFn> {
        // Compound пока раскрывается на уровне PhysicsSystem через store;
        // прямой вызов таблицы для него не определён.
        if matches!(a, ShapeType::StaticCompound) || matches!(b, ShapeType::StaticCompound) {
            return None;
        }
        self.table[idx(a)][idx(b)]
    }

    /// Нормаль многообразия всегда от A к B, ids соответствуют аргументам.
    pub fn collide(&self, a: &Body, b: &Body) -> Option<ContactManifold> {
        // Тела Фазы 1 создавались без формы и неявно считались box по bounds.
        let ta = a.shape.map_or(ShapeType::Box, |s| s.shape_type());
        let tb = b.shape.map_or(ShapeType::Box, |s| s.shape_type());
        (self.get(ta, tb)?)(a, b)
    }

    /// Все многообразия пары. Для compound раскрывает детей в порядке store
    /// и вызывает тот же dispatch, что и для одиночных форм: swap-обёртки
    /// сами правильно расставляют ids, нормаль и точку. `sub_a`/`sub_b`
    /// добавляются уже после вызова, чтобы не подменять геометрию вручную.
    pub fn collide_all(
        &self,
        store: &StaticCompoundStore,
        a: &Body,
        b: &Body,
    ) -> Vec<ContactManifold> {
        let ta = a.shape.map_or(ShapeType::Box, |s| s.shape_type());
        let tb = b.shape.map_or(ShapeType::Box, |s| s.shape_type());

        match (ta, tb) {
            (ShapeType::StaticCompound, ShapeType::StaticCompound) => {
                let (Some(Shape::StaticCompound(ha)), Some(Shape::StaticCompound(hb))) =
                    (a.shape, b.shape)
                else {
                    return Vec::new();
                };
                let mut out = Vec::new();
                for ca in store.children_of(ha) {
                    let child_a = child_body(a, ca);
                    for cb in store.children_of(hb) {
                        let child_b = child_body(b, cb);
                        if let Some(mut m) = self.collide(&child_a, &child_b) {
                            m.sub_a = ca.id;
                            m.sub_b = cb.id;
                            out.push(m);
                        }
                    }
                }
                out
            }
            (ShapeType::StaticCompound, _) => {
                let Some(Shape::StaticCompound(h)) = a.shape else {
                    return Vec::new();
                };
                let mut out = Vec::new();
                for child in store.children_of(h) {
                    let child_a = child_body(a, child);
                    if let Some(mut m) = self.collide(&child_a, b) {
                        m.sub_a = child.id;
                        m.sub_b = SubShapeId::EMPTY;
                        out.push(m);
                    }
                }
                out
            }
            (_, ShapeType::StaticCompound) => {
                let Some(Shape::StaticCompound(h)) = b.shape else {
                    return Vec::new();
                };
                let mut out = Vec::new();
                for child in store.children_of(h) {
                    let child_b = child_body(b, child);
                    if let Some(mut m) = self.collide(a, &child_b) {
                        m.sub_a = SubShapeId::EMPTY;
                        m.sub_b = child.id;
                        out.push(m);
                    }
                }
                out
            }
            _ => self.collide(a, b).into_iter().collect(),
        }
    }
}

impl Default for CollisionDispatch {
    fn default() -> Self { Self::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{BodyCreationSettings, BodyId, MotionType};
    use crate::prim::Fixed;
    use crate::shapes::{PlaneShape, SphereShape};
    use crate::vec3::Vec3;

    #[test]
    fn table_covers_all_pair_cells() {
        let d = CollisionDispatch::new();
        let types = [
            ShapeType::Box, ShapeType::Sphere, ShapeType::Plane, ShapeType::Capsule,
            ShapeType::ConvexHull,
        ];
        for a in types {
            for b in types {
                assert!(d.get(a, b).is_some(), "не зарегистрирована пара {a:?}/{b:?}");
            }
        }
    }

    #[test]
    fn swap_flips_normal_and_ids() {
        let d = CollisionDispatch::new();
        let sphere = Body::new(
            BodyId::new(0, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.5), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: Some(SphereShape::new(Fixed::ONE).into()),
                ..Default::default()
            },
        );
        let ground = Body::new(
            BodyId::new(1, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Static,
                shape: Some(PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into()),
                ..Default::default()
            },
        );
        let direct = d.collide(&sphere, &ground).unwrap();
        let swapped = d.collide(&ground, &sphere).unwrap();
        assert_eq!(swapped.a, direct.b);
        assert_eq!(swapped.b, direct.a);
        assert_eq!(swapped.normal, -direct.normal);
        assert_eq!(swapped.points, direct.points);
    }
}
