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
use crate::prim::Fixed;
use crate::shapes::{
    CompoundChild, HeightFieldStore, MeshStore, Shape, ShapeStores, ShapeType, StaticCompoundStore,
    SubShapeId, TriangleShape,
};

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
        // Новые формы раскрываются в collide_all_in до обращения к таблице.
        ShapeType::Mesh => 6,
        ShapeType::HeightField => 7,
        ShapeType::Triangle => 8,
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
/// Временное тело для ребёнка compound или triangles mesh/heightfield. `id`,
/// `object_layer` и `collision_group` берутся от родителя: солвер ищет тела по
/// `m.a`/`m.b`, а под-форма — это часть того же тела, а не объект. В `motion`
/// геометрия не нуждается.
fn sub_body(parent: &Body, shape: Shape, position: crate::vec3::Vec3, rotation: crate::quat::Quat) -> Body {
    Body {
        id: parent.id,
        motion_type: MotionType::Static,
        object_layer: parent.object_layer,
        collision_group: parent.collision_group,
        shape,
        position,
        rotation,
        local_bounds: shape.local_bounds(),
        world_bounds: shape.world_bounds(position, rotation),
        motion: None,
        is_active: false,
    }
}

#[inline]
fn child_body(parent: &Body, child: &CompoundChild) -> Body {
    sub_body(
        parent,
        child.shape,
        child.world_position(parent.position, parent.rotation),
        child.world_rotation(parent.rotation),
    )
}

#[inline]
fn triangle_body(parent: &Body, triangle: TriangleShape) -> Body {
    sub_body(parent, Shape::Triangle(triangle), parent.position, parent.rotation)
}

fn plane_convex_hull(a: &Body, b: &Body) -> Option<ContactManifold> {
    convex_hull_plane_manifold(b, a).map(flip_manifold)
}
fn sphere_convex_hull(a: &Body, b: &Body) -> Option<ContactManifold> {
    convex_hull_sphere_manifold(b, a).map(flip_manifold)
}

/// Под-форма без пути (обычное тело) остаётся `EMPTY`, как в FCL1. Путь из
/// нулевых битов (compound с одним ребёнком) — валидный ID `0`.
#[inline]
fn emit_sub(path: SubShapeId) -> SubShapeId {
    if path.is_empty() { SubShapeId::EMPTY } else { path }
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
            idx(a) < 6 && idx(b) < 6,
            "compound/mesh/heightfield/triangle раскрываются в collide_all_in, а не в таблице пар"
        );
        self.table[idx(a)][idx(b)] = Some(f);
    }

    #[inline]
    pub fn get(&self, a: ShapeType, b: ShapeType) -> Option<CollideFn> {
        // Compound/mesh/heightfield раскрываются через store; triangle —
        // внутренняя форма узкой фазы. Прямого слота в таблице для них нет.
        let (ia, ib) = (idx(a), idx(b));
        if ia >= 6 || ib >= 6 {
            return None;
        }
        self.table[ia][ib]
    }

    /// Нормаль многообразия всегда от A к B, ids соответствуют аргументам.
    pub fn collide(&self, a: &Body, b: &Body) -> Option<ContactManifold> {
        let ta = a.shape.shape_type();
        let tb = b.shape.shape_type();
        (self.get(ta, tb)?)(a, b)
    }

    /// Старый вызов без mesh/heightfield store: для сцен без новых форм.
    pub fn collide_all(
        &self,
        store: &StaticCompoundStore,
        a: &Body,
        b: &Body,
    ) -> Vec<ContactManifold> {
        let meshes = MeshStore::new();
        let height_fields = HeightFieldStore::new();
        self.collide_all_in(ShapeStores::new(store, &meshes, &height_fields), a, b)
    }

    /// Все многообразия пары. Compound, mesh и height field раскрываются в
    /// детерминированном порядке store; sub-ID складываются как в Jolt —
    /// биты родителя младше, локальный ID ребёнка/triangle пишется выше.
    pub fn collide_all_in(
        &self,
        stores: ShapeStores<'_>,
        a: &Body,
        b: &Body,
    ) -> Vec<ContactManifold> {
        self.collide_rec(
            stores,
            a,
            b,
            SubShapeId::EMPTY,
            SubShapeId::EMPTY,
            0,
            0,
        )
    }

    fn collide_rec(
        &self,
        stores: ShapeStores<'_>,
        a: &Body,
        b: &Body,
        path_a: SubShapeId,
        path_b: SubShapeId,
        bits_a: u32,
        bits_b: u32,
    ) -> Vec<ContactManifold> {
        let ta = a.shape.shape_type();
        let tb = b.shape.shape_type();

        match (ta, tb) {
            (ShapeType::StaticCompound, ShapeType::StaticCompound) => {
                let (Shape::StaticCompound(ha), Shape::StaticCompound(hb)) = (a.shape, b.shape)
                else {
                    return Vec::new();
                };
                let children_a = stores.compounds.children_of(ha);
                let children_b = stores.compounds.children_of(hb);
                let bits_ca = SubShapeId::bits_for_len(children_a.len());
                let bits_cb = SubShapeId::bits_for_len(children_b.len());
                let mut out = Vec::new();
                for ca in children_a {
                    let child_a = child_body(a, ca);
                    let next_a = SubShapeId::with_parent(path_a, bits_a, ca.id);
                    for cb in children_b {
                        let child_b = child_body(b, cb);
                        let next_b = SubShapeId::with_parent(path_b, bits_b, cb.id);
                        out.extend(self.collide_rec(
                            stores, &child_a, &child_b, next_a, next_b,
                            bits_a + bits_ca, bits_b + bits_cb,
                        ));
                    }
                }
                out
            }
            (ShapeType::StaticCompound, _) => {
                let Shape::StaticCompound(h) = a.shape else {
                    return Vec::new();
                };
                let children = stores.compounds.children_of(h);
                let child_bits = SubShapeId::bits_for_len(children.len());
                let mut out = Vec::new();
                for child in children {
                    let child_a = child_body(a, child);
                    let next = SubShapeId::with_parent(path_a, bits_a, child.id);
                    out.extend(self.collide_rec(
                        stores, &child_a, b, next, path_b,
                        bits_a + child_bits, bits_b,
                    ));
                }
                out
            }
            (_, ShapeType::StaticCompound) => {
                let Shape::StaticCompound(h) = b.shape else {
                    return Vec::new();
                };
                let children = stores.compounds.children_of(h);
                let child_bits = SubShapeId::bits_for_len(children.len());
                let mut out = Vec::new();
                for child in children {
                    let child_b = child_body(b, child);
                    let next = SubShapeId::with_parent(path_b, bits_b, child.id);
                    out.extend(self.collide_rec(
                        stores, a, &child_b, path_a, next,
                        bits_a, bits_b + child_bits,
                    ));
                }
                out
            }
            (ShapeType::Mesh, _) => self.collide_mesh(
                stores, a, b, true, path_a, path_b, bits_a, bits_b,
            ),
            (ShapeType::HeightField, _) => self.collide_height_field(
                stores, a, b, true, path_a, path_b, bits_a, bits_b,
            ),
            (_, ShapeType::Mesh) => self.collide_mesh(
                stores, b, a, false, path_a, path_b, bits_a, bits_b,
            ),
            (_, ShapeType::HeightField) => self.collide_height_field(
                stores, b, a, false, path_a, path_b, bits_a, bits_b,
            ),
            _ => {
                let mut out = Vec::new();
                if let Some(mut m) = self.collide(a, b) {
                    m.sub_a = emit_sub(path_a);
                    m.sub_b = emit_sub(path_b);
                    out.push(m);
                }
                out
            }
        }
    }

    fn collide_mesh(
        &self,
        stores: ShapeStores<'_>,
        surface: &Body,
        convex: &Body,
        surface_is_a: bool,
        path_a: SubShapeId,
        path_b: SubShapeId,
        bits_a: u32,
        bits_b: u32,
    ) -> Vec<ContactManifold> {
        let Shape::Mesh(handle) = surface.shape else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for triangle in stores.meshes.triangles_of(handle) {
            let (path_surface, path_convex, bits_surface) = if surface_is_a {
                (path_a, path_b, bits_a)
            } else {
                (path_b, path_a, bits_b)
            };
            if let Some(m) = collide_triangle(
                triangle.triangle(),
                triangle.sub_id,
                surface,
                convex,
                surface_is_a,
                path_surface,
                path_convex,
                bits_surface,
            ) {
                out.push(m);
            }
        }
        out
    }

    fn collide_height_field(
        &self,
        stores: ShapeStores<'_>,
        surface: &Body,
        convex: &Body,
        surface_is_a: bool,
        path_a: SubShapeId,
        path_b: SubShapeId,
        bits_a: u32,
        bits_b: u32,
    ) -> Vec<ContactManifold> {
        let Shape::HeightField(handle) = surface.shape else {
            return Vec::new();
        };
        let (nx, nz) = handle.sample_count();
        let mut out = Vec::new();
        // triangles живут в ячейках (nx-1) x (nz-1): индекс p11 требует x+1/z+1.
        for z in 0..nz - 1 {
            for x in 0..nx - 1 {
                for triangle_index in 0..2 {
                    let (path_surface, path_convex, bits_surface) = if surface_is_a {
                        (path_a, path_b, bits_a)
                    } else {
                        (path_b, path_a, bits_b)
                    };
                    if let Some(m) = collide_triangle(
                        stores.height_fields.triangle(handle, x, z, triangle_index),
                        handle.cell_sub_id(x, z, triangle_index),
                        surface,
                        convex,
                        surface_is_a,
                        path_surface,
                        path_convex,
                        bits_surface,
                    ) {
                        out.push(m);
                    }
                }
            }
        }
        out
    }
}

/// Jolt `CollideConvexVsTriangles`:triangle-тест идёт в прямом порядке
/// (triangle = A, convex = B), а swap-обёртка расставляет ids и нормаль,
/// когда поверхность была второй стороной исходной пары.
fn collide_triangle(
    triangle: TriangleShape,
    local_sub: SubShapeId,
    surface: &Body,
    convex: &Body,
    surface_is_a: bool,
    path_surface: SubShapeId,
    path_convex: SubShapeId,
    bits_surface: u32,
) -> Option<ContactManifold> {
    // Плоскость, mesh, compound и triangle не имеют ограниченного support —
    // такие пары Jolt тоже не регистрирует.
    if !matches!(
        convex.shape,
        Shape::Box(_) | Shape::Sphere(_) | Shape::Capsule(_) | Shape::ConvexHull(_)
    ) {
        return None;
    }
    let Some(local_normal) = triangle.normal() else { return None };
    let normal = surface.rotation.rotate_vec3(local_normal);
    // Jolt `CollideConvexVsTriangles`: default `IgnoreBackFaces`. Нормаль
    // triangle смотрит в сторону выпуклого тела, если центр тела лежит на
    // положительной стороне плоскости; иначе triangle — задняя грань.
    let world_a = surface.rotation.rotate_vec3(triangle.a) + surface.position;
    if normal.dot(world_a - convex.position) > Fixed::ZERO {
        return None;
    }
    let bounds = triangle.world_bounds(surface.position, surface.rotation);
    if !bounds.intersects(&convex.world_bounds) {
        return None;
    }

    let triangle_body = triangle_body(surface, triangle);
    let mut m = convex_convex_manifold(&triangle_body, convex)?;
    let sub_triangle = SubShapeId::with_parent(path_surface, bits_surface, local_sub);
    let sub_convex = emit_sub(path_convex);
    if surface_is_a {
        m.sub_a = sub_triangle;
        m.sub_b = sub_convex;
    } else {
        m = flip_manifold(m);
        m.sub_a = sub_convex;
        m.sub_b = sub_triangle;
    }
    Some(m)
}

impl Default for CollisionDispatch {
    fn default() -> Self { Self::new() }
}

#[cfg(test)]
mod tests {
    use crate::collision_filter::CollisionGroup;
    use crate::quat::Quat;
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
                shape: SphereShape::new(Fixed::ONE).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            },
        );
        let ground = Body::new(
            BodyId::new(1, 0),
            &BodyCreationSettings {
                motion_type: MotionType::Static,
                shape: PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
                position: Vec3::zero(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                mass: Fixed::ONE,
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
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
