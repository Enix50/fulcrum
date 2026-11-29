//! RayCast v1: аналитические cast для box/sphere/plane/capsule и Jolt-паттерн Collector.
//! Направление луча обязано быть единичным с допуском 4 ulp во всех профилях;
//! `distance` измеряется в метрах, а не в доле вектора направления, как в Jolt f32 API.

use crate::aabox::AABox;
use crate::body::BodyId;
use crate::collision_filter::{
    AcceptAllBodyFilter, AcceptAllBroadPhaseLayerFilter, AcceptAllObjectLayerFilter, BodyFilter,
    BroadPhaseLayerFilter, ObjectLayerFilter,
};
use crate::hash::StableHash;
use crate::physics_system::PhysicsSystem;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::shapes::{
    CapsuleShape, ConvexHullShape, HeightFieldShape, HeightFieldStore, MeshShape, MeshStore, Shape,
    ShapeStores, StaticCompoundShape, StaticCompoundStore, SubShapeId, TriangleShape,
};
use crate::vec3::Vec3;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
    pub max_distance: Fixed,
}

impl Ray {
    pub fn new(origin: Vec3, direction: Vec3, max_distance: Fixed) -> Self {
        assert!(
            (direction.length_squared() - Fixed::ONE).abs() <= Fixed::from_raw(4),
            "Ray: direction должна быть единичной с допуском 4 ulp"
        );
        assert!(max_distance >= Fixed::ZERO, "Ray: отрицательная дистанция");
        Self { origin, direction, max_distance }
    }

    /// Для внутреннего поворота уже проверенного луча: поворот может дать
    /// больше 4 ulp за счёт дрейфа normalize, но физически луч остаётся unit.
    #[inline]
    fn rotated(origin: Vec3, direction: Vec3, max_distance: Fixed) -> Self {
        Self { origin, direction, max_distance }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct RayCastHit {
    pub body: BodyId,
    /// Расстояние от origin вдоль unit-direction, в метрах.
    pub distance: Fixed,
    pub point: Vec3,
    /// Наружу формы, навстречу лучу.
    pub normal: Vec3,
    /// Под-форма составной формы; `EMPTY` для обычных тел.
    pub sub_shape_id: SubShapeId,
}

impl StableHash for RayCastHit {
    fn stable_hash(&self, h: &mut u64) {
        self.body.stable_hash(h);
        self.distance.stable_hash(h);
        self.point.stable_hash(h);
        self.normal.stable_hash(h);
        self.sub_shape_id.stable_hash(h);
    }
}

/// Как Jolt `RayCastCollector`: `false` из `add_hit` останавливает обход.
pub trait RayCastCollector {
    fn add_hit(&mut self, hit: RayCastHit) -> bool;
}

impl<F: FnMut(RayCastHit) -> bool> RayCastCollector for F {
    fn add_hit(&mut self, hit: RayCastHit) -> bool { self(hit) }
}

#[derive(Default)]
pub struct AnyHitCollector {
    pub hit: Option<RayCastHit>,
}

impl RayCastCollector for AnyHitCollector {
    fn add_hit(&mut self, hit: RayCastHit) -> bool {
        self.hit = Some(hit);
        false
    }
}

#[derive(Default)]
pub struct ClosestHitCollector {
    pub hit: Option<RayCastHit>,
}

impl RayCastCollector for ClosestHitCollector {
    fn add_hit(&mut self, hit: RayCastHit) -> bool {
        if self.hit.map_or(true, |prev| hit.distance < prev.distance) {
            self.hit = Some(hit);
        }
        true
    }
}

#[inline]
fn axis_vec(axis: usize) -> Vec3 {
    match axis {
        0 => Vec3::axis_x(),
        1 => Vec3::axis_y(),
        _ => Vec3::axis_z(),
    }
}

impl Shape {
    /// Старый вызов без mesh/heightfield store; для сцен без новых форм.
    pub fn cast_ray(
        &self,
        store: &StaticCompoundStore,
        body: BodyId,
        position: Vec3,
        rotation: Quat,
        ray: Ray,
        collector: &mut dyn RayCastCollector,
    ) -> bool {
        let meshes = MeshStore::new();
        let height_fields = HeightFieldStore::new();
        self.cast_ray_in(
            ShapeStores::new(store, &meshes, &height_fields),
            body,
            position,
            rotation,
            ray,
            collector,
        )
    }

    /// Вернуть `false`, когда collector решил остановить обход.
    pub fn cast_ray_in(
        &self,
        stores: ShapeStores<'_>,
        body: BodyId,
        position: Vec3,
        rotation: Quat,
        ray: Ray,
        collector: &mut dyn RayCastCollector,
    ) -> bool {
        match self {
            Shape::Box(s) => cast_box(s.half_extents, body, position, rotation, ray, collector),
            Shape::Sphere(s) => cast_sphere(s.radius, body, position, ray, collector),
            Shape::Plane(s) => cast_plane(*s, body, position, rotation, ray, collector),
            Shape::Capsule(s) => cast_capsule(*s, body, position, rotation, ray, collector),
            Shape::ConvexHull(s) => cast_convex_hull(*s, body, position, rotation, ray, collector),
            Shape::StaticCompound(s) => {
                cast_static_compound(stores, *s, body, position, rotation, ray, collector)
            }
            Shape::Mesh(s) => cast_mesh(stores, *s, body, position, rotation, ray, collector),
            Shape::HeightField(s) => {
                cast_height_field(stores, *s, body, position, rotation, ray, collector)
            }
            Shape::Triangle(s) => {
                cast_triangles(
                    std::iter::once((*s, SubShapeId::EMPTY)),
                    body, position, rotation, ray, collector,
                )
            }
        }
    }
}

fn cast_box(
    half: Vec3,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let inv = rotation.conjugate();
    let local_origin = inv.rotate_vec3(ray.origin - position);
    let local_dir = inv.rotate_vec3(ray.direction);
    let mut enter = Fixed::ZERO;
    let mut exit = ray.max_distance;
    let mut normal_local = Vec3::zero();
    for axis in 0..3 {
        let o = local_origin.get(axis);
        let d = local_dir.get(axis);
        let h = half.get(axis);
        if d.abs() <= Fixed::EPSILON {
            if o < -h || o > h {
                return true;
            }
            continue;
        }
        let mut t1 = (-h - o) / d;
        let mut t2 = (h - o) / d;
        let sign = if d > Fixed::ZERO { -Fixed::ONE } else { Fixed::ONE };
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        if t1 > enter {
            enter = t1;
            normal_local = axis_vec(axis) * sign;
        }
        exit = exit.min(t2);
        if enter > exit {
            return true;
        }
    }
    if exit < Fixed::ZERO || enter > ray.max_distance {
        return true;
    }
    if normal_local.length_squared() == Fixed::ZERO {
        normal_local = -local_dir; // старт внутри box: наружу против луча
    }
    collector.add_hit(RayCastHit {
        body,
        distance: enter,
        sub_shape_id: SubShapeId::EMPTY,
        point: ray.origin + ray.direction * enter,
        normal: rotation.rotate_vec3(normal_local),
    })
}

fn cast_sphere(
    radius: Fixed,
    body: BodyId,
    position: Vec3,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let oc = ray.origin - position;
    let b = oc.dot(ray.direction);
    let c = oc.length_squared() - radius * radius;
    let disc = b * b - c;
    if disc < Fixed::ZERO {
        return true;
    }
    let root = disc.sqrt();
    let mut t = -b - root;
    if t < Fixed::ZERO {
        t = -b + root; // луч стартовал внутри сферы
    }
    if t < Fixed::ZERO || t > ray.max_distance {
        return true;
    }
    let point = ray.origin + ray.direction * t;
    let normal = if radius > Fixed::ZERO { (point - position) / radius } else { -ray.direction };
    collector.add_hit(RayCastHit {
        body,
        distance: t,
        point,
        normal,
        sub_shape_id: SubShapeId::EMPTY,
    })
}

fn cast_plane(
    plane: crate::shapes::PlaneShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let (n, c) = plane.world_plane(position, rotation);
    let den = n.dot(ray.direction);
    if den.abs() <= Fixed::EPSILON {
        return true; // параллельно плоскости
    }
    let dist = ray.origin.dot(n) + c;
    let t = -dist / den;
    if t < Fixed::ZERO || t > ray.max_distance {
        return true;
    }
    let normal = if den < Fixed::ZERO { n } else { -n };
    collector.add_hit(RayCastHit {
        body,
        distance: t,
        point: ray.origin + ray.direction * t,
        normal,
        sub_shape_id: SubShapeId::EMPTY,
    })
}

/// Капсула = цилиндр вдоль локальной Y + две полусферы. Берём ближайший
/// корректный hit: цилиндр ограничен отрезком, шапки — своими полусферами.
fn cast_capsule(
    capsule: CapsuleShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let r = capsule.radius;
    if r <= Fixed::ZERO {
        return true; // вырожденный отрезок: площадь сечения нулевая
    }
    let inv = rotation.conjugate();
    let o = inv.rotate_vec3(ray.origin - position);
    let d = inv.rotate_vec3(ray.direction);
    let h = capsule.half_height;
    let mut best_t: Option<Fixed> = None;
    let mut best_normal = Vec3::zero();

    let a = d.x * d.x + d.z * d.z;
    if a > Fixed::EPSILON {
        let b = o.x * d.x + o.z * d.z;
        let c = o.x * o.x + o.z * o.z - r * r;
        let disc = b * b - a * c;
        if disc >= Fixed::ZERO {
            let t = (-b - disc.sqrt()) / a;
            let p = o + d * t;
            if t >= Fixed::ZERO && t <= ray.max_distance && p.y >= -h && p.y <= h {
                best_t = Some(t);
                best_normal = Vec3::new(p.x / r, Fixed::ZERO, p.z / r);
            }
        }
    }
    for sign in [Fixed::ONE, -Fixed::ONE] {
        let center = Vec3::new(Fixed::ZERO, h * sign, Fixed::ZERO);
        let oc = o - center;
        let b = oc.dot(d);
        let disc = b * b - (oc.length_squared() - r * r);
        if disc < Fixed::ZERO {
            continue;
        }
        let root = disc.sqrt();
        let mut t = -b - root;
        if t < Fixed::ZERO {
            t = -b + root;
        }
        if t < Fixed::ZERO || t > ray.max_distance {
            continue;
        }
        let p = o + d * t;
        if (sign > Fixed::ZERO && p.y < h) || (sign < Fixed::ZERO && p.y > -h) {
            continue;
        }
        if best_t.map_or(true, |bt| t < bt) {
            best_t = Some(t);
            best_normal = (p - center) / r;
        }
    }
    let Some(t) = best_t else { return true };
    collector.add_hit(RayCastHit {
        body,
        distance: t,
        point: ray.origin + ray.direction * t,
        normal: rotation.rotate_vec3(best_normal),
        sub_shape_id: SubShapeId::EMPTY,
    })
}

/// Выпуклая оболочка: ray/triangle по граням, собранным в конструкторе.
/// Ближайший корректный hit фиксируется по порядку граней, поэтому результат
/// детерминирован даже при нескольких копланарных тройках.
fn cast_convex_hull(
    hull: ConvexHullShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    const DET_EPS: Fixed = Fixed::from_raw(4);
    let inv = rotation.conjugate();
    let o = inv.rotate_vec3(ray.origin - position);
    let d = inv.rotate_vec3(ray.direction);
    let points = hull.points();
    let mut best_t: Option<Fixed> = None;
    let mut best_normal = Vec3::zero();

    for face in hull.faces() {
        let a = points[face.i as usize];
        let b = points[face.j as usize];
        let c = points[face.k as usize];
        let e1 = b - a;
        let e2 = c - a;
        let p = d.cross(e2);
        let det = e1.dot(p);
        if det.abs() <= DET_EPS {
            continue;
        }
        let inv_det = Fixed::ONE / det;
        let tv = o - a;
        let u = tv.dot(p) * inv_det;
        if u < Fixed::ZERO || u > Fixed::ONE {
            continue;
        }
        let q = tv.cross(e1);
        let v = d.dot(q) * inv_det;
        if v < Fixed::ZERO || u + v > Fixed::ONE {
            continue;
        }
        let t = e2.dot(q) * inv_det;
        if t < Fixed::ZERO || t > ray.max_distance {
            continue;
        }
        if best_t.map_or(true, |bt| t < bt) {
            best_t = Some(t);
            best_normal = face.normal;
        }
    }
    let Some(t) = best_t else { return true };
    collector.add_hit(RayCastHit {
        body,
        distance: t,
        point: ray.origin + ray.direction * t,
        normal: rotation.rotate_vec3(best_normal),
        sub_shape_id: SubShapeId::EMPTY,
    })
}

/// `RayCastCollector`, который дописывает ID ребёнка поверх локального ID,
/// найденного внутри child (например, треугольника mesh). Jolt кладёт биты
/// родителя младше, поэтому локальный ID сдвигается на `parent_bits`.
struct SubShapeRayCollector<'a> {
    inner: &'a mut dyn RayCastCollector,
    id: SubShapeId,
    parent_bits: u32,
}

impl RayCastCollector for SubShapeRayCollector<'_> {
    fn add_hit(&mut self, mut hit: RayCastHit) -> bool {
        let local = if hit.sub_shape_id.is_empty() {
            SubShapeId::from_raw(0)
        } else {
            hit.sub_shape_id
        };
        hit.sub_shape_id = SubShapeId::with_parent(self.id, self.parent_bits, local);
        self.inner.add_hit(hit)
    }
}

/// Вход луча в локальный AABB ребёнка. Jolt сортирует кандидатов по этой
/// величине, чтобы `AnyHit` получал ближайший child, а не первый в store.
fn ray_aabb_entry(ray: Ray, bounds: AABox) -> Option<Fixed> {
    let mut enter = Fixed::ZERO;
    let mut exit = ray.max_distance;
    for axis in 0..3 {
        let o = ray.origin.get(axis);
        let d = ray.direction.get(axis);
        let lo = bounds.min.get(axis);
        let hi = bounds.max.get(axis);
        if d.abs() <= Fixed::EPSILON {
            if o < lo || o > hi {
                return None;
            }
            continue;
        }
        let mut t1 = (lo - o) / d;
        let mut t2 = (hi - o) / d;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        enter = enter.max(t1);
        exit = exit.min(t2);
        if enter > exit {
            return None;
        }
    }
    Some(enter)
}

/// Compound не хранит детей внутри `Shape`: обход идёт по store в детермини-
/// рованном порядке. Внутренний луч переводится только для отсечения по AABB;
/// сам cast ребёнка идёт в мировых координатах через его transform.
fn cast_static_compound(
    stores: ShapeStores<'_>,
    compound: StaticCompoundShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let inv = rotation.conjugate();
    let local_ray = Ray::rotated(
        inv.rotate_vec3(ray.origin - position),
        inv.rotate_vec3(ray.direction),
        ray.max_distance,
    );
    let children = stores.compounds.children_of(compound);
    let parent_bits = SubShapeId::bits_for_len(children.len());
    let mut candidates = Vec::new();
    for (index, child) in children.iter().enumerate() {
        if let Some(entry) = ray_aabb_entry(local_ray, child.local_bounds()) {
            candidates.push((entry, child.id.raw(), index));
        }
    }
    candidates.sort_unstable();

    for (_, _, index) in candidates {
        let child = &children[index];
        let mut adapter = SubShapeRayCollector {
            inner: collector,
            id: child.id,
            parent_bits,
        };
        if !child.shape.cast_ray_in(
            stores,
            body,
            child.world_position(position, rotation),
            child.world_rotation(rotation),
            ray,
            &mut adapter,
        ) {
            return false;
        }
    }
    true
}

/// Общий ray/triangle для mesh и height field. Всё считается в локальных
/// координатах формы, backfaces отбрасываются по умолчанию Jolt; hits
/// сортируются по `(distance, sub_shape_id)`, чтобы `AnyHitCollector` получал
/// ближайший triangle детерминированно.
fn cast_triangles<I>(
    triangles: I,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool
where
    I: Iterator<Item = (TriangleShape, SubShapeId)>,
{
    const DET_EPS: Fixed = Fixed::from_raw(4);
    let inv = rotation.conjugate();
    let local_origin = inv.rotate_vec3(ray.origin - position);
    let local_dir = inv.rotate_vec3(ray.direction);
    let local_ray = Ray::rotated(local_origin, local_dir, ray.max_distance);
    let mut hits = Vec::new();

    for (triangle, sub_id) in triangles {
        let Some(normal) = triangle.normal() else { continue };
        // Jolt `RayCastSettings` по умолчанию игнорирует backfaces triangle.
        if normal.dot(local_dir) >= Fixed::ZERO {
            continue;
        }
        if ray_aabb_entry(local_ray, triangle.local_bounds()).is_none() {
            continue;
        }
        let e1 = triangle.b - triangle.a;
        let e2 = triangle.c - triangle.a;
        let p = local_dir.cross(e2);
        let det = e1.dot(p);
        if det.abs() <= DET_EPS {
            continue;
        }
        let inv_det = Fixed::ONE / det;
        let tv = local_origin - triangle.a;
        let u = tv.dot(p) * inv_det;
        if u < Fixed::ZERO || u > Fixed::ONE {
            continue;
        }
        let q = tv.cross(e1);
        let v = local_dir.dot(q) * inv_det;
        if v < Fixed::ZERO || u + v > Fixed::ONE {
            continue;
        }
        let t = e2.dot(q) * inv_det;
        if t < Fixed::ZERO || t > ray.max_distance {
            continue;
        }
        hits.push((
            t,
            sub_id.raw(),
            RayCastHit {
                body,
                distance: t,
                point: ray.origin + ray.direction * t,
                normal: rotation.rotate_vec3(normal),
                sub_shape_id: sub_id,
            },
        ));
    }
    hits.sort_unstable_by_key(|&(t, id, _)| (t, id));
    for (_, _, hit) in hits {
        if !collector.add_hit(hit) {
            return false;
        }
    }
    true
}

fn cast_mesh(
    stores: ShapeStores<'_>,
    mesh: MeshShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let triangles = stores.meshes.triangles_of(mesh).iter()
        .map(|triangle| (triangle.triangle(), triangle.sub_id));
    cast_triangles(triangles, body, position, rotation, ray, collector)
}

fn cast_height_field(
    stores: ShapeStores<'_>,
    field: HeightFieldShape,
    body: BodyId,
    position: Vec3,
    rotation: Quat,
    ray: Ray,
    collector: &mut dyn RayCastCollector,
) -> bool {
    let (nx, nz) = field.sample_count();
    let triangles = (0..nz - 1).flat_map(move |z| {
        (0..nx - 1).flat_map(move |x| {
            (0..2).map(move |triangle| {
                (
                    stores.height_fields.triangle(field, x, z, triangle),
                    field.cell_sub_id(x, z, triangle),
                )
            })
        })
    });
    cast_triangles(triangles, body, position, rotation, ray, collector)
}

/// Внутренний collector: собирает все hit'ы до сортировки, чтобы `AnyHit`
/// гарантированно получил ближайший, а не первый по порядку слотов.
struct VecRayCollector<'a> {
    hits: &'a mut Vec<RayCastHit>,
}

impl RayCastCollector for VecRayCollector<'_> {
    #[inline]
    fn add_hit(&mut self, hit: RayCastHit) -> bool {
        self.hits.push(hit);
        true
    }
}

impl PhysicsSystem {
    /// Обход кандидатов broad phase с query-фильтрами по умолчанию.
    pub fn cast_ray(&self, ray: Ray, collector: &mut impl RayCastCollector) -> bool {
        self.cast_ray_filtered(
            ray,
            &AcceptAllObjectLayerFilter,
            &AcceptAllBroadPhaseLayerFilter,
            &AcceptAllBodyFilter,
            collector,
        )
    }

    /// Jolt-style `NarrowPhaseQuery::RayCast`: AABB-отсечение через broad phase,
    /// фильтры уровня тела, затем детерминированный порядок hit'ов
    /// `(distance, BodyId, sub_shape_id)`. collector по-прежнему может
    /// остановить обход, но уже на отсортированном потоке.
    pub fn cast_ray_filtered(
        &self,
        ray: Ray,
        object_filter: &dyn ObjectLayerFilter,
        bp_filter: &dyn BroadPhaseLayerFilter,
        body_filter: &dyn BodyFilter,
        collector: &mut impl RayCastCollector,
    ) -> bool {
        let refs: Vec<_> = self.bodies.iter().collect();
        let end = ray.origin + ray.direction * ray.max_distance;
        let swept = AABox::new(ray.origin.min(end), ray.origin.max(end));
        let mut ids = Vec::new();
        self.broad_phase.intersect_aabb_filtered(
            &swept, &refs, &mut ids, bp_filter, object_filter, body_filter,
        );

        let stores = ShapeStores::new(&self.compounds, &self.meshes, &self.height_fields);
        let mut hits = Vec::new();
        {
            let mut sink = VecRayCollector { hits: &mut hits };
            for id in ids {
                let body = self.bodies.get(id);
                if ray_aabb_entry(ray, body.world_bounds).is_none() {
                    continue;
                }
                if !body.shape.cast_ray_in(stores, body.id, body.position, body.rotation, ray, &mut sink) {
                    break;
                }
            }
        }
        hits.sort_by_key(|hit| (
            hit.distance.raw(),
            hit.body.index(),
            hit.body.raw(),
            hit.sub_shape_id.raw(),
        ));
        for hit in hits {
            if !collector.add_hit(hit) {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::{BoxShape, PlaneShape, ShapeType, SphereShape};

    fn cube_hull() -> ConvexHullShape {
        let one = Fixed::ONE;
        ConvexHullShape::new(&[
            Vec3::new(-one, -one, -one), Vec3::new(one, -one, -one),
            Vec3::new(one, one, -one), Vec3::new(-one, one, -one),
            Vec3::new(-one, -one, one), Vec3::new(one, -one, one),
            Vec3::new(one, one, one), Vec3::new(-one, one, one),
        ])
    }

    #[test]
    fn box_front_face_is_hit() {
        let mut c = ClosestHitCollector::default();
        let s = BoxShape::new(Vec3::splat(Fixed::ONE));
        let r = Ray::new(
            Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(5)),
            -Vec3::axis_z(),
            Fixed::from_int(10),
        );
        assert!(Shape::Box(s).shape_type() == ShapeType::Box);
        Shape::Box(s).cast_ray(&StaticCompoundStore::new(), BodyId::INVALID, Vec3::zero(), Quat::identity(), r, &mut c);
        let hit = c.hit.unwrap();
        assert_eq!(hit.distance, Fixed::from_int(4));
        assert_eq!(hit.point, Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::ONE));
        assert_eq!(hit.normal, Vec3::axis_z());
    }

    #[test]
    fn sphere_and_plane_hit_normal_faces_ray() {
        let mut c = ClosestHitCollector::default();
        let sphere = SphereShape::new(Fixed::ONE);
        let r = Ray::new(
            Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(5)),
            -Vec3::axis_z(),
            Fixed::from_int(10),
        );
        Shape::Sphere(sphere).cast_ray(&StaticCompoundStore::new(), BodyId::INVALID, Vec3::zero(), Quat::identity(), r, &mut c);
        let h = c.hit.unwrap();
        assert_eq!(h.distance, Fixed::from_int(4));
        assert_eq!(h.normal, Vec3::axis_z());

        let mut any = AnyHitCollector::default();
        let ground = PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100));
        let down = Ray::new(Vec3::new(Fixed::ZERO, Fixed::from_int(3), Fixed::ZERO), -Vec3::axis_y(), Fixed::from_int(10));
        Shape::Plane(ground).cast_ray(&StaticCompoundStore::new(), BodyId::INVALID, Vec3::zero(), Quat::identity(), down, &mut any);
        let h = any.hit.unwrap();
        assert_eq!(h.distance, Fixed::from_int(3));
        assert_eq!(h.normal, Vec3::axis_y());
    }

    #[test]
    fn convex_hull_front_face_is_hit() {
        let mut c = ClosestHitCollector::default();
        let r = Ray::new(
            Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(5)),
            -Vec3::axis_z(),
            Fixed::from_int(10),
        );
        Shape::ConvexHull(cube_hull()).cast_ray(
            &StaticCompoundStore::new(),
            BodyId::INVALID,
            Vec3::zero(),
            Quat::identity(),
            r,
            &mut c,
        );
        let hit = c.hit.unwrap();
        assert_eq!(hit.distance, Fixed::from_int(4));
        assert_eq!(hit.normal, Vec3::axis_z());
    }
}
