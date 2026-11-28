//! `MeshShape` — плоский аналог JPH MeshShape: `Copy`-хендл на неизменяемые
//! треугольники в store. Треугольники хранятся в локальных координатах формы;
//! их ID фиксируется один раз при вставке и не зависит от порядка обхода.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{SubShapeId, TriangleShape};

/// Ограничение на один mesh в store. Большое число мелких triangle-тестов
/// дешевле разбить на несколько mesh-тел, чем делать store бесконечным.
pub const MAX_MESH_TRIANGLES: usize = 4096;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MeshTriangle {
    pub a: Vec3,
    pub b: Vec3,
    pub c: Vec3,
    /// Назначается `MeshStore::add`, не задаётся вручную.
    pub sub_id: SubShapeId,
}

impl MeshTriangle {
    #[inline]
    pub const fn new(a: Vec3, b: Vec3, c: Vec3) -> Self {
        Self { a, b, c, sub_id: SubShapeId::EMPTY }
    }

    #[inline]
    pub fn triangle(&self) -> TriangleShape {
        TriangleShape::new(self.a, self.b, self.c)
    }

    #[inline]
    pub fn world_triangle(&self, position: Vec3, rotation: Quat) -> TriangleShape {
        self.triangle().transform(position, rotation)
    }

    #[inline]
    pub(crate) fn local_bounds(&self) -> AABox {
        self.triangle().local_bounds()
    }
}

impl StableHash for MeshTriangle {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.sub_id.stable_hash(h);
        self.a.stable_hash(h);
        self.b.stable_hash(h);
        self.c.stable_hash(h);
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MeshShape {
    first_triangle: u32,
    len: u32,
    local_bounds: AABox,
}

impl MeshShape {
    #[inline]
    pub fn len(self) -> usize { self.len as usize }

    #[inline]
    pub fn local_bounds(self) -> AABox { self.local_bounds }

    #[inline]
    pub fn world_bounds(self, position: Vec3, rotation: Quat) -> AABox {
        // Консервативный AABB по 8 углам локальных bounds — тот же путь, что
        // у compound и convex hull. Точный перебор вершин делается в узкой фазе.
        let mut out = AABox::big_invalid();
        let center = self.local_bounds.center();
        let half = self.local_bounds.extent() * Fixed::HALF;
        let signs = [Fixed::ONE, -Fixed::ONE];
        for sx in signs {
            for sy in signs {
                for sz in signs {
                    let corner = Vec3::new(center.x + half.x * sx, center.y + half.y * sy, center.z + half.z * sz);
                    out.expand_to_include_point(rotation.rotate_vec3(corner) + position);
                }
            }
        }
        out
    }

    /// Mesh всегда статичный; инерция не используется.
    #[inline]
    pub fn inverse_inertia(self, _mass: Fixed) -> Vec3 { Vec3::zero() }

    fn new(first_triangle: usize, len: usize, local_bounds: AABox) -> Self {
        Self { first_triangle: first_triangle as u32, len: len as u32, local_bounds }
    }
}

impl StableHash for MeshShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        (self.first_triangle as u64).stable_hash(h);
        (self.len as u64).stable_hash(h);
        self.local_bounds.stable_hash(h);
    }
}

/// append-only store треугольников. Порядок вставки фиксирует `SubShapeId`.
#[derive(Debug, Default)]
pub struct MeshStore {
    triangles: Vec<MeshTriangle>,
}

impl MeshStore {
    pub fn new() -> Self { Self::default() }

    pub fn add(&mut self, triangles: &[MeshTriangle]) -> MeshShape {
        assert!(!triangles.is_empty(), "MeshStore: mesh без треугольников");
        assert!(
            triangles.len() <= MAX_MESH_TRIANGLES,
            "MeshStore: больше {MAX_MESH_TRIANGLES} треугольников"
        );
        let first_triangle = self.triangles.len();
        let mut local_bounds = AABox::big_invalid();
        for (index, src) in triangles.iter().enumerate() {
            let mut stored = *src;
            stored.sub_id = SubShapeId::from_index(index, triangles.len());
            let bounds = stored.local_bounds();
            local_bounds.expand_to_include_point(bounds.min);
            local_bounds.expand_to_include_point(bounds.max);
            self.triangles.push(stored);
        }
        MeshShape::new(first_triangle, triangles.len(), local_bounds)
    }

    #[inline]
    pub fn triangles_of(&self, shape: MeshShape) -> &[MeshTriangle] {
        let from = shape.first_triangle as usize;
        let to = from + shape.len();
        &self.triangles[from..to]
    }

    #[inline]
    pub fn len(&self) -> usize { self.triangles.len() }

    #[inline]
    pub fn is_empty(&self) -> bool { self.triangles.is_empty() }
}
