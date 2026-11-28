//! Внутренняя выпуклая форма треугольника для узкой фазы Mesh/HeightField.
//! В Jolt 5.5.1 отдельного `TriangleShape` в этом пути нет: triangles
//! перебираются напрямую и превращаются в `CollideShapeResult`. Здесь удобно
//! представить их такой же `Copy`-формой, чтобы переиспользовать GJK/EPA.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::ConvexShape;

const DEGENERATE_EPS: Fixed = Fixed::from_raw(4);

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TriangleShape {
    pub a: Vec3,
    pub b: Vec3,
    pub c: Vec3,
}

impl TriangleShape {
    #[inline]
    pub const fn new(a: Vec3, b: Vec3, c: Vec3) -> Self {
        Self { a, b, c }
    }

    /// Локальные вершины уже заданы в координатах владельца triangle store.
    #[inline]
    pub fn local_bounds(&self) -> AABox {
        let mut out = AABox::big_invalid();
        out.expand_to_include_point(self.a);
        out.expand_to_include_point(self.b);
        out.expand_to_include_point(self.c);
        out
    }

    #[inline]
    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        let mut out = AABox::big_invalid();
        for p in [self.a, self.b, self.c] {
            out.expand_to_include_point(rotation.rotate_vec3(p) + position);
        }
        out
    }

    /// Нормаль по порядку обхода вершин; вырожденные треугольники её не дают.
    #[inline]
    pub fn normal(&self) -> Option<Vec3> {
        let n = (self.b - self.a).cross(self.c - self.a);
        if n.length_squared() <= DEGENERATE_EPS {
            None
        } else {
            Some(n.normalized())
        }
    }

    /// Перевести локальный треугольник в мировые координаты тела.
    #[inline]
    pub fn transform(&self, position: Vec3, rotation: Quat) -> Self {
        Self {
            a: rotation.rotate_vec3(self.a) + position,
            b: rotation.rotate_vec3(self.b) + position,
            c: rotation.rotate_vec3(self.c) + position,
        }
    }
}

impl ConvexShape for TriangleShape {
    #[inline]
    fn support(&self, dir: Vec3) -> Vec3 {
        let mut best = self.a;
        let mut best_dot = best.dot(dir);
        for p in [self.b, self.c] {
            let d = p.dot(dir);
            if d > best_dot {
                best_dot = d;
                best = p;
            }
        }
        best
    }
}

impl StableHash for TriangleShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.a.stable_hash(h);
        self.b.stable_hash(h);
        self.c.stable_hash(h);
    }
}
