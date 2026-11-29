//! ConvexHullShape — аналог JPH ConvexHullShape: выпуклая оболочка точек.
//!
//! Support — максимум `dot(dir, p)` по точкам, поэтому GJK/EPA из Фазы 4
//! съедает форму без нового collide-кода. Грани собираются детерминированным
//! перебором троек: для облака до 24 точек это дешевле и надёжнее, чем
//! инкрементальный QuickHull в fixed-point. Грани нужны только ray cast'у.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{BoxShape, ConvexShape};

/// Ограничения представления: форма остаётся `Copy`, как и остальныеShape.
pub const MAX_HULL_POINTS: usize = 24;
pub const MAX_HULL_FACES: usize = 64;

/// Порог для вырождения грани и проверки «все точки с одной стороны», в ulp.
const PLANE_EPS: Fixed = Fixed::from_raw(16);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HullFace {
    pub i: u8,
    pub j: u8,
    pub k: u8,
    /// Нормаль наружу, единичная.
    pub normal: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConvexHullShape {
    points: [Vec3; MAX_HULL_POINTS],
    len: usize,
    faces: [HullFace; MAX_HULL_FACES],
    face_len: usize,
}

fn build_faces(points: &[Vec3]) -> ([HullFace; MAX_HULL_FACES], usize) {
    let mut faces = std::array::from_fn(|_| HullFace {
        i: 0,
        j: 0,
        k: 0,
        normal: Vec3::zero(),
    });
    if points.len() < 3 {
        return (faces, 0);
    }

    let mut centroid = Vec3::zero();
    for p in points {
        centroid = centroid + *p;
    }
    centroid = centroid / Fixed::from_int(points.len() as i64);

    let mut count = 0;
    for i in 0..points.len() {
        for j in (i + 1)..points.len() {
            for k in (j + 1)..points.len() {
                let n = (points[j] - points[i]).cross(points[k] - points[i]);
                if n.length_squared() <= PLANE_EPS {
                    continue;
                }
                let mut n = n.normalized();
                let mut d = n.dot(points[i]);
                // Ориентируем так, чтобы центр облака был в отрицательной
                // полуплоскости (n·p <= d); тогда n смотрит наружу.
                if n.dot(centroid) > d {
                    n = -n;
                    d = -d;
                }
                if points.iter().enumerate().any(|(m, p)| {
                    m != i && m != j && m != k && n.dot(*p) > d + PLANE_EPS
                }) {
                    continue;
                }
                if count == MAX_HULL_FACES {
                    break;
                }
                faces[count] = HullFace {
                    i: i as u8,
                    j: j as u8,
                    k: k as u8,
                    normal: n,
                };
                count += 1;
            }
        }
    }
    (faces, count)
}

impl ConvexHullShape {
    pub fn new(points: &[Vec3]) -> Self {
        assert!(
            !points.is_empty() && points.len() <= MAX_HULL_POINTS,
            "ConvexHullShape: нужно 1..={MAX_HULL_POINTS} точек"
        );
        let mut arr = [Vec3::zero(); MAX_HULL_POINTS];
        for (dst, src) in arr.iter_mut().zip(points.iter()) {
            *dst = *src;
        }
        let (faces, face_len) = build_faces(&arr[..points.len()]);
        Self { points: arr, len: points.len(), faces, face_len }
    }

    #[inline]
    pub fn points(&self) -> &[Vec3] {
        &self.points[..self.len]
    }

    #[inline]
    pub fn faces(&self) -> &[HullFace] {
        &self.faces[..self.face_len]
    }

    #[inline]
    pub fn local_bounds(&self) -> AABox {
        let mut out = AABox::big_invalid();
        for p in self.points() {
            out.expand_to_include_point(*p);
        }
        out
    }

    pub fn world_bounds(&self, position: Vec3, rotation: Quat) -> AABox {
        let mut out = AABox::big_invalid();
        for p in self.points() {
            out.expand_to_include_point(rotation.rotate_vec3(*p) + position);
        }
        out
    }

    /// Пока аппроксимация по локальному AABB (как у box). Точные массовые
    /// свойства выпуклой оболочки — отдельная работа; она меняет физику и
    /// поэтому перепечатывает physics-golden по политике в docs/PLAN.md.
    pub fn inverse_inertia(&self, mass: Fixed) -> Vec3 {
        let half = self.local_bounds().extent() * Fixed::HALF;
        BoxShape::new(half).inverse_inertia(mass)
    }
}

impl ConvexShape for ConvexHullShape {
    /// Jolt `ConvexHullShape::GetSupport`: максимум по точкам. При равенстве
    /// остаётся первая точка в порядке построения — детерминизм без сортировки.
    #[inline]
    fn support(&self, dir: Vec3) -> Vec3 {
        let mut best = self.points[0];
        let mut best_dot = best.dot(dir);
        for &p in &self.points[1..self.len] {
            let d = p.dot(dir);
            if d > best_dot {
                best_dot = d;
                best = p;
            }
        }
        best
    }
}

impl StableHash for ConvexHullShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        (self.len as u64).stable_hash(h);
        for p in self.points() {
            p.stable_hash(h);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn octahedron() -> ConvexHullShape {
        ConvexHullShape::new(&[
            Vec3::axis_x(),
            -Vec3::axis_x(),
            Vec3::axis_y(),
            -Vec3::axis_y(),
            Vec3::axis_z(),
            -Vec3::axis_z(),
        ])
    }

    #[test]
    fn support_is_farthest_point() {
        let hull = octahedron();
        assert_eq!(hull.support(Vec3::axis_x()), Vec3::axis_x());
        assert_eq!(hull.support(-Vec3::axis_z()), -Vec3::axis_z());
        // Нулевое направление: первая точка, без NaN и без паники.
        assert_eq!(hull.support(Vec3::zero()), Vec3::axis_x());
    }

    #[test]
    fn bounds_cover_rotated_points() {
        let hull = ConvexHullShape::new(&[
            Vec3::new(Fixed::from_int(2), Fixed::ZERO, Fixed::ZERO),
            Vec3::new(Fixed::from_int(-2), Fixed::ZERO, Fixed::ZERO),
            Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO),
            Vec3::new(Fixed::ZERO, Fixed::from_int(-1), Fixed::ZERO),
        ]);
        let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(core::f64::consts::FRAC_PI_2));
        let b = hull.world_bounds(Vec3::zero(), q);
        assert!((b.max.x.to_f64() - 1.0).abs() < 1e-3, "max.x = {}", b.max.x.to_f64());
        assert!((b.max.y.to_f64() - 2.0).abs() < 1e-3, "max.y = {}", b.max.y.to_f64());
    }

    #[test]
    fn cube_faces_are_built() {
        let one = Fixed::ONE;
        let pts = [
            Vec3::new(-one, -one, -one), Vec3::new(one, -one, -one),
            Vec3::new(one, one, -one), Vec3::new(-one, one, -one),
            Vec3::new(-one, -one, one), Vec3::new(one, -one, one),
            Vec3::new(one, one, one), Vec3::new(-one, one, one),
        ];
        let hull = ConvexHullShape::new(&pts);
        // Четыре тройки на каждую грань куба: 24.
        assert_eq!(hull.faces().len(), 24);
        assert!(hull.faces().iter().all(|f| f.normal.length_squared().to_f64() > 0.99));
    }
}
