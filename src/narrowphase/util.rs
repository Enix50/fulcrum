//! Общие мелочи pairwise-функций: вытаскивание параметров формы из Body и
//! симметризация многообразия для dispatch-таблицы. Никакой геометрии box-box
//! сюда не переносится — sphere даёт одну точку и остаётся частным случаем.

use crate::body::Body;
use crate::narrowphase::manifold::ContactManifold;
use crate::prim::Fixed;
use crate::shapes::{PlaneShape, Shape};
use crate::vec3::Vec3;

#[inline]
pub fn sphere_radius(body: &Body) -> Option<Fixed> {
    match body.shape {
        Shape::Sphere(s) => Some(s.radius),
        _ => None,
    }
}

#[inline]
pub fn box_half(body: &Body) -> Vec3 {
    match body.shape {
        Shape::Box(s) => s.half_extents,
        other => {
            debug_assert!(false, "box_half: ожидался Box, получен {:?}", other.shape_type());
            body.local_bounds.extent() * Fixed::HALF
        }
    }
}

#[inline]
pub fn plane_shape(body: &Body) -> Option<PlaneShape> {
    match body.shape {
        Shape::Plane(s) => Some(s),
        _ => None,
    }
}

/// Swap-обёртка Jolt: та же геометрия, но ids и нормаль от другого тела.
/// Импульсы в точках не переносятся — ключ кэша привязан к упорядоченной паре.
#[inline]
pub fn flip_manifold(m: ContactManifold) -> ContactManifold {
    ContactManifold {
        a: m.b,
        b: m.a,
        normal: -m.normal,
        sub_a: m.sub_b,
        sub_b: m.sub_a,
        points: m.points,
    }
}
