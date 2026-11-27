//! ConvexShape — аналог JPH ConvexShape/GetSupport (Фаза 4).
//! Support-функция возвращает локальную точку формы, максимизирующую
//! `dot(dir, p)`. Для нулевого направления поведение фиксировано каждой
//! реализацией — GJK не должен получать NaN или паниковать.

use crate::prim::Fixed;
use crate::vec3::Vec3;

pub trait ConvexShape {
    fn support(&self, dir: Vec3) -> Vec3;
}

/// Jolt `len > 0 ? dir * (radius / len) : 0`: для шара и капсулы радиус
/// «распределяется» по направлению, при нуле — детерминированный ноль.
#[inline]
pub(crate) fn radial_support(dir: Vec3, radius: Fixed) -> Vec3 {
    let len = dir.length();
    if len > Fixed::EPSILON {
        dir * (radius / len)
    } else {
        Vec3::zero()
    }
}
