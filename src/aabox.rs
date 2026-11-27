//! AABox — аналог Jolt AABox. Инвариант валидности: min <= max покомпонентно.

use crate::prim::Fixed;
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AABox { pub min: Vec3, pub max: Vec3 }

impl AABox {
    /// Паттерн Jolt AABox::sBigInvalid. TODO(phase1): Jolt хранит флаг
    /// валидности отдельно — не менять семантику без причины.
    #[inline]
    pub fn big_invalid() -> Self {
        Self { min: Vec3::splat(Fixed::MAX), max: Vec3::splat(-Fixed::MAX) }
    }

    #[inline]
    pub const fn zero() -> Self { Self { min: Vec3::zero(), max: Vec3::zero() } }
    #[inline]
    pub const fn new(min: Vec3, max: Vec3) -> Self { Self { min, max } }
    #[inline]
    pub fn from_center_half_extent(center: Vec3, half_extent: Vec3) -> Self {
        Self { min: center - half_extent, max: center + half_extent }
    }

    #[inline]
    pub fn is_valid(&self) -> bool {
        self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z
    }

    #[inline]
    pub fn expand_to_include_point(&mut self, p: Vec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    /// Расширение в обе стороны (slop и speculative margins — в fixed!).
    #[inline]
    pub fn expanded(&self, v: Vec3) -> Self {
        Self { min: self.min - v, max: self.max + v }
    }

    #[inline]
    pub fn translated(&self, delta: Vec3) -> Self {
        Self { min: self.min + delta, max: self.max + delta }
    }

    #[inline]
    pub fn center(&self) -> Vec3 { (self.min + self.max) * Fixed::HALF }
    #[inline]
    pub fn extent(&self) -> Vec3 { self.max - self.min }

    /// Строгое пересечение по всем трём осям (семантика Jolt).
    #[inline]
    pub fn intersects(&self, o: &Self) -> bool {
        self.min.x <= o.max.x && o.min.x <= self.max.x
            && self.min.y <= o.max.y && o.min.y <= self.max.y
            && self.min.z <= o.max.z && o.min.z <= self.max.z
    }

    #[inline]
    pub fn contains_point(&self, p: Vec3) -> bool {
        p.x >= self.min.x && p.x <= self.max.x
            && p.y >= self.min.y && p.y <= self.max.y
            && p.z >= self.min.z && p.z <= self.max.z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intersects_and_expand() {
        let a = AABox::from_center_half_extent(Vec3::zero(), Vec3::splat(Fixed::ONE));
        let b = AABox::from_center_half_extent(
            Vec3::new(Fixed::from_f64(1.5), Fixed::ZERO, Fixed::ZERO),
            Vec3::splat(Fixed::ONE),
        );
        assert!(a.intersects(&b));
        let c = b.translated(Vec3::new(Fixed::from_int(5), Fixed::ZERO, Fixed::ZERO));
        assert!(!a.intersects(&c));
        assert!(!AABox::big_invalid().is_valid());
        assert!(AABox::zero().is_valid());
    }
}
