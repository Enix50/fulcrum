//! AABox — аналог Jolt AABox. Инвариант валидности: min <= max покомпонентно.

use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AABox { pub min: Vec3, pub max: Vec3 }

impl AABox {
    /// Паттерн Jolt AABox::sBigInvalid; валидность выводится из min/max.
    /// Не менять семантику без причины — от неё зависят первые углы при построении bounds.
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

impl SaveState for AABox {
    /// min.x/y/z затем max.x/y/z — тот же порядок, что в stable_hash.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.min.save_state(recorder);
        self.max.save_state(recorder);
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        self.min.restore_state(recorder)?;
        self.max.restore_state(recorder)?;
        Ok(())
    }
}

impl StableHash for AABox {
    /// Порядок зафиксирован: min.x/y/z, затем max.x/y/z.
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.min.stable_hash(h);
        self.max.stable_hash(h);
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

    #[test]
    fn stable_hash_order_min_then_max() {
        use crate::hash::{FNV_OFFSET, fnv1a_bytes};
        let b = AABox::new(
            Vec3::new(Fixed::from_int(1), Fixed::from_int(2), Fixed::from_int(3)),
            Vec3::new(Fixed::from_int(4), Fixed::from_int(5), Fixed::from_int(6)),
        );
        let mut expected = FNV_OFFSET;
        for v in [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z] {
            expected = fnv1a_bytes(expected, &v.raw().to_le_bytes());
        }
        let mut h = FNV_OFFSET;
        b.stable_hash(&mut h);
        assert_eq!(h, expected);
    }
}
