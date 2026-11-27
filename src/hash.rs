//! Платформенно независимый хеш состояния — основа хеш-цепочек детерминизма.
//! FNV-1a по little-endian байтам; константы и контрольные векторы фиксируют
//! реализацию (guard: golden-тесты + CI на нескольких платформах).

use crate::prim::{Q32, Q64};

pub const FNV_OFFSET: u64 = 14695981039346656037;
pub const FNV_PRIME: u64 = 1099511628211;

#[inline]
pub fn fnv1a_bytes(mut h: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(FNV_PRIME);
    }
    h
}

/// Всё, что участвует в хеш-цепочке шага симуляции.
pub trait StableHash {
    fn stable_hash(&self, h: &mut u64);
}

impl StableHash for i64 {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.to_le_bytes());
    }
}

impl StableHash for u64 {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.to_le_bytes());
    }
}

impl StableHash for u32 {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.to_le_bytes());
    }
}

impl StableHash for u16 {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.to_le_bytes());
    }
}

impl StableHash for u8 {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &[*self]);
    }
}

impl StableHash for bool {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &[*self as u8]);
    }
}

impl<const F: u8> StableHash for Q64<F> {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.raw().to_le_bytes());
    }
}

impl<const F: u8> StableHash for Q32<F> {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        *h = fnv1a_bytes(*h, &self.raw().to_le_bytes());
    }
}

// StableHash для Vec3/Quat/Mat44/AABox — рядом с типами (порядок полей комментарием).
// TODO(phase1): StableHash для BodyId/Body; TODO(phase2): для ContactManifold.

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fnv_reference_vectors() {
        // Все три значения вычислены референсной реализацией, не по памяти.
        assert_eq!(fnv1a_bytes(FNV_OFFSET, b""), 14695981039346656037);
        assert_eq!(fnv1a_bytes(FNV_OFFSET, b"a"), 12638187200555641996);
        assert_eq!(fnv1a_bytes(FNV_OFFSET, b"foobar"), 9625390261332436968);
    }
}
