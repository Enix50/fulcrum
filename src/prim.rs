//! prim — числовой фундамент: fixed-point на const-generics.
//!
//! Q64<FRAC> — 64-битный (Q48.16 для мировых координат),
//! Q32<FRAC> — 32-битный (Q16.16 для будущих SIMD-петель солвера, Фаза 8).
//! Один тип на все форматы — смешанная точность явна в типе.
//!
//! Три семейства арифметики (явный выбор в месте использования):
//!   - точная (Add/Sub/Mul/Div): паника в debug, счётчик + wrap в release;
//!   - wrapping_*: только хеши/SIMD-код, где переполнение невозможно по построению;
//!   - saturating_*: интеграция позиций — против «телепортации» тел при багах.
//!
//! Умножение 64x64->128 и 32x32->64 через i128/i64: точность без компромиссов.

use crate::trig;
use core::fmt;
use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};
use core::sync::atomic::{AtomicU64, Ordering};

/// Счётчик переполнений (release). CI: тест падает при ненулевом.
/// TODO(phase8): вывести в soak-раннер как метрику здоровья сцен.
static OVERFLOW_COUNT: AtomicU64 = AtomicU64::new(0);

#[inline]
fn count_overflow() {
    OVERFLOW_COUNT.fetch_add(1, Ordering::Relaxed);
}

pub fn overflow_count() -> u64 {
    OVERFLOW_COUNT.load(Ordering::Relaxed)
}

pub fn reset_overflow_count() {
    OVERFLOW_COUNT.store(0, Ordering::Relaxed);
}

// ============================================================================
//  Q64
// ============================================================================

/// 64-битный fixed-point. Требование: FRAC_BITS < 64.
#[repr(transparent)]
#[derive(Copy, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Q64<const FRAC_BITS: u8>(i64);

/// Боевой формат всех величин движка (путь fixed3d: один формат на всё).
pub type Fixed = Q64<16>;

impl<const FRAC_BITS: u8> Q64<FRAC_BITS> {
    pub const ZERO: Self = Self(0);
    pub const ONE: Self = Self(1i64 << FRAC_BITS);
    pub const HALF: Self = Self((1i64 << FRAC_BITS) / 2);
    /// 1 ulp — все пороги сходимости в кратных EPSILON, не float-epsilon.
    /// TODO(phase4): унифицировать пороги narrow phase через EPSILON.
    pub const EPSILON: Self = Self(1);
    pub const MAX: Self = Self((i64::MAX >> FRAC_BITS) << FRAC_BITS);

    /// Из сырых битов — только хеши/сериализация/тесты.
    #[inline]
    pub const fn from_raw(raw: i64) -> Self {
        Self(raw)
    }

    /// Сырые биты.
    #[inline]
    pub const fn raw(self) -> i64 {
        self.0
    }

    /// Из целого (as-квантование при выходе за диапазон).
    #[inline]
    pub const fn from_int(x: i64) -> Self {
        Self(x << FRAC_BITS)
    }

    /// Целая часть: арифметический сдвиг = floor для отрицательных.
    #[inline]
    pub const fn to_int(self) -> i64 {
        self.0 >> FRAC_BITS
    }

    /// Округление к ближайшему (несмещённое; truncation давал бы bias к нулю).
    /// Только для констант/тестов/дебага — боевые пути живут без f64.
    #[inline]
    pub fn from_f64(x: f64) -> Self {
        debug_assert!(x.is_finite(), "Q64::from_f64: NaN/Inf не существуют в формате");
        Self((x * (1i64 << FRAC_BITS) as f64).round() as i64)
    }

    /// Только для отладки/тестов.
    #[inline]
    pub const fn to_f64(self) -> f64 {
        self.0 as f64 / (1i64 << FRAC_BITS) as f64
    }

    #[inline]
    pub const fn abs(self) -> Self {
        Self(self.0.wrapping_abs())
    }

    #[inline]
    pub const fn min(self, rhs: Self) -> Self {
        Self(if self.0 < rhs.0 { self.0 } else { rhs.0 })
    }

    #[inline]
    pub const fn max(self, rhs: Self) -> Self {
        Self(if self.0 > rhs.0 { self.0 } else { rhs.0 })
    }

    #[inline]
    pub const fn clamp(self, min: Self, max: Self) -> Self {
        let val = if self.0 < min.0 { min.0 } else { self.0 };
        Self(if val > max.0 { max.0 } else { val })
    }

    // --- wrapping: только где переполнение невозможно по построению ---

    #[inline]
    pub const fn wrapping_add(self, rhs: Self) -> Self {
        Self(self.0.wrapping_add(rhs.0))
    }

    #[inline]
    pub const fn wrapping_sub(self, rhs: Self) -> Self {
        Self(self.0.wrapping_sub(rhs.0))
    }

    #[inline]
    pub const fn wrapping_neg(self) -> Self {
        // i64::MIN недостижим: |MAX| << i64::MAX. Порядок Q-формата.
        Self(self.0.wrapping_neg())
    }

    // --- saturating: осознанный выбор в месте использования ---

    #[inline]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    #[inline]
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    #[inline]
    pub const fn saturating_mul(self, rhs: Self) -> Self {
        let wide = (self.0 as i128) * (rhs.0 as i128);
        let result = wide >> FRAC_BITS;
        let sat = if result > i64::MAX as i128 {
            i64::MAX
        } else if result < i64::MIN as i128 {
            i64::MIN
        } else {
            result as i64
        };
        Self(sat)
    }

    // --- точная арифметика: паника debug / счётчик+wrap release ---

    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        let wide = (self.0 as i128) * (rhs.0 as i128);
        let result = wide >> FRAC_BITS;
        if cfg!(debug_assertions) {
            assert!(result >= i64::MIN as i128 && result <= i64::MAX as i128,
                "Q64: переполнение умножения");
        } else if result < i64::MIN as i128 || result > i64::MAX as i128 {
            count_overflow();
        }
        Self(result as i64)
    }

    #[inline]
    pub fn div(self, rhs: Self) -> Self {
        assert!(rhs.0 != 0, "Q64: деление на ноль — явный фейл вместо Inf");
        let wide = (self.0 as i128) << FRAC_BITS;
        let result = wide / (rhs.0 as i128);
        if cfg!(debug_assertions) {
            assert!(result >= i64::MIN as i128 && result <= i64::MAX as i128,
                "Q64: переполнение деления");
        } else if result < i64::MIN as i128 || result > i64::MAX as i128 {
            count_overflow();
        }
        Self(result as i64)
    }

    // --- специальные функции ---

    /// sqrt: целочисленный Ньютон в u128 (i64-промежуток переполнил бы:
    /// self.0 << FRAC_BITS вылетает за i64 почти на всём диапазоне Q48.16).
    /// 12 итераций от оценки по bit-length + коррекция => точный floor,
    /// бит-в-бит на всех платформах (guard: golden-тест).
    #[inline]
    pub fn sqrt(self) -> Self {
        assert!(self.0 >= 0, "Q64: sqrt(отрицательного) — явный фейл вместо NaN");
        if self.0 == 0 {
            return Self::ZERO;
        }
        let n = (self.0 as u128) << FRAC_BITS;
        let bits = 128 - n.leading_zeros();
        let mut x = 1u128 << ((bits + 1) / 2);
        for _ in 0..12 {
            x = (x + n / x) >> 1;
        }
        while x * x > n {
            x -= 1;
        }
        Self(x as i64)
    }

    /// a*self + b без двойного округления (i128-промежуток, округление один раз).
    /// TODO(phase8): основа горячих петель солвера.
    #[inline]
    pub fn mul_add(self, a: Self, b: Self) -> Self {
        let wide = ((a.0 as i128 * self.0 as i128) >> FRAC_BITS) + b.0 as i128;
        if cfg!(debug_assertions) {
            assert!(wide >= i64::MIN as i128 && wide <= i64::MAX as i128,
                "Q64: переполнение в mul_add");
        } else if wide < i64::MIN as i128 || wide > i64::MAX as i128 {
            count_overflow();
        }
        Self(wide as i64)
    }

    /// sin/cos: LUT живёт в Q48.16 — конверсия туда-обратно. Политика зафиксирована:
    /// одна таблица на все форматы, сужение к FRAC < 16 имеет точность LUT.
    /// Новые LUT под другие форматы не планируются.
    #[inline]
    pub fn sin(self) -> Self {
        let x16 = self.to_fraction::<16>();
        Q64::<16>::from_raw(trig::sin_raw(x16.0)).to_fraction::<FRAC_BITS>()
    }

    #[inline]
    pub fn cos(self) -> Self {
        let x16 = self.to_fraction::<16>();
        Q64::<16>::from_raw(trig::cos_raw(x16.0)).to_fraction::<FRAC_BITS>()
    }

    // --- конверсия форматов ---

    /// Между дробностями. Сужение — арифметический сдвиг (floor), документировано.
    #[inline]
    pub const fn to_fraction<const DST: u8>(self) -> Q64<DST> {
        if DST > FRAC_BITS {
            Q64(self.0 << (DST - FRAC_BITS))
        } else if DST < FRAC_BITS {
            Q64(self.0 >> (FRAC_BITS - DST))
        } else {
            Q64(self.0)
        }
    }

    /// Безопасное сужение до Q32: None вместо тихой порчи мировых координат.
    #[inline]
    pub const fn checked_to_q32<const DST: u8>(self) -> Option<Q32<DST>> {
        let shifted = if DST > FRAC_BITS {
            self.0 << (DST - FRAC_BITS)
        } else if DST < FRAC_BITS {
            self.0 >> (FRAC_BITS - DST)
        } else {
            self.0
        };
        if shifted > i32::MAX as i64 || shifted < i32::MIN as i64 {
            None
        } else {
            Some(Q32(shifted as i32))
        }
    }
}

impl<const FRAC_BITS: u8> fmt::Debug for Q64<FRAC_BITS> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // ~-значение — только для человека; биты решают (детерминизм).
        write!(f, "Q{}.{}({} ~ {:.6})", 64 - FRAC_BITS as u32, FRAC_BITS, self.0, self.to_f64())
    }
}

// Точная арифметика — ДЕФОЛТ. wrapping/saturating — осознанный выбор по имени.
impl<const F: u8> Add for Q64<F> {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        if cfg!(debug_assertions) {
            Self(self.0.checked_add(rhs.0).expect("Q64: переполнение сложения"))
        } else {
            let (v, ovf) = self.0.overflowing_add(rhs.0);
            if ovf { count_overflow(); }
            Self(v)
        }
    }
}
impl<const F: u8> Sub for Q64<F> {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        if cfg!(debug_assertions) {
            Self(self.0.checked_sub(rhs.0).expect("Q64: переполнение вычитания"))
        } else {
            let (v, ovf) = self.0.overflowing_sub(rhs.0);
            if ovf { count_overflow(); }
            Self(v)
        }
    }
}
impl<const F: u8> Mul for Q64<F> {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self { Self::mul(self, rhs) }
}
impl<const F: u8> Div for Q64<F> {
    type Output = Self;
    #[inline]
    fn div(self, rhs: Self) -> Self { Self::div(self, rhs) }
}
impl<const F: u8> Neg for Q64<F> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self { self.wrapping_neg() }
}
impl<const F: u8> AddAssign for Q64<F> {
    #[inline]
    fn add_assign(&mut self, rhs: Self) { *self = *self + rhs; }
}
impl<const F: u8> SubAssign for Q64<F> {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) { *self = *self - rhs; }
}
impl<const F: u8> MulAssign for Q64<F> {
    #[inline]
    fn mul_assign(&mut self, rhs: Self) { *self = Self::mul(*self, rhs); }
}
impl<const F: u8> DivAssign for Q64<F> {
    #[inline]
    fn div_assign(&mut self, rhs: Self) { *self = Self::div(*self, rhs); }
}

// ============================================================================
//  Q32 — 32-битный fixed-point (Q16.16 — будущие SIMD-петли солвера, Фаза 8)
// ============================================================================

/// 32-битный fixed-point. Требование: FRAC_BITS < 32.
#[repr(transparent)]
#[derive(Copy, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Q32<const FRAC_BITS: u8>(i32);

impl<const FRAC_BITS: u8> Q32<FRAC_BITS> {
    pub const ZERO: Self = Self(0);
    pub const ONE: Self = Self(1i32 << FRAC_BITS);
    pub const HALF: Self = Self((1i32 << FRAC_BITS) / 2);
    pub const EPSILON: Self = Self(1);
    pub const MAX: Self = Self((i32::MAX >> FRAC_BITS) << FRAC_BITS);

    #[inline]
    pub const fn from_raw(raw: i32) -> Self { Self(raw) }
    #[inline]
    pub const fn raw(self) -> i32 { self.0 }
    #[inline]
    pub const fn from_int(x: i32) -> Self { Self(x << FRAC_BITS) }
    #[inline]
    pub const fn to_int(self) -> i32 { self.0 >> FRAC_BITS }

    #[inline]
    pub fn from_f64(x: f64) -> Self {
        debug_assert!(x.is_finite(), "Q32::from_f64: NaN/Inf не существуют в формате");
        Self((x * (1i32 << FRAC_BITS) as f64).round() as i32)
    }

    #[inline]
    pub const fn to_f64(self) -> f64 {
        self.0 as f64 / (1i32 << FRAC_BITS) as f64
    }

    #[inline]
    pub const fn abs(self) -> Self { Self(self.0.wrapping_abs()) }

    #[inline]
    pub const fn min(self, rhs: Self) -> Self {
        Self(if self.0 < rhs.0 { self.0 } else { rhs.0 })
    }

    #[inline]
    pub const fn max(self, rhs: Self) -> Self {
        Self(if self.0 > rhs.0 { self.0 } else { rhs.0 })
    }

    #[inline]
    pub const fn clamp(self, min: Self, max: Self) -> Self {
        let val = if self.0 < min.0 { min.0 } else { self.0 };
        Self(if val > max.0 { max.0 } else { val })
    }

    #[inline]
    pub const fn wrapping_add(self, rhs: Self) -> Self {
        Self(self.0.wrapping_add(rhs.0))
    }

    #[inline]
    pub const fn wrapping_sub(self, rhs: Self) -> Self {
        Self(self.0.wrapping_sub(rhs.0))
    }

    #[inline]
    pub const fn wrapping_neg(self) -> Self { Self(self.0.wrapping_neg()) }

    #[inline]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    #[inline]
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    #[inline]
    pub const fn saturating_mul(self, rhs: Self) -> Self {
        let wide = (self.0 as i64) * (rhs.0 as i64);
        let result = wide >> FRAC_BITS;
        let sat = if result > i32::MAX as i64 {
            i32::MAX
        } else if result < i32::MIN as i64 {
            i32::MIN
        } else {
            result as i32
        };
        Self(sat)
    }

    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        let wide = (self.0 as i64) * (rhs.0 as i64);
        let result = wide >> FRAC_BITS;
        if cfg!(debug_assertions) {
            assert!(result >= i32::MIN as i64 && result <= i32::MAX as i64,
                "Q32: переполнение умножения");
        } else if result < i32::MIN as i64 || result > i32::MAX as i64 {
            count_overflow();
        }
        Self(result as i32)
    }

    #[inline]
    pub fn div(self, rhs: Self) -> Self {
        assert!(rhs.0 != 0, "Q32: деление на ноль — явный фейл вместо Inf");
        let wide = (self.0 as i64) << FRAC_BITS;
        let result = wide / (rhs.0 as i64);
        if cfg!(debug_assertions) {
            assert!(result >= i32::MIN as i64 && result <= i32::MAX as i64,
                "Q32: переполнение деления");
        } else if result < i32::MIN as i64 || result > i32::MAX as i64 {
            count_overflow();
        }
        Self(result as i32)
    }

    /// sqrt — зеркало Q64::sqrt (u64-промежуток для Q32).
    #[inline]
    pub fn sqrt(self) -> Self {
        assert!(self.0 >= 0, "Q32: sqrt(отрицательного) — явный фейл вместо NaN");
        if self.0 == 0 {
            return Self::ZERO;
        }
        let n = (self.0 as u64) << FRAC_BITS;
        let bits = 64 - n.leading_zeros();
        let mut x = 1u64 << ((bits + 1) / 2);
        for _ in 0..12 {
            x = (x + n / x) >> 1;
        }
        while x * x > n {
            x -= 1;
        }
        Self(x as i32)
    }

    #[inline]
    pub fn mul_add(self, a: Self, b: Self) -> Self {
        let wide = ((a.0 as i64 * self.0 as i64) >> FRAC_BITS) + b.0 as i64;
        if cfg!(debug_assertions) {
            assert!(wide >= i32::MIN as i64 && wide <= i32::MAX as i64,
                "Q32: переполнение в mul_add");
        } else if wide < i32::MIN as i64 || wide > i32::MAX as i64 {
            count_overflow();
        }
        Self(wide as i32)
    }

    /// Между дробностями Q32. Сужение — арифметический сдвиг (floor).
    #[inline]
    pub const fn to_fraction<const DST: u8>(self) -> Q32<DST> {
        if DST > FRAC_BITS {
            Q32(self.0 << (DST - FRAC_BITS))
        } else if DST < FRAC_BITS {
            Q32(self.0 >> (FRAC_BITS - DST))
        } else {
            Q32(self.0)
        }
    }

    /// Расширение до Q64 (всегда успешно, sign-extend).
    #[inline]
    pub const fn to_q64<const DST: u8>(self) -> Q64<DST> {
        let extended = self.0 as i64;
        if DST > FRAC_BITS {
            Q64(extended << (DST - FRAC_BITS))
        } else if DST < FRAC_BITS {
            Q64(extended >> (FRAC_BITS - DST))
        } else {
            Q64(extended)
        }
    }
}

impl<const FRAC_BITS: u8> fmt::Debug for Q32<FRAC_BITS> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Q{}.{}({} ~ {:.6})", 32 - FRAC_BITS as u32, FRAC_BITS, self.0, self.to_f64())
    }
}

impl<const F: u8> Add for Q32<F> {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        if cfg!(debug_assertions) {
            Self(self.0.checked_add(rhs.0).expect("Q32: переполнение сложения"))
        } else {
            let (v, ovf) = self.0.overflowing_add(rhs.0);
            if ovf { count_overflow(); }
            Self(v)
        }
    }
}
impl<const F: u8> Sub for Q32<F> {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        if cfg!(debug_assertions) {
            Self(self.0.checked_sub(rhs.0).expect("Q32: переполнение вычитания"))
        } else {
            let (v, ovf) = self.0.overflowing_sub(rhs.0);
            if ovf { count_overflow(); }
            Self(v)
        }
    }
}
impl<const F: u8> Mul for Q32<F> {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self { Self::mul(self, rhs) }
}
impl<const F: u8> Div for Q32<F> {
    type Output = Self;
    #[inline]
    fn div(self, rhs: Self) -> Self { Self::div(self, rhs) }
}
impl<const F: u8> Neg for Q32<F> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self { self.wrapping_neg() }
}
impl<const F: u8> AddAssign for Q32<F> {
    #[inline]
    fn add_assign(&mut self, rhs: Self) { *self = *self + rhs; }
}
impl<const F: u8> SubAssign for Q32<F> {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) { *self = *self - rhs; }
}
impl<const F: u8> MulAssign for Q32<F> {
    #[inline]
    fn mul_assign(&mut self, rhs: Self) { *self = Self::mul(*self, rhs); }
}
impl<const F: u8> DivAssign for Q32<F> {
    #[inline]
    fn div_assign(&mut self, rhs: Self) { *self = Self::div(*self, rhs); }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ошибка в единицах последнего разряда (ulp). f64 — только эталон в тестах.
    fn ulp_err(a: Fixed, b: f64) -> f64 {
        (a.to_f64() - b).abs() * 65536.0
    }

    #[test]
    fn add_sub_exact() {
        let a = Fixed::from_int(1 << 30);
        assert_eq!((a + a).to_int(), 1 << 31);
        assert_eq!((a - a).raw(), 0);
        assert_eq!((-a + a).raw(), 0);
    }

    #[test]
    fn mul_div_roundtrip_vs_f64() {
        // Детерминированный LCG вместо рандома — тесты воспроизводимы.
        let mut s: u64 = 0x9E3779B97F4A7C15;
        let mut next = move || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (s >> 33) as i64
        };
        for _ in 0..100_000 {
            let x = Fixed::from_raw(next() % (1 << 40));
            let y = Fixed::from_raw(next().abs() % (1 << 20) + 1); // abs: raw==0 => div-by-zero
            assert!(ulp_err(x * y, x.to_f64() * y.to_f64()) <= 1.0, "mul: {x:?}*{y:?}");
            assert!(ulp_err(x / y, x.to_f64() / y.to_f64()) <= 1.0, "div: {x:?}/{y:?}");
        }
    }

    #[test]
    fn sqrt_accuracy() {
        let mut s: u64 = 0xDEADBEEF;
        let mut next = move || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
            (s >> 33) as i64
        };
        for _ in 0..50_000 {
            let x = Fixed::from_raw(next().abs() % (1 << 56));
            let err = ulp_err(x.sqrt(), x.to_f64().sqrt());
            assert!(err <= 1.0, "sqrt({x:?}): err {err} ulp");
        }
        assert_eq!(Fixed::ZERO.sqrt(), Fixed::ZERO);
    }

    #[test]
    #[should_panic(expected = "sqrt")]
    fn sqrt_negative_panics() {
        let _ = (-Fixed::ONE).sqrt();
    }

    #[test]
    #[should_panic(expected = "деление на ноль")]
    fn div_zero_panics() {
        let _ = Fixed::ONE / Fixed::ZERO;
    }

    #[test]
    fn trig_accuracy_lut() {
        // Допуски измерены зеркалом tools/gen_trig_table.py: sin ~2 ulp, cos ~3 ulp.
        let mut max_sin = 0.0f64;
        let mut max_cos = 0.0f64;
        for i in 0..200_000 {
            let a = -8.0 * std::f64::consts::TAU / 2.0 + i as f64 * (8.0 * std::f64::consts::TAU / 200_000.0);
            let fa = Fixed::from_f64(a);
            max_sin = max_sin.max(ulp_err(fa.sin(), a.sin()));
            max_cos = max_cos.max(ulp_err(fa.cos(), a.cos()));
        }
        assert!(max_sin <= 4.0, "sin LUT: {max_sin} ulp");
        assert!(max_cos <= 4.0, "cos LUT: {max_cos} ulp");
    }

    #[test]
    fn epsilon_is_one_ulp() {
        assert_eq!(Fixed::EPSILON.raw(), 1);
        let t = Fixed::EPSILON * Fixed::from_int(64);
        assert_eq!(t.raw(), 64);
    }

    #[test]
    fn mul_add_no_double_rounding() {
        // mul_add точнее, чем a*b+c по отдельности: один шаг округления.
        let a = Fixed::from_f64(1.000030517578125); // нечётное число ulp-ов
        let b = Fixed::from_f64(0.9999847412109375);
        let c = Fixed::from_f64(123.456);
        let fused = a.mul_add(b, c);
        let seq = a * b + c;
        let err_f = (fused.to_f64() - (a.to_f64() * b.to_f64() + c.to_f64())).abs();
        let err_s = (seq.to_f64() - (a.to_f64() * b.to_f64() + c.to_f64())).abs();
        assert!(err_f <= err_s, "fused {err_f} vs seq {err_s}");
    }

    #[test]
    fn format_conversion_roundtrip() {
        // Q48.16 -> Q32.16 и обратно сохраняет значение в диапазоне i32.
        let v = Fixed::from_f64(-12345.678);
        let q32 = v.checked_to_q32::<16>().expect("в диапазоне i32");
        let back = q32.to_q64::<16>();
        assert_eq!(v, back);
        // За пределами i32 — None, не молчаливая порча.
        let huge = Fixed::from_int(1 << 40);
        assert!(huge.checked_to_q32::<16>().is_none());
    }

    #[test]
    fn q16_16_basics() {
        // Q32<16> — будущий формат SIMD-петель (Фаза 8): базовая живучесть.
        let v: Q32<16> = Q32::from_f64(2.5);
        assert_eq!(v * Q32::from_f64(2.0), Q32::from_f64(5.0));
        assert!((v.sqrt().to_f64() - 2.5f64.sqrt()).abs() < 1e-4);
    }

    // Точные операции: debug — паника, release — счётчик + wrap. Биты в
    // непереполненном диапазоне не меняются (guard: mixed_ops_chain_is_bit_exact).
    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "переполнение умножения")]
    fn mul_overflow_panics_in_debug() {
        let _ = Fixed::MAX * Fixed::from_int(2);
    }

    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "переполнение деления")]
    fn div_overflow_panics_in_debug() {
        let _ = Fixed::from_raw(i64::MAX).div(Fixed::from_raw(1));
    }

    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "переполнение в mul_add")]
    fn mul_add_overflow_panics_in_debug() {
        let _ = Fixed::MAX.mul_add(Fixed::from_int(2), Fixed::ZERO);
    }

    #[cfg(not(debug_assertions))]
    #[test]
    fn exact_ops_count_overflow_in_release() {
        reset_overflow_count();
        let doubled = Fixed::from_int(2);
        let expected_mul = ((Fixed::MAX.raw() as i128 * doubled.raw() as i128) >> 16) as i64;
        let expected_div = ((i64::MAX as i128) << 16) as i64;
        let expected_fused = ((doubled.raw() as i128 * Fixed::MAX.raw() as i128) >> 16) as i64;

        assert_eq!((Fixed::MAX * doubled).raw(), expected_mul);
        assert_eq!(Fixed::from_raw(i64::MAX) / Fixed::from_raw(1), Fixed::from_raw(expected_div));
        assert_eq!(Fixed::MAX.mul_add(doubled, Fixed::ZERO).raw(), expected_fused);
        assert_eq!(overflow_count(), 3, "три точные операции должны посчитать переполнение");

        let q: Q32<16> = Q32::from_raw(i32::MAX);
        let _ = q * Q32::from_int(2);
        let _ = Q32::<16>::from_raw(i32::MAX).div(Q32::<16>::from_raw(1));
        let _ = q.mul_add(Q32::from_int(2), Q32::ZERO);
        assert_eq!(overflow_count(), 6, "Q32 считает переполнение в тем же счётчике");
    }
}
