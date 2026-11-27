//! Vec3 в боевом формате (Fixed = Q64<16>). Компонентная запись (скаляр v0):
//! TODO(phase8): SoA-пакеты Q32<16> для горячих петель солвера; API не меняется.

use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::recorder::{SaveState, StateError, StateRecorder};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vec3 { pub x: Fixed, pub y: Fixed, pub z: Fixed }

impl Vec3 {
    #[inline]
    pub const fn new(x: Fixed, y: Fixed, z: Fixed) -> Self { Self { x, y, z } }
    #[inline]
    pub const fn zero() -> Self { Self::new(Fixed::ZERO, Fixed::ZERO, Fixed::ZERO) }
    #[inline]
    pub const fn splat(v: Fixed) -> Self { Self::new(v, v, v) }
    #[inline]
    pub const fn axis_x() -> Self { Self::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO) }
    #[inline]
    pub const fn axis_y() -> Self { Self::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO) }
    #[inline]
    pub const fn axis_z() -> Self { Self::new(Fixed::ZERO, Fixed::ZERO, Fixed::ONE) }

    /// Порядок сложения фиксирован: менять = менять биты (golden-тесты ловят).
    #[inline]
    pub fn dot(self, o: Self) -> Fixed { self.x * o.x + self.y * o.y + self.z * o.z }

    #[inline]
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    #[inline]
    pub fn length_squared(self) -> Fixed { self.dot(self) }
    #[inline]
    pub fn length(self) -> Fixed { self.length_squared().sqrt() }

    /// Политика как в Jolt: нулевая длина — явный фейл, не NaN.
    /// TODO(phase4): narrow phase нормализует только гарантированно ненулевое.
    #[inline]
    pub fn normalized(self) -> Self {
        let l = self.length();
        assert!(l > Fixed::EPSILON, "Vec3::normalized: нулевая длина");
        self / l
    }

    #[inline]
    pub fn abs(self) -> Self { Self::new(self.x.abs(), self.y.abs(), self.z.abs()) }
    #[inline]
    pub fn min(self, o: Self) -> Self {
        Self::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    #[inline]
    pub fn max(self, o: Self) -> Self {
        Self::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
    #[inline]
    pub fn lerp(self, o: Self, t: Fixed) -> Self { self + (o - self) * t }

    #[inline]
    pub fn get(self, axis: usize) -> Fixed {
        match axis { 0 => self.x, 1 => self.y, 2 => self.z, _ => panic!("Vec3::get: axis {axis}"), }
    }
    #[inline]
    pub fn set(&mut self, axis: usize, v: Fixed) {
        match axis { 0 => self.x = v, 1 => self.y = v, 2 => self.z = v, _ => panic!("Vec3::set: axis {axis}"), }
    }
}

impl core::ops::Add for Vec3 {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self { Self::new(self.x + o.x, self.y + o.y, self.z + o.z) }
}
impl core::ops::Sub for Vec3 {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self { Self::new(self.x - o.x, self.y - o.y, self.z - o.z) }
}
impl core::ops::Neg for Vec3 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self { Self::new(-self.x, -self.y, -self.z) }
}
impl core::ops::Mul<Fixed> for Vec3 {
    type Output = Self;
    #[inline]
    fn mul(self, s: Fixed) -> Self { Self::new(self.x * s, self.y * s, self.z * s) }
}
impl core::ops::Div<Fixed> for Vec3 {
    type Output = Self;
    #[inline]
    fn div(self, s: Fixed) -> Self { Self::new(self.x / s, self.y / s, self.z / s) }
}

impl SaveState for Vec3 {
    /// Порядок полей совпадает со stable_hash: x, y, z.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.x.save_state(recorder);
        self.y.save_state(recorder);
        self.z.save_state(recorder);
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        self.x.restore_state(recorder)?;
        self.y.restore_state(recorder)?;
        self.z.restore_state(recorder)?;
        Ok(())
    }
}

impl StableHash for Vec3 {
    /// Порядок полей фиксирован: x, y, z.
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.x.stable_hash(h);
        self.y.stable_hash(h);
        self.z.stable_hash(h);
    }
}
