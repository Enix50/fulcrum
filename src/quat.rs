//! Quat — порядок компонент (x, y, z, w), как в Jolt (не w-first!).
//! Инвариант движка: кватернионы ориентации всегда единичные.

use crate::prim::Fixed;
use crate::recorder::{SaveState, StateError, StateRecorder};
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat { pub x: Fixed, pub y: Fixed, pub z: Fixed, pub w: Fixed }

impl Quat {
    #[inline]
    pub const fn new(x: Fixed, y: Fixed, z: Fixed, w: Fixed) -> Self { Self { x, y, z, w } }
    #[inline]
    pub const fn identity() -> Self { Self::new(Fixed::ZERO, Fixed::ZERO, Fixed::ZERO, Fixed::ONE) }

    /// Ось должна быть нормализована (debug_assert, как в Jolt).
    /// Единственное легальное место тригонометрии вне LUT-тестов.
    pub fn from_axis_angle(axis: Vec3, angle: Fixed) -> Self {
        debug_assert!(
            (axis.length_squared() - Fixed::ONE).abs() <= Fixed::from_int(4),
            "Quat::from_axis_angle: ось не нормализована"
        );
        let half = angle * Fixed::HALF;
        let s = half.sin();
        Self::new(axis.x * s, axis.y * s, axis.z * s, half.cos())
    }

    /// (w1w2 - v1·v2, w1v2 + w2v1 + v1×v2)
    #[inline]
    pub fn mul(self, o: Self) -> Self {
        let v1 = Vec3::new(self.x, self.y, self.z);
        let v2 = Vec3::new(o.x, o.y, o.z);
        let w = self.w * o.w - v1.dot(v2);
        let v = v2 * self.w + v1 * o.w + v1.cross(v2);
        Self::new(v.x, v.y, v.z, w)
    }

    /// Сопряжение == обратное для единичного кватерниона.
    #[inline]
    pub fn conjugate(self) -> Self { Self::new(-self.x, -self.y, -self.z, self.w) }

    /// Вращение вектора. Интеграция ориентации тел использует этот путь;
    /// матрицы из кватерниона — только для рендера/бродфазы.
    #[inline]
    pub fn rotate_vec3(self, v: Vec3) -> Vec3 {
        let qv = Vec3::new(self.x, self.y, self.z);
        let t = qv.cross(v) * Fixed::from_int(2);
        v + t * self.w + qv.cross(t)
    }

    #[inline]
    pub fn length_squared(self) -> Fixed {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }

    #[inline]
    pub fn normalized(self) -> Self {
        let l = self.length_squared().sqrt();
        assert!(l > Fixed::EPSILON, "Quat::normalized: нулевая длина");
        Self::new(self.x / l, self.y / l, self.z / l, self.w / l)
    }
}


impl core::ops::Add for Quat {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z, self.w + o.w)
    }
}
impl core::ops::Sub for Quat {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z, self.w - o.w)
    }
}
impl core::ops::Mul<Fixed> for Quat {
    type Output = Self;
    #[inline]
    fn mul(self, s: Fixed) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s, self.w * s)
    }
}

impl SaveState for Quat {
    /// Порядок совпадает со stable_hash: x, y, z, w.
    fn save_state(&self, recorder: &mut StateRecorder) {
        self.x.save_state(recorder);
        self.y.save_state(recorder);
        self.z.save_state(recorder);
        self.w.save_state(recorder);
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        self.x.restore_state(recorder)?;
        self.y.restore_state(recorder)?;
        self.z.restore_state(recorder)?;
        self.w.restore_state(recorder)?;
        Ok(())
    }
}

impl crate::hash::StableHash for Quat {
    /// Порядок полей фиксирован: x, y, z, w.
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        self.x.stable_hash(h);
        self.y.stable_hash(h);
        self.z.stable_hash(h);
        self.w.stable_hash(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotate_axis_angle() {
        // (1,0,0) на 90° вокруг Z → (0,1,0)
        let q = Quat::from_axis_angle(
            Vec3::axis_z(),
            Fixed::from_f64(core::f64::consts::FRAC_PI_2),
        );
        let v = q.rotate_vec3(Vec3::axis_x());
        let (x, y, z) = (v.x.to_f64(), v.y.to_f64(), v.z.to_f64());
        assert!(x.abs() < 1e-4 && (y - 1.0).abs() < 1e-4 && z.abs() < 1e-4, "got ({x}, {y}, {z})");
    }

    #[test]
    fn mul_conjugate_identity() {
        let q = Quat::from_axis_angle(Vec3::axis_y(), Fixed::from_f64(0.7));
        let r = q.mul(q.conjugate());
        let (x, y, z, w) = (r.x.to_f64(), r.y.to_f64(), r.z.to_f64(), r.w.to_f64());
        assert!(x.abs() < 1e-4 && y.abs() < 1e-4 && z.abs() < 1e-4 && (w - 1.0).abs() < 1e-4);
    }
}
