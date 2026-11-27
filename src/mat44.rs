//! Mat44 — column-major, как в Jolt (cols[c][row]).
//! Физике хватает аффинных преобразований; perspective divide не делаем.
//! TODO(phase6): вернуться, если кастам понадобится проекция.

use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat44 {
    /// cols[c][row] — колонка c, строка row.
    pub cols: [[Fixed; 4]; 4],
}

impl Mat44 {
    pub fn identity() -> Self {
        let mut m = Self { cols: [[Fixed::ZERO; 4]; 4] };
        m.cols[0][0] = Fixed::ONE;
        m.cols[1][1] = Fixed::ONE;
        m.cols[2][2] = Fixed::ONE;
        m.cols[3][3] = Fixed::ONE;
        m
    }

    /// Матрица вращения из единичного кватерниона (стандартная формула).
    pub fn from_quat(q: Quat) -> Self {
        let (x, y, z, w) = (q.x, q.y, q.z, q.w);
        let (xx, yy, zz) = (x * x, y * y, z * z);
        let (xy, xz, yz) = (x * y, x * z, y * z);
        let (wx, wy, wz) = (w * x, w * y, w * z);
        let two = Fixed::from_int(2);
        let mut m = Self::identity();
        m.cols[0][0] = Fixed::ONE - two * (yy + zz);
        m.cols[0][1] = two * (xy + wz);
        m.cols[0][2] = two * (xz - wy);
        m.cols[1][0] = two * (xy - wz);
        m.cols[1][1] = Fixed::ONE - two * (xx + zz);
        m.cols[1][2] = two * (yz + wx);
        m.cols[2][0] = two * (xz + wy);
        m.cols[2][1] = two * (yz - wx);
        m.cols[2][2] = Fixed::ONE - two * (xx + yy);
        m
    }

    pub fn from_quat_translation(q: Quat, t: Vec3) -> Self {
        let mut m = Self::from_quat(q);
        m.cols[3][0] = t.x;
        m.cols[3][1] = t.y;
        m.cols[3][2] = t.z;
        m
    }

    #[inline]
    pub fn get(&self, row: usize, col: usize) -> Fixed { self.cols[col][row] }

    /// Аффинное преобразование точки (w = 1, неявно).
    /// TODO(phase5): transform AABox — 8 углов, не точка (см. Jolt AABox::Transformed).
    #[inline]
    pub fn transform_pos(&self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.get(0, 0) * v.x + self.get(0, 1) * v.y + self.get(0, 2) * v.z + self.get(0, 3),
            self.get(1, 0) * v.x + self.get(1, 1) * v.y + self.get(1, 2) * v.z + self.get(1, 3),
            self.get(2, 0) * v.x + self.get(2, 1) * v.y + self.get(2, 2) * v.z + self.get(2, 3),
        )
    }

    /// self * rhs. Порядок накопления фиксирован (k = 0..4) — детерминизм.
    pub fn mul(&self, rhs: &Self) -> Self {
        let mut out = Self { cols: [[Fixed::ZERO; 4]; 4] };
        for c in 0..4 {
            for r in 0..4 {
                let mut acc = Fixed::ZERO;
                for k in 0..4 {
                    acc = acc + self.get(r, k) * rhs.get(k, c);
                }
                out.cols[c][r] = acc;
            }
        }
        out
    }

    #[inline]
    pub fn get_translation(&self) -> Vec3 {
        Vec3::new(self.cols[3][0], self.cols[3][1], self.cols[3][2])
    }
}

impl StableHash for Mat44 {
    /// Порядок зафиксирован: колонка 0..3, внутри неё строка 0..3.
    fn stable_hash(&self, h: &mut u64) {
        for col in self.cols.iter() {
            for v in col.iter() {
                v.stable_hash(h);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quat_matches_matrix_rotation() {
        // Поворот матрицей == поворотом кватернионом (тот же алгоритм, две формы).
        let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(0.9));
        let m = Mat44::from_quat(q);
        let v = Vec3::new(Fixed::from_f64(0.3), Fixed::from_f64(-0.8), Fixed::from_f64(0.5));
        let a = m.transform_pos(v);
        let b = q.rotate_vec3(v);
        let d = (a - b).length().to_f64();
        assert!(d < 1e-3, "divergence {d}");
    }

    #[test]
    fn stable_hash_iterates_columns_then_rows() {
        use crate::hash::{FNV_OFFSET, fnv1a_bytes};
        let m = Mat44::from_quat_translation(
            Quat::identity(),
            Vec3::new(Fixed::from_int(3), Fixed::from_int(4), Fixed::from_int(5)),
        );
        let mut expected = FNV_OFFSET;
        for col in m.cols.iter() {
            for v in col.iter() {
                expected = fnv1a_bytes(expected, &v.raw().to_le_bytes());
            }
        }
        let mut h = FNV_OFFSET;
        m.stable_hash(&mut h);
        assert_eq!(h, expected);
    }
}
