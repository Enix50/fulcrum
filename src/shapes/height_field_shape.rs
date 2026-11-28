//! `HeightFieldShape` — плоский аналог JPH HeightFieldShape: `Copy`-хендл
//! на сетку высот в store. Две triangles на ячейку, детерминированный
//! `SubShapeID` по формуле Jolt `((x + y * nx) << 1) | triangle`.

use crate::aabox::AABox;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::quat::Quat;
use crate::vec3::Vec3;

use super::{SubShapeId, TriangleShape};

pub const MAX_HEIGHT_FIELD_SAMPLES: usize = 4096;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct HeightFieldShape {
    first_sample: u32,
    nx: u32,
    nz: u32,
    origin: Vec3,
    step: Vec3,
    local_bounds: AABox,
}

impl HeightFieldShape {
    #[inline]
    pub fn sample_count(self) -> (u32, u32) { (self.nx, self.nz) }

    /// Число битов, которые занимает ID одной triangles внутри height field.
    /// Jolt для квадратной сетки кодирует `((x + y * nx) << 1) | triangle`
    /// шириной `2 * bits_for_len(nx) + 1`; здесь сетка прямоугольная и индекс
    /// ячейки идёт до `nx * nz`, поэтому берём запас по числу ячеек.
    #[inline]
    pub fn sub_id_bits(self) -> u32 {
        2 * SubShapeId::bits_for_len((self.nx * self.nz) as usize) + 1
    }

    #[inline]
    pub fn cell_sub_id(self, x: u32, z: u32, triangle: u8) -> SubShapeId {
        let cell = x + z * self.nx;
        SubShapeId::from_raw((cell << 1) | triangle as u32)
    }

    #[inline]
    pub fn local_bounds(self) -> AABox { self.local_bounds }

    #[inline]
    pub fn world_bounds(self, position: Vec3, rotation: Quat) -> AABox {
        let mut out = AABox::big_invalid();
        let center = self.local_bounds.center();
        let half = self.local_bounds.extent() * Fixed::HALF;
        let signs = [Fixed::ONE, -Fixed::ONE];
        for sx in signs {
            for sy in signs {
                for sz in signs {
                    let corner = Vec3::new(
                        center.x + half.x * sx,
                        center.y + half.y * sy,
                        center.z + half.z * sz,
                    );
                    out.expand_to_include_point(rotation.rotate_vec3(corner) + position);
                }
            }
        }
        out
    }

    #[inline]
    pub fn inverse_inertia(self, _mass: Fixed) -> Vec3 { Vec3::zero() }

    fn new(
        first_sample: usize,
        nx: u32,
        nz: u32,
        origin: Vec3,
        step: Vec3,
        local_bounds: AABox,
    ) -> Self {
        Self { first_sample: first_sample as u32, nx, nz, origin, step, local_bounds }
    }
}

impl StableHash for HeightFieldShape {
    #[inline]
    fn stable_hash(&self, h: &mut u64) {
        (self.first_sample as u64).stable_hash(h);
        (self.nx as u64).stable_hash(h);
        (self.nz as u64).stable_hash(h);
        self.origin.stable_hash(h);
        self.step.stable_hash(h);
        self.local_bounds.stable_hash(h);
    }
}

/// append-only хранилище высот. Значения повторяют `JPH::HeightFieldShape`
/// (regular grid), но без сжатия в uint16 — Fixed точнее и детерминирован.
#[derive(Debug, Default)]
pub struct HeightFieldStore {
    heights: Vec<Fixed>,
}

impl HeightFieldStore {
    pub fn new() -> Self { Self::default() }

    /// `heights[z * nx + x]` для x in 0..nx, z in 0..nz. `step` — шаг сетки,
    /// `origin` — мировая точка узла (0, 0) в локальных координатах формы.
    pub fn add(
        &mut self,
        nx: u32,
        nz: u32,
        heights: &[Fixed],
        origin: Vec3,
        step: Vec3,
    ) -> HeightFieldShape {
        assert!(nx >= 2 && nz >= 2, "HeightFieldStore: нужна сетка хотя бы 2x2");
        assert!(step.x > Fixed::ZERO && step.z > Fixed::ZERO, "HeightFieldStore: шаг должен быть положительным");
        let count = (nx as usize).saturating_mul(nz as usize);
        assert!(count <= MAX_HEIGHT_FIELD_SAMPLES, "HeightFieldStore: слишком много узлов");
        assert_eq!(heights.len(), count, "HeightFieldStore: высоты не совпадают с сеткой");

        let first_sample = self.heights.len();
        let mut local_bounds = AABox::big_invalid();
        for (i, &height) in heights.iter().enumerate() {
            let x = (i % nx as usize) as u32;
            let z = (i / nx as usize) as u32;
            let p = sample_point(origin, step, x, z, height);
            local_bounds.expand_to_include_point(p);
            self.heights.push(height);
        }
        HeightFieldShape::new(first_sample, nx, nz, origin, step, local_bounds)
    }

    #[inline]
    pub fn heights_of(&self, shape: HeightFieldShape) -> &[Fixed] {
        let count = (shape.nx as usize) * (shape.nz as usize);
        let from = shape.first_sample as usize;
        &self.heights[from..from + count]
    }

    /// Две triangles ячейки с одинаковой ориентацией вверх по локальной Y.
    /// Диагональ `(x, z) -> (x+1, z+1)`, как в heightfield Jolt.
    pub fn triangle(
        &self,
        shape: HeightFieldShape,
        x: u32,
        z: u32,
        triangle: u8,
    ) -> TriangleShape {
        debug_assert!(x + 1 < shape.nx && z + 1 < shape.nz, "ячейка height field вне сетки");
        let p00 = self.sample(shape, x, z);
        let p01 = self.sample(shape, x, z + 1);
        let p10 = self.sample(shape, x + 1, z);
        let p11 = self.sample(shape, x + 1, z + 1);
        // Как в Jolt: бит 0 — нижняя triangle (p00,p01,p11), бит 1 — верхняя.
        match triangle {
            0 => TriangleShape::new(p00, p01, p11),
            1 => TriangleShape::new(p00, p11, p10),
            _ => panic!("HeightFieldStore: triangle должен быть 0 или 1"),
        }
    }

    #[inline]
    fn sample(&self, shape: HeightFieldShape, x: u32, z: u32) -> Vec3 {
        let height = self.heights_of(shape)[(z * shape.nx + x) as usize];
        sample_point(shape.origin, shape.step, x, z, height)
    }
}

#[inline]
fn sample_point(origin: Vec3, step: Vec3, x: u32, z: u32, height: Fixed) -> Vec3 {
    Vec3::new(
        origin.x + Fixed::from_int(x as i64) * step.x,
        origin.y + height,
        origin.z + Fixed::from_int(z as i64) * step.z,
    )
}
