//! Общая структура контакта — первая, не привязанная к box (аналог JPH ContactManifold).
//! Точки хранятся в мире; нормаль всегда направлена от тела A к телу B.

use crate::body::BodyId;
use crate::hash::StableHash;
use crate::prim::Fixed;
use crate::shapes::SubShapeId;
use crate::vec3::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPoint {
    /// Проекция точки на reference plane (мир).
    pub position: Vec3,
    /// Глубина проникновения (>= 0).
    pub penetration: Fixed,
    /// Накопленные импульсы для warm starting (заполняет солвер).
    pub normal_impulse: Fixed,
    pub tangent_impulse: [Fixed; 2],
}

impl ContactPoint {
    pub fn new(position: Vec3, penetration: Fixed) -> Self {
        Self { position, penetration, normal_impulse: Fixed::ZERO, tangent_impulse: [Fixed::ZERO; 2] }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ContactManifold {
    pub a: BodyId,
    pub b: BodyId,
    pub normal: Vec3,
    /// Идентификаторы под-форм внутри составных форм. Для обычных пар EMPTY.
    /// При swap меняются местами вместе с `a`/`b`.
    pub sub_a: SubShapeId,
    pub sub_b: SubShapeId,
    pub points: Vec<ContactPoint>,
}

impl StableHash for ContactPoint {
    /// Порядок зафиксирован: position, penetration, накопленные импульсы.
    fn stable_hash(&self, h: &mut u64) {
        self.position.stable_hash(h);
        self.penetration.stable_hash(h);
        self.normal_impulse.stable_hash(h);
        self.tangent_impulse[0].stable_hash(h);
        self.tangent_impulse[1].stable_hash(h);
    }
}

impl StableHash for ContactManifold {
    fn stable_hash(&self, h: &mut u64) {
        self.a.stable_hash(h);
        self.b.stable_hash(h);
        self.normal.stable_hash(h);
        self.sub_a.stable_hash(h);
        self.sub_b.stable_hash(h);
        (self.points.len() as u64).stable_hash(h);
        for p in &self.points {
            p.stable_hash(h);
        }
    }
}
