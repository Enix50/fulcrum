//! `ShapeStores` — набор append-only store, которые нельзя положить в `Shape` (она Copy).
//! Передаётся в узкую фазу и ray cast одним значением, чтобы не тащить три
//! параметра через каждый вызов.

use super::{HeightFieldStore, MeshStore, StaticCompoundStore};

#[derive(Copy, Clone)]
pub struct ShapeStores<'a> {
    pub compounds: &'a StaticCompoundStore,
    pub meshes: &'a MeshStore,
    pub height_fields: &'a HeightFieldStore,
}

impl<'a> ShapeStores<'a> {
    #[inline]
    pub const fn new(
        compounds: &'a StaticCompoundStore,
        meshes: &'a MeshStore,
        height_fields: &'a HeightFieldStore,
    ) -> Self {
        Self { compounds, meshes, height_fields }
    }
}
