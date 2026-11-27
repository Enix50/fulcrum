//! Солвер контактов и острова (аналог JPH Physics/ContactConstraintManager +
//! GDC-2022 island building). Порядок фиксирован: пары → контакты → острова →
//! velocity pass → integrate → position pass → sleep.

pub mod contact;
pub mod islands;

pub use contact::{ContactCache, ContactConstraintManager, ContactKey, ContactSettings};
pub use islands::Islands;
