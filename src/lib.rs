//! fulcrum — физический движок архитектуры Jolt на Rust с fixed-point числами.
//! Единый крейт: числа, математика, коллизии, динамика.
//!
//! Политика чисел (антитеза IEEE 754):
//!   - fixed-point — единственный числовой тип; бэкендов нет;
//!   - переполнение — паника (debug) / счётчик (release, телеметрия CI),
//!     при этом `PhysicsSystem::step()` обрывается при первом же переполнении;
//!   - деление на 0 и sqrt(<0) — всегда паника: Inf/NaN не существуют;
//!   - sqrt — единая `isqrt_u128` (точный floor) для Q64/Q32 и геометрии;
//!   - from_f64 — проверка конечности во всех профилях;
//!   - триг — LUT (запечённая таблица, runtime только целые);
//!   - пороги сходимости — в единицах последнего разряда (EPSILON).
//!
//! Архитектурный эталон — JoltPhysics (открытый код как спецификация),
//! числовой путь — fixed3d (Q48.16 во всём, ~2.2x к float, бит-в-бит).
//! План по фазам: docs/PLAN.md. TODO(N) — обязательства перед будущими фазами.

// ============================================================================
// Фиксированный шаг: единственный параметр времени во всём движке.
// ============================================================================

/// Число физических тиков в секунде. Меняется только здесь.
pub const TICKS_PER_SECOND: u32 = 60;

/// Шаг в Q48.16: 1/TICKS_PER_SECOND квантуется один раз, на границе крейта.
pub const FIXED_DT: Fixed = Fixed::from_f64(1.0 / TICKS_PER_SECOND as f64);

/// Лимит догоняющих тиков за кадр: после фриза отбрасываем избыток,
/// а не уходим в death spiral.
pub const MAX_CATCHUP_TICKS: u32 = 10;

pub mod aabox;
pub mod arena;
pub mod collision_filter; // --- Фаза 5: фильтры коллизий ---
pub mod hash;
pub mod jobs;
pub mod mat44;
pub mod narrowphase; // --- Фаза 2: контакты ---
pub mod prim;
pub mod quat;
pub mod recorder;
pub mod shapes; // --- Фаза 2: формы коллизий ---
pub mod solver;
mod trig;
mod trig_table;
pub mod vec3; // --- Фаза 2: солвер и острова ---
// --- Фаза 1: сцена, тела, интеграция ---
pub mod body;
pub mod body_manager;
pub mod broad_phase;
pub mod physics_system;

pub use aabox::AABox;
pub use body::{Body, BodyCreationSettings, BodyId, MotionProperties, MotionType};
pub use body_manager::BodyManager;
pub use broad_phase::{BodyPair, BroadPhase, BroadPhaseLayer, BroadPhaseLayerInterface, BroadPhaseSettings, DefaultBroadPhaseLayerInterface};
pub use collision_filter::{
	AcceptAllBodyFilter, AcceptAllBroadPhaseLayerFilter, AcceptAllGroupFilter, AcceptAllObjectLayerFilter, AcceptAllObjectLayerPairFilter, AcceptAllObjectVsBroadPhaseLayerFilter, BodyFilter,
	BroadPhaseLayerFilter, CollisionGroup, GroupFilter, GroupFilterTable, ObjectLayerFilter, ObjectLayerPairFilter, ObjectLayerPairFilterTable, ObjectVsBroadPhaseLayerFilter,
};
pub use mat44::Mat44;
pub use narrowphase::{
	AnyShapeCastCollector, ClosestShapeCastCollector, CollideFn, CollisionDispatch, ContactManifold, ContactPoint, ShapeCast, ShapeCastCollector, ShapeCastResult, ShapeCastSettings, box_box_manifold,
	box_plane_manifold, capsule_plane_manifold, cast_sphere_vs_body, cast_sphere_vs_box, cast_sphere_vs_plane, cast_sphere_vs_sphere, convex_convex_manifold, convex_convex_swapped,
	convex_hull_plane_manifold, sphere_box_manifold, sphere_box_manifold_with_margin, sphere_plane_manifold, sphere_sphere_manifold,
};
pub use physics_system::{PhysicsSettings, PhysicsSystem};
pub use prim::{Fixed, Q32, Q64};
pub use quat::Quat;
pub use shapes::{
	AnyHitCollector, BoxShape, CapsuleShape, ClosestHitCollector, CompoundChild, ConvexHullShape, ConvexShape, HeightFieldShape, HeightFieldStore, MAX_COMPOUND_CHILDREN, MAX_HEIGHT_FIELD_SAMPLES,
	MAX_MESH_TRIANGLES, MeshShape, MeshStore, MeshTriangle, PlaneShape, Ray, RayCastCollector, RayCastHit, Shape, ShapeStores, ShapeType, SphereShape, StaticCompoundShape, StaticCompoundStore,
	SubShapeId, TriangleShape,
};
pub use solver::{ContactCache, ContactConstraintManager, ContactKey, ContactSettings, Islands};
pub use vec3::Vec3;
