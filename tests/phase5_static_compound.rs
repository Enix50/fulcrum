//! Первый срез Фазы 5: `StaticCompoundShape` как Copy-хендл в store.
//! Проверяем геометрию и дискриминант, не трогая контактный путь — старые
//! golden-сцены обязаны остаться бит-в-бит прежними.

use fulcrum::{
    BodyCreationSettings, BoxShape, CompoundChild, Fixed, MotionType, PhysicsSystem, Quat, Shape,
    ShapeType, Vec3,
};

fn box_child(x: Fixed) -> CompoundChild {
    CompoundChild::new(
        BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
        Vec3::new(x, Fixed::ZERO, Fixed::ZERO),
        Quat::identity(),
    )
}

#[test]
fn compound_type_is_appended_and_ids_follow_jolt() {
    assert_eq!(ShapeType::Box as u64, 0);
    assert_eq!(ShapeType::Sphere as u64, 1);
    assert_eq!(ShapeType::Plane as u64, 2);
    assert_eq!(ShapeType::Capsule as u64, 3);
    assert_eq!(ShapeType::ConvexHull as u64, 4);
    assert_eq!(ShapeType::StaticCompound as u64, 5);

    let mut world = PhysicsSystem::new();
    let handle = world.create_static_compound(&[box_child(-Fixed::ONE), box_child(Fixed::ONE)]);
    assert_eq!(Shape::from(handle).shape_type(), ShapeType::StaticCompound);

    let children = world.compounds.children_of(handle);
    assert_eq!(children.len(), 2);
    assert_eq!(children[0].id.raw(), 0);
    assert_eq!(children[1].id.raw(), 1);
}

#[test]
fn compound_bounds_are_union_of_children_and_follow_body_transform() {
    let mut world = PhysicsSystem::new();
    let handle = world.create_static_compound(&[box_child(-Fixed::ONE), box_child(Fixed::ONE)]);
    let bounds = handle.local_bounds();
    assert_eq!(bounds.min.x, Fixed::from_f64(-1.5));
    assert_eq!(bounds.max.x, Fixed::from_f64(1.5));
    assert_eq!(bounds.min.y, Fixed::from_f64(-0.5));
    assert_eq!(bounds.max.y, Fixed::from_f64(0.5));

    let id = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        position: Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
        shape: Some(handle.into()),
        ..Default::default()
    });
    let body = world.bodies.get(id);
    assert_eq!(body.world_bounds.min.x, Fixed::from_f64(8.5));
    assert_eq!(body.world_bounds.max.x, Fixed::from_f64(11.5));
}

#[test]
fn old_dynamic_state_hash_is_unchanged_by_compound_store() {
    // Пустой store не должен влиять на хеш состояния: форма в Body не хешируется,
    // а новая секция в SaveState пока не вводится.
    let mut a = PhysicsSystem::new();
    let mut b = PhysicsSystem::new();
    let settings = BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(3.0), Fixed::ZERO),
        shape: Some(BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into()),
        ..Default::default()
    };
    a.create_body(&settings);
    b.create_body(&settings);
    let _ = b.create_static_compound(&[box_child(Fixed::ZERO)]);
    for _ in 0..30 {
        a.step();
        b.step();
    }
    assert_eq!(a.state_hash(), b.state_hash());
}
