//! Блок 3 аудита: стабильный порядок пар и инвалидация кэша при смене формы.

use fulcrum::{
    BodyCreationSettings, BoxShape, CollisionGroup, Fixed, MotionType, PhysicsSystem, Quat, Shape,
    SphereShape, Vec3,
};

fn settings(motion: MotionType, x: f64, shape: Shape) -> BodyCreationSettings {
    BodyCreationSettings {
        motion_type: motion,
        position: Vec3::new(Fixed::from_f64(x), Fixed::ZERO, Fixed::ZERO),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        shape,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    }
}

#[test]
fn pair_order_survives_slot_reuse() {
    let mut world = PhysicsSystem::new();
    let old = world.create_body(&settings(MotionType::Dynamic, 0.0, SphereShape::new(Fixed::ONE).into()));
    let other = world.create_body(&settings(MotionType::Dynamic, 1.0, SphereShape::new(Fixed::ONE).into()));
    world.destroy_body(old);
    let reused = world.create_body(&settings(MotionType::Dynamic, 0.0, SphereShape::new(Fixed::ONE).into()));

    let mut pairs = Vec::new();
    world.collect_pairs(&mut pairs);
    assert!(pairs.iter().any(|pair| pair.a == reused && pair.b == other || pair.a == other && pair.b == reused));
    let pair = pairs.iter().find(|pair| pair.a == reused || pair.b == reused).unwrap();
    assert_eq!(pair.a.index(), 0, "индекс слота важнее generation в каноническом порядке");
    assert_eq!(pair.a, reused);
}

#[test]
fn notify_shape_changed_recomputes_bounds_and_drops_cache() {
    let mut world = PhysicsSystem::new();
    let a = world.create_body(&settings(MotionType::Dynamic, 0.0, SphereShape::new(Fixed::ONE).into()));
    let b = world.create_body(&settings(MotionType::Dynamic, 0.5, SphereShape::new(Fixed::ONE).into()));
    world.step();
    assert!(world.contacts.cache_len() > 0, "после шага кэш контактов должен быть заполнен");

    world.bodies.get_mut(a).shape = BoxShape::new(Vec3::splat(Fixed::from_f64(0.1))).into();
    world.notify_shape_changed(a);
    assert_eq!(world.contacts.cache_len(), 0, "смена формы инвалидирует warm-start");
    let bounds = world.bodies.get(a).world_bounds;
    assert!(bounds.max.x <= Fixed::from_f64(0.1), "bounds должны соответствовать новой форме");
    let _ = b;
}
