//! Фаза 5: ray cast через `StaticCompoundStore` по образцу Jolt 5.5.1.
//! Hit родителя несёт `sub_shape_id` ребёнка; кандидаты сортируются по входу
//! в AABB, поэтому `AnyHitCollector` получает ближайшую под-форму, а не первую
//! в порядке вставки.

use fulcrum::CollisionGroup;
use fulcrum::{
    AnyHitCollector, BodyCreationSettings, BoxShape, ClosestHitCollector, CompoundChild, Fixed,
    MotionType, PhysicsSystem, Quat, Ray, StaticCompoundStore, SubShapeId, Vec3,
};

fn box_child(x: Fixed, z: Fixed) -> CompoundChild {
    CompoundChild::new(
        BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
        Vec3::new(x, Fixed::ZERO, z),
        Quat::identity(),
    )
}

fn compound_world(children: &[CompoundChild], position: Vec3, rotation: Quat) -> PhysicsSystem {
    let mut world = PhysicsSystem::new();
    let handle = world.create_static_compound(children);
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        position,
        rotation,
        shape: handle.into(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });
    world
}

#[test]
fn compound_ray_hits_right_child_and_reports_sub_shape_id() {
    let world = compound_world(
        &[box_child(Fixed::from_int(-4), Fixed::ZERO), box_child(Fixed::from_int(4), Fixed::ZERO)],
        Vec3::zero(),
        Quat::identity(),
    );
    let ray = Ray::new(
        Vec3::new(Fixed::from_int(4), Fixed::from_int(5), Fixed::ZERO),
        -Vec3::axis_y(),
        Fixed::from_int(10),
    );
    let mut collector = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut collector));
    let hit = collector.hit.expect("луч должен попасть в ребёнка");
    assert_eq!(hit.sub_shape_id.raw(), 1);
    assert_eq!(hit.distance, Fixed::from_f64(4.5));
    assert_eq!(hit.point.y, Fixed::from_f64(0.5));
    assert_eq!(hit.normal, Vec3::axis_y());
}

#[test]
fn any_hit_gets_nearest_child_not_insertion_order() {
    // Сначала в store далёкий ребёнок, затем ближний: сортировка по entry
    // обязана выбрать ближнего даже для AnyHitCollector.
    let world = compound_world(
        &[box_child(Fixed::ZERO, Fixed::from_int(2)), box_child(Fixed::ZERO, Fixed::ZERO)],
        Vec3::zero(),
        Quat::identity(),
    );
    let ray = Ray::new(
        Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(-5)),
        Vec3::axis_z(),
        Fixed::from_int(10),
    );
    let mut collector = AnyHitCollector::default();
    assert!(!world.cast_ray(ray, &mut collector), "Any должен остановить обход");
    let hit = collector.hit.expect("луч должен попасть в ребёнка");
    assert_eq!(hit.sub_shape_id.raw(), 1);
    assert_eq!(hit.distance, Fixed::from_f64(4.5));
}

#[test]
fn compound_ray_follows_parent_transform() {
    let child = box_child(Fixed::ONE, Fixed::ZERO);
    let position = Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO);
    let rotation = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(0.5));
    let world = compound_world(&[child], position, rotation);
    let standalone_position = child.world_position(position, rotation);
    let standalone_rotation = child.world_rotation(rotation);

    let ray = Ray::new(
        standalone_position + Vec3::new(Fixed::ZERO, Fixed::from_int(5), Fixed::ZERO),
        -Vec3::axis_y(),
        Fixed::from_int(10),
    );
    let mut standalone_world = PhysicsSystem::new();
    standalone_world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        position: standalone_position,
        rotation: standalone_rotation,
        shape: child.shape,
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });
    let mut via_compound = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut via_compound));
    let mut via_standalone = ClosestHitCollector::default();
    assert!(standalone_world.cast_ray(ray, &mut via_standalone));

    let hit = via_compound.hit.expect("поворот ребёнка должен дать попадание");
    let expected = via_standalone.hit.expect("отдельное тело должно дать попадание");
    assert_eq!(hit.sub_shape_id.raw(), 0);
    assert!(expected.sub_shape_id.is_empty());
    assert_eq!(hit.distance, expected.distance);
    assert_eq!(hit.point, expected.point);
    assert_eq!(hit.normal, expected.normal);
}

#[test]
fn compound_ray_miss_leaves_collector_empty() {
    let store = StaticCompoundStore::new();
    assert!(store.is_empty());
    let world = compound_world(&[box_child(Fixed::ZERO, Fixed::ZERO)], Vec3::zero(), Quat::identity());
    let ray = Ray::new(
        Vec3::new(Fixed::from_int(5), Fixed::from_int(5), Fixed::ZERO),
        -Vec3::axis_y(),
        Fixed::from_int(10),
    );
    let mut collector = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut collector));
    assert!(collector.hit.is_none(), "луч вне compound не должен попадать");
    assert_eq!(SubShapeId::EMPTY.raw(), u32::MAX);
}
