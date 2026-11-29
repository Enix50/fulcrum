use fulcrum::Quat;
use fulcrum::{
    AcceptAllBroadPhaseLayerFilter, AnyHitCollector, BodyCreationSettings, BodyFilter, BoxShape,
    BroadPhaseLayer, BroadPhaseLayerFilter, ClosestHitCollector, CollisionGroup, Fixed,
    MotionType, ObjectLayerFilter, PhysicsSystem, PlaneShape, Ray, Shape, SphereShape, Vec3,
};
use fulcrum::hash::StableHash;

fn add_in(world: &mut PhysicsSystem, z: f64, layer: u16, shape: Shape) -> fulcrum::BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        position: Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_f64(z)),
        shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: layer,
        collision_group: CollisionGroup::INVALID,
    })
}

fn add(world: &mut PhysicsSystem, z: f64, shape: Shape) -> fulcrum::BodyId {
    add_in(world, z, 0, shape)
}

fn forward_ray() -> Ray {
    Ray::new(
        Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(10)),
        -Vec3::axis_z(),
        Fixed::from_int(20),
    )
}

#[test]
fn closest_hit_picks_nearer_sphere() {
    let mut world = PhysicsSystem::new();
    add(&mut world, 5.0, SphereShape::new(Fixed::ONE).into());
    let near = add(&mut world, 7.0, SphereShape::new(Fixed::ONE).into());
    let ray = Ray::new(
        Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(10)),
        -Vec3::axis_z(),
        Fixed::from_int(20),
    );
    let mut closest = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut closest));
    let hit = closest.hit.unwrap();
    assert_eq!(hit.body, near);
    assert_eq!(hit.distance, Fixed::from_int(2));
    assert_eq!(hit.point, Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(8)));
    assert_eq!(hit.normal, Vec3::axis_z());
}

#[test]
fn any_hit_stops_walk() {
    let mut world = PhysicsSystem::new();
    add(&mut world, 5.0, BoxShape::new(Vec3::splat(Fixed::ONE)).into());
    add(&mut world, 2.0, BoxShape::new(Vec3::splat(Fixed::ONE)).into());
    let ray = Ray::new(
        Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_int(10)),
        -Vec3::axis_z(),
        Fixed::from_int(20),
    );
    let mut any = AnyHitCollector::default();
    assert!(!world.cast_ray(ray, &mut any), "Collector должен остановить обход");
    assert!(any.hit.is_some());
}

#[test]
fn plane_ray_result_is_bit_stable() {
    let hash_hit = || {
        let mut world = PhysicsSystem::new();
        world.create_body(&BodyCreationSettings {
            motion_type: MotionType::Static,
            shape: PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            mass: Fixed::ONE,
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
        let ray = Ray::new(
            Vec3::new(Fixed::ZERO, Fixed::from_int(3), Fixed::ZERO),
            -Vec3::axis_y(),
            Fixed::from_int(10),
        );
        let mut closest = ClosestHitCollector::default();
        world.cast_ray(ray, &mut closest);
        let mut h = 0xcbf2_9ce4_8422_2325;
        closest.hit.unwrap().stable_hash(&mut h);
        h
    };
    assert_eq!(hash_hit(), hash_hit());
}

#[test]
fn any_hit_returns_nearest_body_not_first_slot() {
    let mut world = PhysicsSystem::new();
    let far = add(&mut world, 2.0, SphereShape::new(Fixed::ONE).into());
    let near = add(&mut world, 7.0, SphereShape::new(Fixed::ONE).into());

    let mut any = AnyHitCollector::default();
    assert!(!world.cast_ray(forward_ray(), &mut any));
    let hit = any.hit.expect("AnyHit должен вернуть попадание");
    assert_eq!(hit.body, near, "ближайшее тело создано вторым слотом");
    assert_ne!(hit.body, far);
    assert_eq!(hit.distance, Fixed::from_int(2));
}

#[test]
fn ray_query_filters_apply_before_shape_cast() {
    struct OnlyLayerSeven;
    impl ObjectLayerFilter for OnlyLayerSeven {
        fn should_collide(&self, layer: u16) -> bool { layer == 7 }
    }

    struct NoStatic;
    impl BroadPhaseLayerFilter for NoStatic {
        fn should_collide(&self, layer: BroadPhaseLayer) -> bool { layer != BroadPhaseLayer::Static }
    }

    struct DenyBody(fulcrum::BodyId);
    impl BodyFilter for DenyBody {
        fn should_collide(&self, id: fulcrum::BodyId) -> bool { id != self.0 }
    }

    let mut world = PhysicsSystem::new();
    let layer_zero = add(&mut world, 7.0, SphereShape::new(Fixed::ONE).into());
    let layer_seven = add_in(&mut world, 7.0, 7, SphereShape::new(Fixed::ONE).into());

    let mut by_layer = ClosestHitCollector::default();
    world.cast_ray_filtered(
        forward_ray(),
        &OnlyLayerSeven,
        &AcceptAllBroadPhaseLayerFilter,
        &fulcrum::AcceptAllBodyFilter,
        &mut by_layer,
    );
    assert_eq!(by_layer.hit.unwrap().body, layer_seven);

    let mut none = ClosestHitCollector::default();
    world.cast_ray_filtered(
        forward_ray(),
        &fulcrum::AcceptAllObjectLayerFilter,
        &NoStatic,
        &fulcrum::AcceptAllBodyFilter,
        &mut none,
    );
    assert!(none.hit.is_none(), "static-деревья отсекаются фильтром запроса");

    let mut by_body = ClosestHitCollector::default();
    world.cast_ray_filtered(
        forward_ray(),
        &fulcrum::AcceptAllObjectLayerFilter,
        &AcceptAllBroadPhaseLayerFilter,
        &DenyBody(layer_seven),
        &mut by_body,
    );
    assert_eq!(by_body.hit.map(|h| h.body), Some(layer_zero), "отфильтрованное тело не попадает в cast");
    let _ = layer_zero;
}

#[test]
fn ray_new_validates_direction_and_distance() {
    assert!(std::panic::catch_unwind(|| Ray::new(
        Vec3::zero(),
        Vec3::new(Fixed::from_int(2), Fixed::ZERO, Fixed::ZERO),
        Fixed::ONE,
    )).is_err());
    assert!(std::panic::catch_unwind(|| Ray::new(
        Vec3::zero(), Vec3::axis_z(), Fixed::from_int(-1)
    )).is_err());
}
