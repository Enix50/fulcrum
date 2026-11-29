use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
    AnyHitCollector, BodyCreationSettings, BoxShape, ClosestHitCollector, Fixed,
    MotionType, PhysicsSystem, PlaneShape, Ray, Shape, SphereShape, Vec3,
};
use fulcrum::hash::StableHash;

fn add(world: &mut PhysicsSystem, z: f64, shape: Shape) -> fulcrum::BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        position: Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::from_f64(z)),
        shape: shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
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
