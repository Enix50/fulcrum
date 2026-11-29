use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BoxShape, Fixed, MotionType, PhysicsSystem, PlaneShape, Shape,
    ShapeType, SphereShape, Vec3,
};

fn add(
    world: &mut PhysicsSystem,
    motion: MotionType,
    position: Vec3,
    shape: Shape,
) -> fulcrum::BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: motion,
        position,
        mass: Fixed::ONE,
        shape: shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn box_body(world: &mut PhysicsSystem, motion: MotionType, x: f64, y: f64) -> fulcrum::BodyId {
    add(
        world,
        motion,
        Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::ZERO),
        BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
    )
}

fn sphere(world: &mut PhysicsSystem, motion: MotionType, x: f64, y: f64) -> fulcrum::BodyId {
    add(
        world,
        motion,
        Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::ZERO),
        SphereShape::new(Fixed::ONE).into(),
    )
}

fn plane(world: &mut PhysicsSystem) -> fulcrum::BodyId {
    add(
        world,
        MotionType::Static,
        Vec3::zero(),
        PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
    )
}

#[test]
fn dispatch_covers_every_registered_pair() {
    let mut world = PhysicsSystem::new();
    let pairs = [
        (ShapeType::Box, ShapeType::Box, box_body(&mut world, MotionType::Dynamic, 0.5, 0.0), box_body(&mut world, MotionType::Dynamic, 0.0, 0.0)),
        (ShapeType::Sphere, ShapeType::Sphere, sphere(&mut world, MotionType::Dynamic, 1.0, 0.0), sphere(&mut world, MotionType::Dynamic, 0.0, 0.0)),
        (ShapeType::Sphere, ShapeType::Box, sphere(&mut world, MotionType::Dynamic, 0.0, 1.5), box_body(&mut world, MotionType::Dynamic, 0.0, 0.0)),
        (ShapeType::Box, ShapeType::Sphere, box_body(&mut world, MotionType::Dynamic, 0.0, 0.0), sphere(&mut world, MotionType::Dynamic, 0.0, 1.5)),
        (ShapeType::Sphere, ShapeType::Plane, sphere(&mut world, MotionType::Dynamic, 0.0, 0.5), plane(&mut world)),
        (ShapeType::Plane, ShapeType::Sphere, plane(&mut world), sphere(&mut world, MotionType::Dynamic, 0.0, 0.5)),
        (ShapeType::Box, ShapeType::Plane, box_body(&mut world, MotionType::Dynamic, 0.0, 0.5), plane(&mut world)),
        (ShapeType::Plane, ShapeType::Box, plane(&mut world), box_body(&mut world, MotionType::Dynamic, 0.0, 0.5)),
    ];
    for (ta, tb, a, b) in pairs {
        let (ba, bb) = (world.bodies.get(a), world.bodies.get(b));
        assert_eq!(ba.shape.shape_type(), ta);
        assert_eq!(bb.shape.shape_type(), tb);
        let m = world.dispatch.collide(ba, bb).unwrap_or_else(|| panic!("para {ta:?}/{tb:?} не дала многообразие"));
        assert_eq!((m.a, m.b), (a, b));
        assert!(!m.points.is_empty(), "пустое многообразие {ta:?}/{tb:?}");
        assert!(m.points.iter().all(|p| p.penetration > Fixed::ZERO));
    }
}

#[test]
fn sphere_rests_on_plane_without_falling_through() {
    fulcrum::prim::reset_overflow_count();
    let mut world = PhysicsSystem::new();
    let ground = plane(&mut world);
    let ball = sphere(&mut world, MotionType::Dynamic, 0.0, 2.0);
    world.bodies.get_mut(ball).shape = SphereShape::new(Fixed::from_f64(0.5)).into();
    for _ in 0..300 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);
    let y = world.bodies.get(ball).position.y.to_f64();
    assert!((y - 0.5).abs() < 0.05, "шар не resting на плоскости: y={y}");
    let _ = ground;
}
