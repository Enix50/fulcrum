//! Фаза 4: общий support-путь для капсул. Аналитические fast-path кубов
//! и сфер не должны влиять на их golden-хеши (проверяются другими тестами).

use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BodyId, BoxShape, CapsuleShape, Fixed, MotionType, PhysicsSystem,
    PlaneShape, Quat, Shape, ShapeType, SphereShape, Vec3,
};

fn add(world: &mut PhysicsSystem, motion: MotionType, y: f64, shape: Shape) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: motion,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::ZERO),
        mass: if motion == MotionType::Dynamic { Fixed::ONE } else { Fixed::ZERO },
        shape: shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn capsule(world: &mut PhysicsSystem, motion: MotionType, y: f64) -> BodyId {
    add(world, motion, y, CapsuleShape::new(Fixed::HALF, Fixed::HALF).into())
}

fn box_body(world: &mut PhysicsSystem, motion: MotionType, y: f64) -> BodyId {
    add(world, motion, y, BoxShape::new(Vec3::splat(Fixed::ONE)).into())
}

fn sphere(world: &mut PhysicsSystem, motion: MotionType, y: f64) -> BodyId {
    add(world, motion, y, SphereShape::new(Fixed::ONE).into())
}

fn capsule_at(world: &mut PhysicsSystem, x: f64, y: f64) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: CapsuleShape::new(Fixed::HALF, Fixed::HALF).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

/// Капсула, повёрнутая осью вдоль X: в поперечном сечении — круг радиуса 0.5.
fn capsule_log(world: &mut PhysicsSystem, y: f64, z: f64) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::from_f64(z)),
        rotation: Quat::from_axis_angle(
            Vec3::axis_z(),
            Fixed::from_f64(core::f64::consts::FRAC_PI_2),
        ),
        mass: Fixed::ONE,
        shape: CapsuleShape::new(Fixed::HALF, Fixed::HALF).into(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn plane(world: &mut PhysicsSystem) -> BodyId {
    add(
        world,
        MotionType::Static,
        0.0,
        PlaneShape::ground(Fixed::ZERO, Fixed::from_int(100)).into(),
    )
}

#[test]
fn dispatch_covers_every_capsule_pair() {
    let mut world = PhysicsSystem::new();
    let cap = capsule(&mut world, MotionType::Dynamic, 0.8);
    let cap2 = capsule(&mut world, MotionType::Dynamic, 1.5);
    let bx = box_body(&mut world, MotionType::Dynamic, 0.0);
    let sph = sphere(&mut world, MotionType::Dynamic, 1.2);
    let ground = plane(&mut world);
    let pairs = [
        (ShapeType::Capsule, ShapeType::Capsule, cap, cap2),
        (ShapeType::Capsule, ShapeType::Box, cap, bx),
        (ShapeType::Box, ShapeType::Capsule, bx, cap),
        (ShapeType::Capsule, ShapeType::Sphere, cap, sph),
        (ShapeType::Sphere, ShapeType::Capsule, sph, cap),
        (ShapeType::Capsule, ShapeType::Plane, cap, ground),
        (ShapeType::Plane, ShapeType::Capsule, ground, cap),
    ];
    for (ta, tb, a, b) in pairs {
        let (ba, bb) = (world.bodies.get(a), world.bodies.get(b));
        assert_eq!(ba.shape.shape_type(), ta);
        assert_eq!(bb.shape.shape_type(), tb);
        let m = world
            .dispatch
            .collide(ba, bb)
            .unwrap_or_else(|| panic!("пара {ta:?}/{tb:?} не дала многообразие"));
        assert_eq!((m.a, m.b), (a, b));
        assert!(!m.points.is_empty(), "пустое многообразие {ta:?}/{tb:?}");
        assert!(m.points.iter().all(|p| p.penetration > Fixed::ZERO));
        assert!(m.normal.length_squared() > Fixed::ZERO);
    }
}

#[test]
fn capsule_rests_on_plane() {
    fulcrum::prim::reset_overflow_count();
    let mut world = PhysicsSystem::new();
    plane(&mut world);
    let cap = capsule(&mut world, MotionType::Dynamic, 2.0);
    for _ in 0..300 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);
    let y = world.bodies.get(cap).position.y.to_f64();
    // Половина отрезка + радиус: нижняя шапка касается плоскости.
    assert!((y - 1.0).abs() < 0.05, "капсула не стоит на плоскости: y={y}");
}

#[test]
fn capsule_rests_on_box() {
    let mut world = PhysicsSystem::new();
    let bx = box_body(&mut world, MotionType::Static, 0.0);
    let cap = capsule(&mut world, MotionType::Dynamic, 2.5);
    for _ in 0..300 {
        world.step();
    }
    let y = world.bodies.get(cap).position.y.to_f64();
    let by = world.bodies.get(bx).position.y.to_f64();
    assert!(
        (y - by - 2.0).abs() < 0.1,
        "капсула не стоит на кубе: y={y}, box={by}"
    );
}

#[test]
fn capsule_rests_on_sphere() {
    let mut world = PhysicsSystem::new();
    sphere(&mut world, MotionType::Static, 0.0);
    let cap = capsule(&mut world, MotionType::Dynamic, 2.6);
    for _ in 0..300 {
        world.step();
    }
    let y = world.bodies.get(cap).position.y.to_f64();
    // Сфера radius=1 + полувысота 0.5 + радиус шапки 0.5.
    assert!((y - 2.0).abs() < 0.05, "капсула не стоит на сфере: y={y}");
}

#[test]
fn capsule_rests_on_capsule() {
    let mut world = PhysicsSystem::new();
    capsule(&mut world, MotionType::Static, 0.0);
    let top = capsule(&mut world, MotionType::Dynamic, 3.0);
    for _ in 0..300 {
        world.step();
    }
    let y = world.bodies.get(top).position.y.to_f64();
    // Полувысота 0.5 + радиус 0.5 с каждой стороны: центры на расстоянии 2.0.
    assert!((y - 2.0).abs() < 0.05, "капсула не стоит на капсуле: y={y}");
}

#[test]
fn capsule_stack_is_stable() {
    fulcrum::prim::reset_overflow_count();
    let mut world = PhysicsSystem::new();
    plane(&mut world);
    let ids = [
        capsule_at(&mut world, 0.0, 1.0),
        capsule_at(&mut world, 0.0, 3.0),
        capsule_at(&mut world, 0.0, 5.0),
        capsule_at(&mut world, 0.0, 7.0),
    ];
    for _ in 0..600 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);
    for (i, id) in ids.iter().enumerate() {
        let y = world.bodies.get(*id).position.y.to_f64();
        let expected = 1.0 + 2.0 * i as f64;
        assert!((y - expected).abs() < 0.1, "capsule[{i}] y={y}, ждали {expected}");
    }
}

#[test]
fn capsule_pyramid_holds() {
    fulcrum::prim::reset_overflow_count();
    let mut world = PhysicsSystem::new();
    plane(&mut world);
    // Два нижних «бревна» касаются; верхнее лежит в их пазу.
    let bottom = [capsule_log(&mut world, 0.5, -0.5), capsule_log(&mut world, 0.5, 0.5)];
    let top = capsule_log(&mut world, 0.5 + 3.0f64.sqrt() / 2.0, 0.0);
    for _ in 0..600 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);
    for (i, id) in bottom.iter().enumerate() {
        let b = world.bodies.get(*id);
        let z = b.position.z.to_f64();
        let expected = if i == 0 { -0.5 } else { 0.5 };
        assert!((z - expected).abs() < 0.15, "нижнее бревно уехало: z={z}");
        assert!(b.position.y.to_f64() > 0.35, "нижнее бревно провалилось в пол");
    }
    let top_body = world.bodies.get(top);
    assert!(top_body.position.y.to_f64() > 1.15, "верхнее бревно упало");
}

#[test]
fn capsule_pair_is_bit_deterministic() {
    let chain = || {
        let mut world = PhysicsSystem::new();
        plane(&mut world);
        capsule(&mut world, MotionType::Dynamic, 1.0);
        capsule(&mut world, MotionType::Dynamic, 3.0);
        let mut hashes = Vec::new();
        for step in 0..200 {
            world.step();
            if step % 20 == 0 {
                hashes.push(world.state_hash());
            }
        }
        hashes
    };
    assert_eq!(chain(), chain(), "два прогона капсул разошлись по битам");
}
