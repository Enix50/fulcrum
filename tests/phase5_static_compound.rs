//! Первый срез Фазы 5: `StaticCompoundShape` как Copy-хендл в store.
//! Проверяем геометрию и дискриминант, не трогая контактный путь — старые
//! golden-сцены обязаны остаться бит-в-бит прежними.

use fulcrum::CollisionGroup;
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
        shape: handle.into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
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
        shape: BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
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

use fulcrum::{BodyId, ContactManifold, SphereShape, SubShapeId};

fn dynamic_sphere(world: &mut PhysicsSystem, x: Fixed) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(x, Fixed::from_f64(0.9), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: SphereShape::new(Fixed::from_f64(0.5)).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn static_compound(world: &mut PhysicsSystem) -> BodyId {
    let handle = world.create_static_compound(&[box_child(-Fixed::ONE), box_child(Fixed::ONE)]);
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        shape: handle.into(),
        position: Vec3::zero(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

/// Compound — первая сторона: нормаль от ребёнка к шару, ID ребёнка в `sub_a`.
#[test]
fn compound_collides_with_dynamic_sphere_on_selected_child() {
    let mut world = PhysicsSystem::new();
    let compound = static_compound(&mut world);
    let sphere = dynamic_sphere(&mut world, Fixed::ONE);

    let manifolds = world.collect_manifolds();
    let m = manifolds.iter().find(|m| m.a == compound && m.b == sphere).expect("контакт");
    assert_eq!(m.sub_a.raw(), 1);
    assert_eq!(m.sub_b, SubShapeId::EMPTY);
    assert!(m.normal.y > Fixed::ZERO, "нормаль должна идти от куба к шару");
    assert!((m.points[0].position.y.to_f64() - 0.5).abs() < 1e-6);
    assert!((m.points[0].penetration.to_f64() - 0.1).abs() < 1e-4);
}

/// Swap не должен подменять геометрию: только ids и нормаль меняются местами.
#[test]
fn swapped_compound_pair_keeps_child_on_correct_side() {
    let mut world = PhysicsSystem::new();
    let sphere = dynamic_sphere(&mut world, Fixed::ONE);
    let compound = static_compound(&mut world);

    // Канон блока 3 ставит static первым независимо от порядка создания,
    // поэтому swap-путь проверяем напрямую через dispatch.
    let dispatch = fulcrum::CollisionDispatch::new();
    let manifolds = dispatch.collide_all(&world.compounds, world.bodies.get(sphere), world.bodies.get(compound));
    let m = manifolds.into_iter().next().expect("контакт");
    assert_eq!(m.sub_a, SubShapeId::EMPTY);
    assert_eq!(m.sub_b.raw(), 1);
    assert!(m.normal.y < Fixed::ZERO, "нормаль должна идти от шара к кубу");
    assert!((m.points[0].position.y.to_f64() - 0.5).abs() < 1e-6);
    assert!((m.points[0].penetration.to_f64() - 0.1).abs() < 1e-4);
}

/// Ребёнок с ненулевым transform даёт ровно тот же контакт, что отдельное тело
/// с тем же мировым transform: compound-путь не пересчитывает геометрию вручную.
#[test]
fn compound_child_transform_matches_standalone_child() {
    let collide = |compound: bool| -> ContactManifold {
        let mut world = PhysicsSystem::new();
        let local = CompoundChild::new(
            BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
            Vec3::new(Fixed::from_f64(0.25), Fixed::ZERO, Fixed::ZERO),
            Quat::from_axis_angle(Vec3::axis_y(), Fixed::from_f64(0.3)),
        );
        let compound_position = Vec3::new(Fixed::ONE, Fixed::from_int(2), Fixed::ZERO);
        let compound_rotation = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(0.4));
        let shape_id = if compound {
            let handle = world.create_static_compound(&[local]);
            world.create_body(&BodyCreationSettings {
                motion_type: MotionType::Static,
                position: compound_position,
                rotation: compound_rotation,
                shape: handle.into(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                mass: Fixed::ONE,
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            })
        } else {
            world.create_body(&BodyCreationSettings {
                motion_type: MotionType::Static,
                position: local.world_position(compound_position, compound_rotation),
                rotation: local.world_rotation(compound_rotation),
                shape: local.shape,
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                mass: Fixed::ONE,
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            })
        };
        let child_position = local.world_position(compound_position, compound_rotation);
        let sphere = world.create_body(&BodyCreationSettings {
            motion_type: MotionType::Dynamic,
            position: child_position + Vec3::new(Fixed::ZERO, Fixed::from_f64(0.9), Fixed::ZERO),
            mass: Fixed::ONE,
            shape: SphereShape::new(Fixed::from_f64(0.5)).into(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
        world.collect_manifolds().into_iter()
            .find(|m| m.a == shape_id && m.b == sphere)
            .expect("контакт")
    };

    let via_compound = collide(true);
    let standalone = collide(false);
    assert_eq!(via_compound.sub_a.raw(), 0);
    let near = |a: Fixed, b: Fixed| (a.to_f64() - b.to_f64()).abs() < 1e-4;
    assert!(near(via_compound.normal.x, standalone.normal.x));
    assert!(near(via_compound.normal.y, standalone.normal.y));
    assert!(near(via_compound.normal.z, standalone.normal.z));
    assert_eq!(via_compound.points.len(), standalone.points.len());
    for (a, b) in via_compound.points.iter().zip(standalone.points.iter()) {
        assert!(near(a.position.x, b.position.x));
        assert!(near(a.position.y, b.position.y));
        assert!(near(a.position.z, b.position.z));
        assert!(near(a.penetration, b.penetration));
    }
}

/// Два ребёнка в одной паре не должны склеивать warm start: локальный кэш держит
/// импульсы раздельно, а прогон бит-детерминирован.
#[test]
fn multiple_children_emit_deterministic_manifolds() {
    fn run() -> (Vec<ContactManifold>, u64) {
        let mut world = PhysicsSystem::new();
        let handle = world.create_static_compound(&[box_child(Fixed::ZERO), box_child(Fixed::from_f64(1.2))]);
        let compound = world.create_body(&BodyCreationSettings {
            motion_type: MotionType::Static,
            shape: handle.into(),
            position: Vec3::zero(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            mass: Fixed::ONE,
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
        let box_id = world.create_body(&BodyCreationSettings {
            motion_type: MotionType::Dynamic,
            position: Vec3::new(Fixed::from_f64(0.6), Fixed::from_f64(0.9), Fixed::ZERO),
            mass: Fixed::ONE,
            shape: BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
        let manifolds = world.collect_manifolds().into_iter()
            .filter(|m| m.a == compound && m.b == box_id)
            .collect::<Vec<_>>();
        for _ in 0..60 {
            world.step();
        }
        (manifolds, world.state_hash())
    }

    let (manifolds, hash) = run();
    assert_eq!(manifolds.len(), 2, "два ребёнка должны дать два многообразия");
    assert_eq!(manifolds[0].sub_a.raw(), 0);
    assert_eq!(manifolds[1].sub_a.raw(), 1);
    assert_eq!(run().1, hash, "два прогона разошлись в битах");
}
