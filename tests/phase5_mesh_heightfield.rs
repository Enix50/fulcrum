//! Фаза 5: mesh и height field в контактном пути и ray cast.
//! Jolt 5.5.1: обе формы статичные, узкая фаза — convex/sphere против
//! triangles; sub-ID triangle стабилен, пока store не перестраивается.

use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BodyId, BoxShape, ClosestHitCollector, CompoundChild, Fixed, MeshShape,
    MeshTriangle, MotionType, PhysicsSystem, Quat, Ray, Shape, SphereShape, SubShapeId, Vec3,
};

const STEPS: usize = 300;

fn mesh_floor(world: &mut PhysicsSystem) -> MeshShape {
    let h = Fixed::from_int(2);
    let p00 = Vec3::new(-h, Fixed::ZERO, -h);
    let p10 = Vec3::new(h, Fixed::ZERO, -h);
    let p11 = Vec3::new(h, Fixed::ZERO, h);
    let p01 = Vec3::new(-h, Fixed::ZERO, h);
    // обе triangles смотрят вверх по локальной Y
    world.create_mesh(&[
        MeshTriangle::new(p00, p11, p10),
        MeshTriangle::new(p00, p01, p11),
    ])
}

fn flat_field(world: &mut PhysicsSystem) -> fulcrum::HeightFieldShape {
    let heights = vec![Fixed::ZERO; 9];
    world.create_height_field(
        3,
        3,
        &heights,
        Vec3::new(-Fixed::ONE, Fixed::ZERO, -Fixed::ONE),
        Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ONE),
    )
}

fn static_body(world: &mut PhysicsSystem, shape: Shape) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        shape: shape,
        position: Vec3::zero(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn dynamic_body(world: &mut PhysicsSystem, shape: Shape, y: Fixed) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, y, Fixed::ZERO),
        mass: Fixed::ONE,
        shape: shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

#[test]
fn box_rests_on_mesh_triangles() {
    fn run() -> (u64, f64, Vec<SubShapeId>) {
        fulcrum::prim::reset_overflow_count();
        let mut world = PhysicsSystem::new();
        let mesh = mesh_floor(&mut world);
        let floor = static_body(&mut world, mesh.into());
        let box_id = dynamic_body(
            &mut world,
            BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
            Fixed::ONE,
        );

        let mut sub_ids = Vec::new();
        for step in 0..STEPS {
            world.step();
            if step == 20 {
                for m in world.collect_manifolds() {
                    if m.a == box_id || m.b == box_id {
                        let sub = if m.a == floor { m.sub_a } else { m.sub_b };
                        sub_ids.push(sub);
                    }
                }
            }
        }
        assert_eq!(fulcrum::prim::overflow_count(), 0);
        (world.state_hash(), world.bodies.get(box_id).position.y.to_f64(), sub_ids)
    }

    let (hash_a, y_a, ids_a) = run();
    let (hash_b, y_b, ids_b) = run();
    assert_eq!(hash_a, hash_b);
    assert_eq!(ids_a, ids_b);
    assert!(!ids_a.is_empty(), "mesh не дал контактов");
    assert!(
        ids_a.iter().all(|id| id.raw() <= 1),
        "должны прийти sub-ID двух triangles"
    );
    assert!((y_a - 0.5).abs() < 3e-3, "куб должен лежать на mesh, y={y_a}");
    assert!((y_a - y_b).abs() < 1e-9);
}

#[test]
fn sphere_rests_on_flat_height_field() {
    let mut world = PhysicsSystem::new();
    let field = flat_field(&mut world);
    let floor = static_body(&mut world, field.into());
    // (0.75, 0.25) лежит внутри ячейки (1,1) и вне общей диагонали triangles.
    let sphere = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(
            Fixed::from_f64(0.75),
            Fixed::from_f64(0.45),
            Fixed::from_f64(0.25),
        ),
        mass: Fixed::ONE,
        shape: SphereShape::new(Fixed::from_f64(0.5)).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });
    let sub = sub_id_of_pair(&world, floor, sphere);
    for _ in 0..STEPS {
        world.step();
    }
    let y = world.bodies.get(sphere).position.y.to_f64();
    assert!((y - 0.5).abs() < 3e-3, "сфера должна лежать на height field, y={y}");
    assert_eq!(field.sub_id_bits(), 9);
    assert_eq!(field.cell_sub_id(1, 1, 0).raw(), 8);
    assert_eq!(field.cell_sub_id(1, 1, 1).raw(), 9);
    // Сфера перекрывает границу соседних ячеек, поэтому конкретная ячейка
    // контакта не фиксируется; важен стабильный ненулевой sub-ID triangle.
    assert!(!sub.is_empty());
}

fn sub_id_of_pair(world: &PhysicsSystem, floor: BodyId, other: BodyId) -> SubShapeId {
    world
        .collect_manifolds()
        .into_iter()
        .find(|m| (m.a == floor && m.b == other) || (m.b == floor && m.a == other))
        .map(|m| if m.a == floor { m.sub_a } else { m.sub_b })
        .expect("контакт с поверхностью")
}

#[test]
fn ray_cast_reports_stable_triangle_ids() {
    let mut world = PhysicsSystem::new();
    let mesh = mesh_floor(&mut world);
    let _floor = static_body(&mut world, mesh.into());
    // Точка вне диагонали: попадание в конкретный triangle не зависит от tie-break.
    let ray = Ray::new(
        Vec3::new(Fixed::from_f64(0.75), Fixed::from_int(2), Fixed::from_f64(0.25)),
        -Vec3::axis_y(),
        Fixed::from_int(10),
    );
    let mut mesh_hit = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut mesh_hit));
    let hit = mesh_hit.hit.expect("hit mesh");
    assert!((hit.distance.to_f64() - 2.0).abs() < 1e-6);
    assert_eq!(hit.normal, Vec3::axis_y());
    assert_eq!(hit.sub_shape_id, world.meshes.triangles_of(mesh)[0].sub_id);

    let mut field_world = PhysicsSystem::new();
    let field = flat_field(&mut field_world);
    let _field_body = static_body(&mut field_world, field.into());
    let mut field_hit = ClosestHitCollector::default();
    assert!(field_world.cast_ray(ray, &mut field_hit));
    let hit = field_hit.hit.expect("hit height field");
    assert_eq!(hit.sub_shape_id.raw(), 9, "cell (1,1), triangle 1");
}

#[test]
fn mesh_ignores_backface_contacts() {
    let mut world = PhysicsSystem::new();
    let mesh = mesh_floor(&mut world);
    let floor = static_body(&mut world, mesh.into());
    let sphere = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(
            Fixed::from_f64(0.75),
            Fixed::from_f64(-0.45),
            Fixed::from_f64(0.25),
        ),
        mass: Fixed::ONE,
        shape: SphereShape::new(Fixed::from_f64(0.5)).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });

    world.step();
    let contacts = world
        .collect_manifolds()
        .into_iter()
        .any(|m| (m.a == floor && m.b == sphere) || (m.b == floor && m.a == sphere));
    assert!(!contacts, "сфера под полом не должна получать контакт с backface");
    for _ in 0..19 {
        world.step();
    }
    assert!(world.bodies.get(sphere).position.y.to_f64() < -1.0);
}

#[test]
fn ray_ignores_surface_backfaces() {
    let up = Ray::new(
        Vec3::new(Fixed::from_f64(0.75), Fixed::from_int(-2), Fixed::from_f64(0.25)),
        Vec3::axis_y(),
        Fixed::from_int(10),
    );

    let mut world = PhysicsSystem::new();
    let mesh = mesh_floor(&mut world);
    let _floor = static_body(&mut world, mesh.into());
    let mut mesh_hit = ClosestHitCollector::default();
    assert!(world.cast_ray(up, &mut mesh_hit));
    assert!(mesh_hit.hit.is_none(), "луч снизу не должен бить в backface mesh");

    let mut field_world = PhysicsSystem::new();
    let field = flat_field(&mut field_world);
    let _field_body = static_body(&mut field_world, field.into());
    let mut field_hit = ClosestHitCollector::default();
    assert!(field_world.cast_ray(up, &mut field_hit));
    assert!(field_hit.hit.is_none(), "луч снизу не должен бить в backface height field");
}

#[test]
fn mesh_child_inside_compound_keeps_both_path_bits() {
    let mut world = PhysicsSystem::new();
    let mesh = mesh_floor(&mut world);
    let children = [
        CompoundChild::new(mesh.into(), Vec3::zero(), Quat::identity()),
        CompoundChild::new(
            BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
            Vec3::new(Fixed::from_int(10), Fixed::ZERO, Fixed::ZERO),
            Quat::identity(),
        ),
    ];
    let compound_handle = world.create_static_compound(&children);
    let compound = static_body(&mut world, compound_handle.into());
    let box_id = dynamic_body(
        &mut world,
        BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
        Fixed::from_f64(0.45),
    );

    let sub = sub_id_of_pair(&world, compound, box_id);
    assert!(!sub.is_empty());
    assert_eq!(sub.raw() & 1, 0, "младший бит — индекс ребёнка 0");
    assert!(sub.raw() >> 1 <= 1, "следующий бит — индекс triangle");

    let ray = Ray::new(
        Vec3::new(Fixed::from_f64(1.5), Fixed::from_int(2), Fixed::from_f64(0.5)),
        -Vec3::axis_y(),
        Fixed::from_int(10),
    );
    let mut hit = ClosestHitCollector::default();
    assert!(world.cast_ray(ray, &mut hit));
    let hit = hit.hit.expect("hit compound child");
    assert_eq!(hit.body, compound);
    assert!(!hit.sub_shape_id.is_empty());
    assert_eq!(hit.sub_shape_id.raw() & 1, 0);
    assert!(hit.sub_shape_id.raw() >> 1 <= 1);
}
