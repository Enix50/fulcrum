//! Фаза 2: контрольные величины, один раз прогоняемые в Jolt и запекаемые здесь.
//! Источник — `jolt-ffi` (Jolt PhysicsSystem::Update, dt = 1/60, Rocket blast default settings).
//! f64 в тесте — эталон сравнения, а не второй бэкенд движка.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{BodyCreationSettings, BoxShape, Fixed, MotionType, PhysicsSystem, Vec3};

/// Jolt: свободное падение ящика 1×1×1 из y = 1, гравитация −9.81, затухание 0.05.
/// Расхождение с Q48.16 — субмиллиметровое до шага 120, затем до 3 мм за счёт
/// f32-накопления в Jolt; допуск 5 мм.
const JOLT_FREE_FALL: [(u32, f64); 6] = [
    (0, 1.0),
    (30, -0.255929708),
    (60, -3.901912689),
    (90, -9.878911972),
    (120, -18.129346848),
    (150, -28.597068787),
];

/// Jolt: тот же ящик над статичным ящиком 12×1×12 с верхней гранью y = −0.5.
/// Jolt держит slop 2 см, поэтому в тесте выставляем тот же slop.
const JOLT_RESTING_Y: f64 = -0.02;

fn falling_box(with_ground: bool) -> (PhysicsSystem, fulcrum::BodyId) {
    let mut world = PhysicsSystem::new();
    if with_ground {
        let ground = world.create_body(&BodyCreationSettings {
            motion_type: MotionType::Static,
            position: Vec3::new(Fixed::ZERO, Fixed::from_f64(-1.0), Fixed::ZERO),
            shape: BoxShape::new(Vec3::new(
                Fixed::from_int(6),
                Fixed::from_f64(0.5),
                Fixed::from_int(6),
            )).into(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            mass: Fixed::ONE,
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
        let _ = ground;
    }
    let id = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO),
        shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });
    (world, id)
}

#[test]
fn free_fall_stays_within_jolt_tolerance() {
    let (mut world, id) = falling_box(false);
    let mut step = 0;
    for &(tick, expected) in &JOLT_FREE_FALL {
        while step < tick {
            world.step();
            step += 1;
        }
        let y = world.bodies.get(id).position.y.to_f64();
        assert!(
            (y - expected).abs() < 0.005,
            "шаг {tick}: fulcrum y={y}, Jolt y={expected}"
        );
    }
}

#[test]
fn resting_contact_matches_jolt_within_a_millimeter() {
    let (mut world, id) = falling_box(true);
    // Настройки Jolt по умолчанию: slop 2 см, 10 velocity-шагов, трение 0.2.
    world.settings.contact.slop = Fixed::from_f64(0.02);
    world.settings.contact.iterations = 10;
    world.settings.contact.friction = Fixed::from_f64(0.2);
    for _ in 0..180 {
        world.step();
    }
    let y = world.bodies.get(id).position.y.to_f64();
    assert!(
        (y - JOLT_RESTING_Y).abs() < 0.001,
        "fulcrum y={y}, Jolt y={JOLT_RESTING_Y}"
    );
}
