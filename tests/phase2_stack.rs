//! Фаза 2: контактный солвер, warm starting и острова на стопке ящиков.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::recorder::{SaveState, StateRecorder};
use fulcrum::{
    BodyCreationSettings, BodyId, BoxShape, Fixed, MotionType, PhysicsSystem, Vec3,
};

/// Guard битов стопки после 600 тиков (контроль детерминизма Фазы 2).
/// Блок 3 аудита сохранил это значение: канонический порядок пар теперь
/// устойчив на индексе слота, но по-прежнему ставит static первым, поэтому
/// физический путь стопки не изменился.
const STACK_GOLDEN: u64 = 12890699895363213650;
/// Guard битов пирамиды 10×10 после 600 тиков. Причина та же.
const PYRAMID_GOLDEN: u64 = 3275984812162854378;

fn add_box(
    world: &mut PhysicsSystem,
    motion: MotionType,
    y: f64,
    half: f64,
    mass: f64,
) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: motion,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::ZERO),
        rotation: fulcrum::Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::from_f64(mass),
        shape: BoxShape::new(Vec3::splat(Fixed::from_f64(half))).into(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn make_stack(count: usize) -> (PhysicsSystem, Vec<BodyId>) {
    let mut world = PhysicsSystem::new();
    let ground = add_box(&mut world, MotionType::Static, -1.0, 6.0, 0.0);
    let ground_body = world.bodies.get_mut(ground);
    ground_body.shape = BoxShape::new(Vec3::new(
        Fixed::from_int(6),
        Fixed::from_f64(0.5),
        Fixed::from_int(6),
    )).into();
    let mut ids = Vec::new();
    for i in 0..count {
        ids.push(add_box(&mut world, MotionType::Dynamic, i as f64, 0.5, 1.0));
    }
    (world, ids)
}

#[test]
fn stack_rests_without_drift_or_overflow() {
    fulcrum::prim::reset_overflow_count();
    let (mut world, ids) = make_stack(6);
    let mut max_cache = 0;
    for _ in 0..600 {
        world.step();
        max_cache = max_cache.max(world.contacts.cache_len());
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0, "переполнение в стопке");
    assert_eq!(world.state_hash(), STACK_GOLDEN, "биты стопки изменились");

    for (i, id) in ids.iter().enumerate() {
        let y = world.bodies.get(*id).position.y.to_f64();
        let expected = i as f64;
        assert!(
            (y - expected).abs() < 0.05,
            "ящик {i}: y={y}, ожидалось {expected}"
        );
    }
    assert!(max_cache >= ids.len(), "warm-start кэш должен был заполняться");
}

#[test]
fn stack_hash_is_bit_reproducible() {
    let chain = || {
        let (mut world, _) = make_stack(5);
        let mut chain = Vec::new();
        for step in 0..300 {
            world.step();
            if step % 25 == 0 {
                chain.push(world.state_hash());
            }
        }
        chain
    };
    assert_eq!(chain(), chain(), "два прогона стопки разошлись по битам");
}

fn add_pyramid(world: &mut PhysicsSystem) -> Vec<(BodyId, f64, f64)> {
    let ground = add_box(world, MotionType::Static, -1.0, 6.0, 0.0);
    world.bodies.get_mut(ground).shape = BoxShape::new(Vec3::new(
        Fixed::from_int(12),
        Fixed::from_f64(0.5),
        Fixed::from_int(12),
    )).into();
    let mut out = Vec::new();
    for row in 0..10 {
        let count = 10 - row;
        for col in 0..count {
            let x = col as f64 - (count - 1) as f64 / 2.0;
            let y = row as f64;
            let id = world.create_body(&BodyCreationSettings {
                motion_type: MotionType::Dynamic,
                position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::ZERO),
                mass: Fixed::ONE,
                shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
                rotation: Quat::identity(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                object_layer: 0,
                collision_group: CollisionGroup::INVALID,
            });
            out.push((id, x, y));
        }
    }
    out
}

#[test]
fn ten_row_pyramid_holds_for_ten_seconds() {
    fulcrum::prim::reset_overflow_count();
    let mut world = PhysicsSystem::new();
    let boxes = add_pyramid(&mut world);
    for _ in 0..600 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);

    let mut drifted = 0;
    for (id, x, y) in &boxes {
        let body = world.bodies.get(*id);
        let dx = (body.position.x.to_f64() - x).abs();
        let dy = (body.position.y.to_f64() - y).abs();
        if dx > 0.2 || dy > 0.2 {
            drifted += 1;
        }
    }
    assert_eq!(drifted, 0, "пирамида расползлась: {drifted} тел сдвинулись");
    assert_eq!(world.state_hash(), PYRAMID_GOLDEN, "биты пирамиды изменились");
}

#[test]
fn restitution_bounces_above_threshold() {
    let mut world = PhysicsSystem::new();
    world.settings.gravity = Vec3::zero();
    world.settings.contact.restitution = Fixed::from_f64(0.5);
    world.settings.contact.restitution_threshold = Fixed::from_f64(0.1);
    world.settings.contact.friction = Fixed::ZERO;

    let ground = add_box(&mut world, MotionType::Static, -1.0, 6.0, 0.0);
    world.bodies.get_mut(ground).shape = BoxShape::new(Vec3::new(
        Fixed::from_int(6),
        Fixed::from_f64(0.5),
        Fixed::from_int(6),
    )).into();
    let id = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ZERO),
        linear_velocity: Vec3::new(Fixed::ZERO, Fixed::from_int(-2), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
        rotation: Quat::identity(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });

    let mut bounced = false;
    for _ in 0..120 {
        world.step();
        if world.bodies.get(id).motion.as_ref().unwrap().linear_velocity.y > Fixed::from_f64(0.5) {
            bounced = true;
            break;
        }
    }
    assert!(bounced, "упругость 0.5 должна отбросить тело вверх");
}

#[test]
fn friction_stops_horizontal_slide() {
    let mut world = PhysicsSystem::new();
    let ground = add_box(&mut world, MotionType::Static, -1.0, 6.0, 0.0);
    world.bodies.get_mut(ground).shape = BoxShape::new(Vec3::new(
        Fixed::from_int(6),
        Fixed::from_f64(0.5),
        Fixed::from_int(6),
    )).into();
    let id = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::zero(),
        linear_velocity: Vec3::new(Fixed::from_int(2), Fixed::ZERO, Fixed::ZERO),
        mass: Fixed::ONE,
        shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
        rotation: Quat::identity(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });

    for _ in 0..180 {
        world.step();
    }
    let vx = world.bodies.get(id).motion.as_ref().unwrap().linear_velocity.x.to_f64();
    assert!(vx.abs() < 0.1, "трение должно остановить скольжение, vx={vx}");
}

#[test]
fn replay_from_midpoint_is_bit_exact() {
    let (mut base, _) = make_stack(5);
    for _ in 0..12 {
        base.step();
    }
    let mut saved = StateRecorder::new();
    base.save_state(&mut saved);

    let mut expected = Vec::new();
    for _ in 0..80 {
        base.step();
        expected.push(base.state_hash());
    }

    let (mut replay, _) = make_stack(5);
    for _ in 0..12 {
        replay.step();
    }
    let mut input = StateRecorder::with_capacity(saved.bytes().len());
    input.write_bytes(saved.bytes());
    replay.restore_state(&mut input).unwrap();
    assert!(input.is_eof(), "снимок прочитан не до конца");

    let mut actual = Vec::new();
    for _ in 0..80 {
        replay.step();
        actual.push(replay.state_hash());
    }
    assert_eq!(actual, expected, "реплей с середины разошёлся по битам");
}
