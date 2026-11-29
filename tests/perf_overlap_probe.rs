//! Диагностика Фазы 4: тела спавнятся в одной точке, как в тестовой сцене.
//! Замеряем время каждого вызова advance(FIXED_DT) для разных пар форм.
//! Тест печатает метрики и не падает по времени — это зонд, не acceptance-тест.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BodyId, BoxShape, CapsuleShape, Fixed, MotionType, PhysicsSystem, Shape,
    SphereShape, Vec3, FIXED_DT,
};
use std::time::{Duration, Instant};

const STEPS: usize = 30;

fn spawn(world: &mut PhysicsSystem, shape: Shape) -> BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        // Та же точка, что и в демо: все тела появляются друг в друге.
        position: Vec3::new(Fixed::ZERO, Fixed::from_int(10), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: shape,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

fn sphere() -> Shape {
    SphereShape::new(Fixed::ONE).into()
}

fn cube() -> Shape {
    BoxShape::new(Vec3::splat(Fixed::ONE)).into()
}

fn capsule() -> Shape {
    CapsuleShape::new(Fixed::ONE, Fixed::ONE).into()
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

fn probe(name: &str, a: Shape, b: Shape) {
    let mut world = PhysicsSystem::new();
    spawn(&mut world, a);
    spawn(&mut world, b);

    let mut times = Vec::with_capacity(STEPS);
    for step in 0..STEPS {
        let started = Instant::now();
        world.advance(FIXED_DT);
        let elapsed = started.elapsed();
        if step < 5 {
            println!("  {name} step {step}: {:.3} ms", ms(elapsed));
        }
        times.push(elapsed);
    }

    let total: Duration = times.iter().sum();
    let max = times.iter().copied().max().unwrap();
    println!(
        "{name}: total={:.3} ms, avg={:.3} ms, max={:.3} ms",
        ms(total),
        ms(total) / STEPS as f64,
        ms(max)
    );
}

#[test]
fn fully_overlapping_pairs_advance_timing() {
    probe("sphere/sphere", sphere(), sphere());
    probe("box/box", cube(), cube());
    probe("sphere/box", sphere(), cube());
    probe("capsule/capsule", capsule(), capsule());
    probe("sphere/capsule", sphere(), capsule());
    probe("box/capsule", cube(), capsule());
}

/// Блок 3 аудита: 100 тел обходят порог small-scene (64) и нагружают сам
/// quadtree, а не brute-force fallback. Зонд печатает время поиска пар.
#[test]
fn quadtree_pair_search_timing() {
    let mut world = PhysicsSystem::new();
    for index in 0..100 {
        let col = (index % 10) as f64;
        let row = (index / 10) as f64;
        world.create_body(&BodyCreationSettings {
            motion_type: if index % 17 == 0 { MotionType::Static } else { MotionType::Dynamic },
            position: Vec3::new(
                Fixed::from_f64(col * 1.0),
                Fixed::ZERO,
                Fixed::from_f64(row * 1.0),
            ),
            mass: Fixed::ONE,
            shape: cube(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        });
    }

    let started = Instant::now();
    let mut pairs = Vec::new();
    world.collect_pairs(&mut pairs);
    let elapsed = started.elapsed();
    println!(
        "quadtree: pairs={}, time={:.3} ms",
        pairs.len(),
        ms(elapsed)
    );
    assert!(!pairs.is_empty(), "дерево должно вернуть хотя бы одну пару");
}
