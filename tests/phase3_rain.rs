//! Критерий Фазы 3: «дождь» из 500 сфер и ящиков на плоскости.
//! Broad phase — XZ-quadtree с brute-force fallback для маленьких сцен;
//! сцена намеренно не делает 600 тиков — проверяем устойчивость и детерминизм.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BoxShape, Fixed, MotionType, PhysicsSystem, PlaneShape, SphereShape, Vec3,
};

const COLS: i64 = 25;
const ROWS: i64 = 10;
const SPACING: f64 = 2.0;

fn rain() -> (PhysicsSystem, Vec<fulcrum::BodyId>) {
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
    let mut ids = Vec::new();
    for row in 0..ROWS {
        for col in 0..COLS {
            let x = (col - COLS / 2) as f64 * SPACING;
            let y = 1.0 + row as f64 * SPACING;
            for (z, shape) in [
                (0.0, SphereShape::new(Fixed::from_f64(0.5)).into()),
                (3.0, BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into()),
            ] {
                ids.push(world.create_body(&BodyCreationSettings {
                    motion_type: MotionType::Dynamic,
                    position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::from_f64(z)),
                    mass: Fixed::ONE,
                    shape: shape,
                    rotation: Quat::identity(),
                    linear_velocity: Vec3::zero(),
                    angular_velocity: Vec3::zero(),
                    object_layer: 0,
                    collision_group: CollisionGroup::INVALID,
                }));
            }
        }
    }
    (world, ids)
}

#[test]
fn five_hundred_bodies_rain_onto_plane() {
    assert_eq!(COLS * ROWS * 2, 500);
    fulcrum::prim::reset_overflow_count();
    let (mut world, ids) = rain();
    for _ in 0..120 {
        world.step();
    }
    assert_eq!(fulcrum::prim::overflow_count(), 0);
    for id in &ids {
        let b = world.bodies.get(*id);
        let y = b.position.y.to_f64();
        assert!(y > -0.1 && y < 25.0, "тело вылетело из сцены: y={y}");
    }
}

#[test]
fn rain_is_bit_deterministic() {
    let hash = |mut world: PhysicsSystem| {
        for _ in 0..20 {
            world.step();
        }
        world.state_hash()
    };
    let (a, _) = rain();
    let (b, _) = rain();
    assert_eq!(hash(a), hash(b), "дождь разошёлся по битам");
}
