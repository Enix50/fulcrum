//! Фаза 2: сон по control-сферам Jolt и пробуждение по контактам.

use fulcrum::{AABox, BodyCreationSettings, Fixed, MotionType, PhysicsSystem, Vec3};

fn body(world: &mut PhysicsSystem, x: f64, vx: f64, half: Vec3) -> fulcrum::BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::from_f64(x), Fixed::ZERO, Fixed::ZERO),
        linear_velocity: Vec3::new(Fixed::from_f64(vx), Fixed::ZERO, Fixed::ZERO),
        mass: Fixed::ONE,
        bounds: AABox::from_center_half_extent(Vec3::zero(), half),
        ..Default::default()
    })
}

#[test]
fn quiet_body_sleeps_and_contact_wakes_it() {
    let mut world = PhysicsSystem::new();
    world.settings.gravity = Vec3::zero();
    let sleeper = body(&mut world, 0.0, 0.0, Vec3::splat(Fixed::from_f64(0.5)));

    for _ in 0..180 {
        world.step();
    }
    assert!(!world.bodies.get(sleeper).is_active, "тихое тело должно уснуть");
    let asleep_at = world.bodies.get(sleeper).position;

    let bullet = body(&mut world, 5.0, -5.0, Vec3::splat(Fixed::from_f64(0.5)));
    let mut woke = false;
    for _ in 0..120 {
        let before = world.bodies.get(sleeper).position;
        world.step();
        if world.bodies.get(sleeper).is_active {
            assert_eq!(before, asleep_at, "спящее тело сдвинулось до пробуждения");
            woke = true;
            break;
        }
    }
    assert!(woke, "контакт должен разбудить тело");
    let _ = bullet;
}

#[test]
fn spinning_long_body_does_not_sleep() {
    let mut world = PhysicsSystem::new();
    world.settings.gravity = Vec3::zero();
    let id = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::zero(),
        angular_velocity: Vec3::new(Fixed::ZERO, Fixed::ZERO, Fixed::ONE),
        mass: Fixed::ONE,
        bounds: AABox::from_center_half_extent(
            Vec3::zero(),
            Vec3::new(Fixed::from_int(2), Fixed::from_f64(0.2), Fixed::from_f64(0.2)),
        ),
        ..Default::default()
    });
    for _ in 0..120 {
        world.step();
    }
    // COM неподвижен; только spheres на длинной оси видят вращение.
    assert!(world.bodies.get(id).is_active, "вращение длинной оси не должно пропускаться");
}
