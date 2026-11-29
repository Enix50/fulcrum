//! Регрессия: кросс-ось box-box не должна выбирать reference-грань по знаку
//! `dot(axis, normal)`. На почти перпендикулярной кросс-оси это даёт грань z,
//! фиктивное проникновение ~2 м и боковой импульс ~2.4, который выбрасывает
//! падающий куб со стопки.

use fulcrum::CollisionGroup;
use fulcrum::{
    BodyCreationSettings, BoxShape, Fixed, MotionType, PhysicsSystem, PlaneShape, Quat, Vec3,
};

fn add(world: &mut PhysicsSystem, motion: MotionType, x: f64, y: f64) -> fulcrum::BodyId {
    world.create_body(&BodyCreationSettings {
        motion_type: motion,
        position: Vec3::new(Fixed::from_f64(x), Fixed::from_f64(y), Fixed::ZERO),
        rotation: Quat::identity(),
        mass: Fixed::ONE,
        shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    })
}

#[test]
fn falling_cube_stays_on_stack() {
    let mut world = PhysicsSystem::new();
    world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        shape: PlaneShape::ground(Fixed::ONE, Fixed::from_int(100)).into(),
        position: Vec3::zero(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        object_layer: 0,
        collision_group: CollisionGroup::INVALID,
    });
    let left = add(&mut world, MotionType::Dynamic, -1.0, 2.0);
    let right = add(&mut world, MotionType::Dynamic, 1.0, 2.0);
    let top = add(&mut world, MotionType::Dynamic, -1.0, 20.0);
    for _ in 0..400 {
        world.step();
    }
    let b = world.bodies.get(top);
    assert!(
        b.position.y.to_f64() > 3.5,
        "куб выброшен со стопки фиктивным контактом: y={}",
        b.position.y.to_f64()
    );
    let _ = (left, right);
}
