//! Фаза 2: аналитический box-box — SAT, reference/incident face, клиппинг.

use fulcrum::CollisionGroup;
use fulcrum::{
    box_box_manifold, Body, BodyCreationSettings, BodyId, BoxShape, Fixed, MotionType, Quat, Vec3,
};

fn make_box(id: u32, pos: Vec3, half: Vec3, rotation: Quat) -> Body {
    Body::new(
        BodyId::new(id, 0),
        &BodyCreationSettings {
            motion_type: MotionType::Static,
            position: pos,
            rotation,
            shape: BoxShape::new(half).into(),
            linear_velocity: Vec3::zero(),
            angular_velocity: Vec3::zero(),
            mass: Fixed::ONE,
            object_layer: 0,
            collision_group: CollisionGroup::INVALID,
        },
    )
}

#[test]
fn overlapping_boxes_give_four_face_contacts() {
    let a = make_box(0, Vec3::zero(), Vec3::splat(Fixed::ONE), Quat::identity());
    let b = make_box(
        1,
        Vec3::new(Fixed::from_f64(1.5), Fixed::ZERO, Fixed::ZERO),
        Vec3::splat(Fixed::ONE),
        Quat::identity(),
    );
    let m = box_box_manifold(&a, &b).expect("коробки пересекаются");
    assert_eq!(m.normal, Vec3::axis_x(), "нормаль от A к B");
    assert_eq!(m.points.len(), 4, "лицевой контакт даёт 4 точки");
    for p in &m.points {
        assert!((p.position.x.to_f64() - 1.0).abs() < 1e-3, "{:?}", p.position);
        assert!((p.penetration.to_f64() - 0.5).abs() < 1e-3, "depth = {}", p.penetration.to_f64());
    }
}

#[test]
fn separated_boxes_give_no_manifold() {
    let a = make_box(0, Vec3::zero(), Vec3::splat(Fixed::ONE), Quat::identity());
    let b = make_box(
        1,
        Vec3::new(Fixed::from_f64(2.5), Fixed::ZERO, Fixed::ZERO),
        Vec3::splat(Fixed::ONE),
        Quat::identity(),
    );
    assert!(box_box_manifold(&a, &b).is_none());
}

#[test]
fn rotated_box_contact_is_still_produced() {
    let q = Quat::from_axis_angle(Vec3::axis_z(), Fixed::from_f64(core::f64::consts::FRAC_PI_4));
    let a = make_box(0, Vec3::zero(), Vec3::splat(Fixed::ONE), q);
    let b = make_box(
        1,
        Vec3::new(Fixed::from_f64(1.6), Fixed::ZERO, Fixed::ZERO),
        Vec3::splat(Fixed::ONE),
        Quat::identity(),
    );
    let m = box_box_manifold(&a, &b).expect("повёрнутые коробки пересекаются");
    assert_eq!(m.normal.length_squared().to_f64() > 0.98, true);
    assert!(!m.points.is_empty());
    assert!(m.points.iter().any(|p| p.penetration > Fixed::ZERO));
}

#[test]
fn manifold_points_are_deterministic() {
    let a = make_box(0, Vec3::zero(), Vec3::splat(Fixed::ONE), Quat::identity());
    let b = make_box(
        1,
        Vec3::new(Fixed::from_f64(1.5), Fixed::from_f64(0.2), Fixed::ZERO),
        Vec3::splat(Fixed::ONE),
        Quat::identity(),
    );
    let first = box_box_manifold(&a, &b).unwrap();
    let second = box_box_manifold(&a, &b).unwrap();
    assert_eq!(first, second);
}
