//! Фаза 5: точная копия демо-сцены `src/main.rs` (2 сферы сверху, 2 куба, 1 hull).
//! Регрессия на инъекцию энергии: hull опрокидывается кубом и углом наезжает
//! на sphere. Контакт обязан быть аналитическим и мелким, без «выстрела».

use fulcrum::{
	BodyCreationSettings, BoxShape, ConvexHullShape, MotionType, PhysicsSystem, PlaneShape,
	SphereShape, Vec3,
};
use fulcrum::Fixed;

const TICKS: usize = 600;

fn hull() -> ConvexHullShape {
	ConvexHullShape::new(&[
		Vec3::new(-Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
		Vec3::new(Fixed::ONE, -Fixed::ONE, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, Fixed::ONE, -Fixed::ONE),
		Vec3::new(Fixed::ZERO, Fixed::ONE, Fixed::ONE),
	])
}

fn demo_world() -> (PhysicsSystem, Vec<fulcrum::BodyId>) {
	let mut w = PhysicsSystem::new();
	let mut ids = Vec::new();
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::zero(),
		shape: Some(PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into()),
		..Default::default()
	}));
	let quarter = Fixed::from_raw(1 << 14);
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: Some(BoxShape::new(Vec3::splat(Fixed::ONE)).into()),
		..Default::default()
	}));
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(quarter, Fixed::from_int(10), quarter),
		mass: Fixed::ONE,
		shape: Some(BoxShape::new(Vec3::splat(Fixed::ONE)).into()),
		..Default::default()
	}));
	for (x, y, z) in [(-4, 7, 0), (4, 9, 3), (0, 14, -3)] {
		ids.push(w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: Vec3::new(Fixed::from_int(x), Fixed::from_int(y), Fixed::from_int(z)),
			mass: Fixed::ONE,
			shape: Some(SphereShape::new(Fixed::ONE).into()),
			..Default::default()
		}));
	}
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(6), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: Some(hull().into()),
		..Default::default()
	}));
	(w, ids)
}

#[test]
fn demo_scene_does_not_inject_energy_on_hull_corner_contact() {
	let (mut w, ids) = demo_world();
	let (h, sphere) = (ids[6], ids[5]);
	let mut max_penetration = Fixed::ZERO;
	let mut max_normal_jump = Fixed::ZERO;
	let mut prev_normal: Option<Vec3> = None;
	let mut max_sphere_speed_sq = Fixed::ZERO;
	let mut contact_steps = 0;

	for step in 0..TICKS {
		w.step();
		if let Some(m) = w.dispatch.collide(w.bodies.get(h), w.bodies.get(sphere)) {
			contact_steps += 1;
			for p in &m.points {
				if p.penetration > max_penetration {
					max_penetration = p.penetration;
				}
			}
			if let Some(prev) = prev_normal {
				let jump = (m.normal - prev).length_squared();
				if jump > max_normal_jump {
					max_normal_jump = jump;
				}
			}
			prev_normal = Some(m.normal);
		} else {
			prev_normal = None;
		}
		if step >= 180 {
			let v = w.bodies.get(sphere).motion.unwrap().linear_velocity.length_squared();
			if v > max_sphere_speed_sq {
				max_sphere_speed_sq = v;
			}
		}
	}

	eprintln!(
		"demo: contact_steps={contact_steps} max_pen={} max_normal_jump={} max_v²={}",
		max_penetration.to_f64(),
		max_normal_jump.to_f64(),
		max_sphere_speed_sq.to_f64(),
	);
	assert!(contact_steps > 0, "сцена не воспроизвела контакт hull/sphere");
	assert!(max_penetration < Fixed::from_f64(0.03), "контакт hull/sphere глубоко проталкивает сферу: {}", max_penetration.to_f64());
	assert!(max_normal_jump < Fixed::from_f64(0.5), "нормаль скачет: {}", max_normal_jump.to_f64());
	assert!(max_sphere_speed_sq < Fixed::from_f64(2.0), "сферу выбросило: {}", max_sphere_speed_sq.to_f64());
}
