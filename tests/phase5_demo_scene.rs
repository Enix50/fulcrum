//! Фаза 5: регрессии на инъекцию энергии в демо-сцене `src/main.rs`.
//! Точная раскладка: пол, два куба, три сферы, падающий тетраэдр.
//! Старая раскладка (`hull_z = 0`) сохранена как регрессия на аналитический
//! контакт hull/sphere; текущая (`hull_z = 0.5`, второй куб на z=3) — на
//! general-контакт hull/box, который раскачивал оболочку между опорами.

use fulcrum::CollisionGroup;
use fulcrum::{
	BodyCreationSettings, BodyId, BoxShape, ConvexHullShape, MotionType, PhysicsSystem, PlaneShape,
	Quat, SphereShape, Vec3,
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

fn demo_world(second_box_z: Fixed, hull_z: Fixed) -> (PhysicsSystem, Vec<BodyId>) {
	let mut w = PhysicsSystem::new();
	let mut ids = Vec::new();
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::zero(),
		shape: PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	}));
	let quarter = const { Fixed::from_f64(0.25) };
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	}));
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(quarter, Fixed::from_int(10), second_box_z),
		mass: Fixed::ONE,
		shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	}));
	for (x, y, z) in [(-4, 7, 0), (4, 9, 3), (0, 14, -3)] {
		ids.push(w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: Vec3::new(Fixed::from_int(x), Fixed::from_int(y), Fixed::from_int(z)),
			mass: Fixed::ONE,
			shape: SphereShape::new(Fixed::ONE).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		}));
	}
	ids.push(w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(6), hull_z),
		mass: Fixed::ONE,
		shape: hull().into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	}));
	(w, ids)
}

fn run_current_scene() -> (PhysicsSystem, Vec<BodyId>, usize, Fixed, Fixed) {
	let (mut w, ids) = demo_world(Fixed::from_int(3), const { Fixed::from_f64(0.5) });
	let h = ids[6];
	let mut settled_at = TICKS;
	let mut late_v = Fixed::ZERO;
	let mut late_w = Fixed::ZERO;
	for step in 0..TICKS {
		w.step();
		let hb = w.bodies.get(h);
		let m = hb.motion.unwrap();
		let v = m.linear_velocity.length_squared();
		let w2 = m.angular_velocity.length_squared();
		if settled_at == TICKS && v == Fixed::ZERO && w2 == Fixed::ZERO {
			settled_at = step;
		}
		if step >= 200 {
			if v > late_v { late_v = v; }
			if w2 > late_w { late_w = w2; }
		}
	}
	(w, ids, settled_at, late_v, late_w)
}

#[test]
fn current_demo_scene_hull_settles_instead_of_bouncing_forever() {
	let (w, ids, settled_at, late_v, late_w) = run_current_scene();
	let h = ids[6];
	assert!(settled_at < 200, "hull не засыпает: шаг {}", settled_at);
	assert_eq!(late_v, Fixed::ZERO, "hull продолжает двигаться: {}", late_v.to_f64());
	assert_eq!(late_w, Fixed::ZERO, "hull продолжает вращаться: {}", late_w.to_f64());
	let y = w.bodies.get(h).position.y;
	assert!(y > Fixed::from_f64(3.9) && y < Fixed::from_int(5),
		"hull провалился или подскочил: y={}", y.to_f64());
}

#[test]
fn current_demo_scene_is_bit_deterministic() {
	let (_, _, settled_a, _, _) = run_current_scene();
	let (w2, _, settled_b, _, _) = run_current_scene();
	assert_eq!(settled_a, settled_b);
	assert_eq!(w2.state_hash(), run_current_scene().0.state_hash());
}

#[test]
fn old_demo_scene_analytic_hull_sphere_does_not_launch_sphere() {
	let (mut w, ids) = demo_world(const { Fixed::from_f64(0.25) }, Fixed::ZERO);
	let (h, sphere) = (ids[6], ids[5]);
	let mut max_penetration = Fixed::ZERO;
	let mut max_normal_jump = Fixed::ZERO;
	let mut prev_normal: Option<Vec3> = None;
	let mut max_sphere_speed_sq = Fixed::ZERO;
	let mut final_hull_speed_sq = Fixed::ZERO;
	for step in 0..TICKS {
		w.step();
		if let Some(m) = w.dispatch.collide(w.bodies.get(h), w.bodies.get(sphere)) {
			for p in &m.points {
				if p.penetration > max_penetration { max_penetration = p.penetration; }
			}
			if let Some(prev) = prev_normal {
				let jump = (m.normal - prev).length_squared();
				if jump > max_normal_jump { max_normal_jump = jump; }
			}
			prev_normal = Some(m.normal);
		} else {
			prev_normal = None;
		}
		if step >= 180 {
			let sm = w.bodies.get(sphere).motion.unwrap().linear_velocity;
			if sm.length_squared() > max_sphere_speed_sq { max_sphere_speed_sq = sm.length_squared(); }
		}
		final_hull_speed_sq = w.bodies.get(h).motion.unwrap().linear_velocity.length_squared();
	}
	assert!(max_penetration < Fixed::from_f64(0.03),
		"контакт hull/sphere глубоко проталкивает сферу: {}", max_penetration.to_f64());
	assert!(max_normal_jump < Fixed::from_f64(0.5), "нормаль скачет: {}", max_normal_jump.to_f64());
	assert!(max_sphere_speed_sq < Fixed::from_f64(2.0),
		"сферу выбросило: {}", max_sphere_speed_sq.to_f64());
	// max по шагу 180..600 ловит свободное падение с куба на пол, а не инъекцию:
	// проверяем, что в конце сцены всё всё равно стоит.
	assert_eq!(final_hull_speed_sq, Fixed::ZERO,
		"hull не засыпает в старой сцене: {}", final_hull_speed_sq.to_f64());
}

/// hull стоит ребром сразу на двух кубах. Старая точка контакта брала
/// произвольную вершину опорной грани box: рычаг прыгал, и оболочка падала
/// между кубами на пол. Проекция под опорную точку A держит обе опоры.
#[test]
fn hull_on_two_supports_settles_instead_of_falling_through() {
	let mut w = PhysicsSystem::new();
	w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Static,
		position: Vec3::zero(),
		shape: PlaneShape::ground(Fixed::ONE, Fixed::from_int(10)).into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		mass: Fixed::ONE,
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let mut boxes = Vec::new();
	for z in [Fixed::ZERO, Fixed::from_int(3)] {
		boxes.push(w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Static,
			position: Vec3::new(Fixed::ZERO, Fixed::from_int(2), z),
			shape: BoxShape::new(Vec3::splat(Fixed::ONE)).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		}));
	}
	let h = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_f64(4.1), Fixed::from_f64(1.5)),
		rotation: Quat::from_axis_angle(Vec3::axis_y(), Fixed::from_f64(std::f64::consts::FRAC_PI_2)),
		angular_velocity: Vec3::new(Fixed::from_f64(0.2), Fixed::ZERO, Fixed::ZERO),
		mass: Fixed::ONE,
		shape: hull().into(),
		linear_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let mut min_y = Fixed::from_int(100);
	let mut late_v = Fixed::ZERO;
	let mut late_w = Fixed::ZERO;
	for step in 0..TICKS {
		w.step();
		if step < 200 { continue; }
		let hb = w.bodies.get(h);
		if hb.position.y < min_y { min_y = hb.position.y; }
		let m = hb.motion.unwrap();
		if m.linear_velocity.length_squared() > late_v { late_v = m.linear_velocity.length_squared(); }
		if m.angular_velocity.length_squared() > late_w { late_w = m.angular_velocity.length_squared(); }
	}
	assert!(min_y > Fixed::from_f64(3.5),
		"hull провалился между опорами: y={}", min_y.to_f64());
	assert_eq!(late_v, Fixed::ZERO, "hull качается на двух опорах: {}", late_v.to_f64());
	assert_eq!(late_w, Fixed::ZERO, "hull крутится на двух опорах: {}", late_w.to_f64());
	let contacts = boxes.iter()
		.filter(|b| w.dispatch.collide(w.bodies.get(h), w.bodies.get(**b)).is_some())
		.count();
	assert_eq!(contacts, 2, "hull должен лежать на обоих кубах");
}
