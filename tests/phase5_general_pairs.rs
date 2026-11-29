//! Фаза 5: регрессии на general-пары, покрытие которых отсутствовало.
//! `hull/hull` и `capsule/hull` идут через GJK/EPA; оба класса багов —
//! темпоральные (импульс/рычаг меняются между тиками), поэтому тесты здесь
//! гоняют `step()` с кэшем контактов, а не только posed-вызов `collide`.

use fulcrum::Quat;
use fulcrum::CollisionGroup;
use fulcrum::{
	Body, BodyCreationSettings, CapsuleShape, ConvexHullShape, Fixed, MotionType, PhysicsSystem,
	PlaneShape, Vec3,
};

fn hull() -> ConvexHullShape {
	let one = Fixed::ONE;
	ConvexHullShape::new(&[
		Vec3::new(-one, -one, Fixed::ZERO),
		Vec3::new(one, -one, Fixed::ZERO),
		Vec3::new(Fixed::ZERO, one, -one),
		Vec3::new(Fixed::ZERO, one, one),
	])
}

fn world_with_floor() -> PhysicsSystem {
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
	w
}

/// Кинетическая энергия: `inverse_inertia` диагональная, матрицы не нужны.
fn kinetic(b: &Body) -> f64 {
	let m = b.motion.expect("динамическое тело");
	let lin = 0.5 * m.linear_velocity.length_squared().to_f64();
	let ang = 0.5 * (
		m.angular_velocity.x.to_f64().powi(2) / m.inverse_inertia.x.to_f64().max(1e-6)
		+ m.angular_velocity.y.to_f64().powi(2) / m.inverse_inertia.y.to_f64().max(1e-6)
		+ m.angular_velocity.z.to_f64().powi(2) / m.inverse_inertia.z.to_f64().max(1e-6));
	lin + ang
}

/// Полная механическая energy: кинетическая + потенциальная в поле тяжести.
fn energy(b: &Body) -> f64 {
	kinetic(b) + 9.81 * b.position.y.to_f64()
}

/// Две оболочки, верхняя косо на нижней. До фиксации точка контакта EPA
/// уходила на 1.3 м выше формы, и за один тик энергия подскакивала на ~4.75 Дж
/// (тело выстреливало вверх). Теперь контакт лежит на реальной грани B.
#[test]
fn hull_hull_does_not_inject_energy() {
	let mut w = world_with_floor();
	let bottom = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO),
		mass: Fixed::ONE,
		shape: hull().into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		angular_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let top = w.create_body(&BodyCreationSettings {
		motion_type: MotionType::Dynamic,
		position: Vec3::new(Fixed::from_f64(0.15), Fixed::from_f64(4.1), Fixed::from_f64(0.1)),
		angular_velocity: Vec3::new(Fixed::from_f64(0.3), Fixed::ZERO, Fixed::from_f64(0.2)),
		mass: Fixed::ONE,
		shape: hull().into(),
		rotation: Quat::identity(),
		linear_velocity: Vec3::zero(),
		object_layer: 0,
		collision_group: CollisionGroup::INVALID,
	});
	let start_energy = energy(w.bodies.get(top));
	let mut max_gain = 0.0f64;
	let mut late_speed_sq = Fixed::ZERO;
	for step in 0..600 {
		w.step();
		let body = w.bodies.get(top);
		let gain = energy(body) - start_energy;
		if gain > max_gain { max_gain = gain; }
		if step >= 300 {
			let m = body.motion.unwrap();
			let v2 = m.linear_velocity.length_squared();
			if v2 > late_speed_sq { late_speed_sq = v2; }
		}
	}
	// Порог 1 Дж: до исправления за один тик прилетало +4.75 Дж, после — <1 Дж
	// (небольшой рост полной энергии даёт легальная позиционная разводка NGS).
	assert!(max_gain < 1.0,
		"hull/hull инъекция энергии: +{max_gain:.3} Дж");
	assert_eq!(late_speed_sq, Fixed::ZERO, "hull не засыпает после соскальзывания");
	assert!(w.bodies.get(bottom).position.y > Fixed::ZERO);
}

/// Hull и капсула в одной точке: глубокое перекрытие (~1.2 м) заставляет NGS
/// много раз пересчитывать многообразия — на этом месте были просадки FPS.
/// Тест печатает dt первых 30 тиков и требует, чтобы глубина монотонно падала,
/// а состояние оставалось бит-детерминированным.
#[test]
fn coincident_hull_capsule_spawn_deep_overlap_resolves_deterministically() {
	let run = |verbose: bool| {
		let mut w = world_with_floor();
		let start = Vec3::new(Fixed::ZERO, Fixed::from_int(2), Fixed::ZERO);
		let hull_id = w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: start,
			mass: Fixed::ONE,
			shape: hull().into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		});
		let capsule_id = w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Dynamic,
			position: start,
			mass: Fixed::ONE,
			shape: CapsuleShape::new(Fixed::HALF, Fixed::HALF).into(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
		});
		// Глубокое перекрытие разбирается позиционно (NGS), поэтому здесь
		// сравниваем только кинетику: потенциальная энергия меняется легально.
		let e0 = kinetic(w.bodies.get(hull_id)) + kinetic(w.bodies.get(capsule_id));
		let mut depths = Vec::new();
		let mut worst_dt = std::time::Duration::ZERO;
		for step in 0..30 {
			let deepest = w.collect_manifolds().iter()
				.flat_map(|m| m.points.iter())
				.map(|p| p.penetration.to_f64())
				.fold(0.0f64, f64::max);
			depths.push(deepest);
			let t0 = std::time::Instant::now();
			w.step();
			let dt = t0.elapsed();
			if dt > worst_dt { worst_dt = dt; }
			if verbose { println!("шаг {step}: dt={dt:?}, deepest={deepest:.3}"); }
		}
		let gain = kinetic(w.bodies.get(hull_id)) + kinetic(w.bodies.get(capsule_id)) - e0;
		(w.state_hash(), depths, gain, worst_dt)
	};

	let (hash, depths, gain, worst_dt) = run(true);
	let (hash2, _, _, _) = run(false);
	println!("худший dt={worst_dt:?}, прирост энергии={gain:.3} Дж");
	assert_eq!(hash, hash2, "спавн в одной точке не детерминирован");
	assert!(depths[0] > 1.0, "сцена не воспроизвела глубокое перекрытие");
	assert!(depths[30 - 1] < depths[0] * 0.6,
		"глубокое перекрытие не разрешается за 30 тиков: {} → {}", depths[0], depths[29]);
	for pair in depths.windows(2) {
		assert!(pair[1] <= pair[0] + 0.01,
			"глубина выросла: {} → {}", pair[0], pair[1]);
	}
	// Было ~4.5 Дж кинетики от баумгарта (4 м/с); глубокую часть теперь
	// разбирает позиционный солвер, остаточный импульс < 0.2 Дж.
	assert!(gain < 0.2, "спавн в одной точке добавил кинетику: {gain:.3} Дж");
}
