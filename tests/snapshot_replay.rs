//! Headless-воспроизведение сцены, снятой кнопкой **P** в демо `src/main.rs`.
//!
//! ```text
//! cargo run                                  # в демо нажать P
//! FULCRUM_SNAPSHOT=../fulcrum_snapshot.bin \
//!   cargo test -p fulcrum --test snapshot_replay -- --nocapture
//! ```
//!
//! Формат `fulcrum_snapshot.bin` (little-endian):
//! `b"FULCRUM_SNAP"` (12 байт), `u32 version`, `u32 slot_count`, затем по одному
//! тегу формы на слот: `0` — нет, `1` — box (3×i64 half_extents), `2` — sphere
//! (i64 radius), `3` — plane (3×i64 normal, i64 constant, i64 half_extent),
//! `4` — capsule (i64 half_height, i64 radius), `5` — hull (u32 count, 3×i64 на
//! точку), `6` — compound (u32 count, затем для каждого ребёнка: тег формы,
//! 3×i64 translation, 4×i64 rotation и payload формы), после чего `u32 len` и
//! байты `StateRecorder` из `PhysicsSystem`.
//! Рядом пишется текстовый файл для визуального осмотра позиций.
//!
//! Дополнительные переменные:
//! `FULCRUM_SNAPSHOT_STEPS` — число тиков (по умолчанию 600);
//! `FULCRUM_SNAPSHOT_BODY` — индекс тела для траектории (по умолчанию 6);
//! `FULCRUM_SNAPSHOT_ONLY=0,1,6` — оставить только перечисленные тела,
//! обнулив остальные (дыры и raw id сохраняются, ключи кэша не сдвигаются);
//! `FULCRUM_SNAPSHOT_TRACE_CONTACTS=1` — печать нормали, точек и импульсов;
//! `FULCRUM_SNAPSHOT_DUMP=1` — печать точного состояния тела трассировки;
//! `FULCRUM_SNAPSHOT_WAKE=N` — принудительно разбудить тело N после restore
//! (статичное тело не будит спящих, поэтому так проверяют опрокидывание из снимка).

use fulcrum::recorder::{SaveState, StateRecorder};
use fulcrum::{
	BodyCreationSettings, BoxShape, CapsuleShape, CollisionGroup, CompoundChild, ConvexHullShape,
	Fixed, MotionType, PhysicsSystem, PlaneShape, Quat, Shape, SphereShape, Vec3,
};

const MAGIC: &[u8; 12] = b"FULCRUM_SNAP";
const VERSION: u32 = 1;

struct Cursor<'a> {
	bytes: &'a [u8],
	pos: usize,
}

impl<'a> Cursor<'a> {
	fn take(&mut self, n: usize) -> &'a [u8] {
		let end = self.pos + n;
		assert!(end <= self.bytes.len(), "снимок обрезан");
		let slice = &self.bytes[self.pos..end];
		self.pos = end;
		slice
	}
	fn u8(&mut self) -> u8 { self.take(1)[0] }
	fn u32(&mut self) -> u32 { u32::from_le_bytes(self.take(4).try_into().unwrap()) }
	fn i64(&mut self) -> i64 { i64::from_le_bytes(self.take(8).try_into().unwrap()) }
	fn fixed(&mut self) -> Fixed { Fixed::from_raw(self.i64()) }
	fn vec3(&mut self) -> Vec3 {
		Vec3::new(self.fixed(), self.fixed(), self.fixed())
	}
}

/// Форма из снимка: обычная или compound, который нужно сначала положить в store.
enum ShapeSpec {
	Plain(Shape),
	Compound(Vec<CompoundChild>),
}

fn decode_shape(c: &mut Cursor<'_>, allow_compound: bool) -> Option<ShapeSpec> {
	let plain = |shape: Shape| Some(ShapeSpec::Plain(shape));
	match c.u8() {
		0 => None,
		1 => plain(BoxShape::new(c.vec3()).into()),
		2 => plain(SphereShape::new(c.fixed()).into()),
		3 => plain(PlaneShape::new(c.vec3(), c.fixed(), c.fixed()).into()),
		4 => plain(CapsuleShape::new(c.fixed(), c.fixed()).into()),
		5 => {
			let n = c.u32() as usize;
			let points: Vec<_> = (0..n).map(|_| c.vec3()).collect();
			plain(ConvexHullShape::new(&points).into())
		}
		6 => {
			assert!(allow_compound, "вложенные compound в снимке не поддерживаются");
			let n = c.u32() as usize;
			let mut children = Vec::with_capacity(n);
			for _ in 0..n {
				let shape = match decode_shape(c, false) {
					Some(ShapeSpec::Plain(s)) => s,
					Some(ShapeSpec::Compound(_)) => unreachable!(),
					None => panic!("compound: пустой ребёнок"),
				};
				let translation = c.vec3();
				let rotation = Quat::new(c.fixed(), c.fixed(), c.fixed(), c.fixed());
				children.push(CompoundChild::new(shape, translation, rotation));
			}
			Some(ShapeSpec::Compound(children))
		}
		tag => panic!("неизвестный тег формы {tag}"),
	}
}

fn decode(path: &str) -> (Vec<Option<ShapeSpec>>, Vec<u8>) {
	let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("снимок {path}: {e}"));
	let mut c = Cursor { bytes: &bytes, pos: 0 };
	assert_eq!(c.take(MAGIC.len()), MAGIC, "не снимок fulcrum");
	assert_eq!(c.u32(), VERSION, "неизвестная версия снимка");
	let slots = c.u32() as usize;
	let mut shapes = Vec::with_capacity(slots);
	for _ in 0..slots {
		shapes.push(decode_shape(&mut c, true));
	}
	let len = c.u32() as usize;
	let state = c.take(len).to_vec();
	assert_eq!(c.pos, bytes.len(), "в снимке есть лишние байты");
	(shapes, state)
}

/// Возвращает хеш состояния и выборку траектории для сравнения двух реплеев.
fn replay(
	shapes: &[Option<ShapeSpec>],
	state: &[u8],
	steps: usize,
	trace_body: usize,
	verbose: bool,
	only: Option<&[usize]>,
	trace_contacts: bool,
	wake_body: Option<usize>,
) -> (u64, Vec<(usize, Vec3, Fixed, Fixed)>) {
	let mut w = PhysicsSystem::new();
	for spec in shapes {
		// Тег 0 в снимке означал «нет формы»: нулевой box сохраняет те же
		// нулевые локальные bounds и не добавляет геометрии в сцену реплея.
		let shape = match spec {
			None => BoxShape::new(Vec3::zero()).into(),
			Some(ShapeSpec::Plain(s)) => *s,
			Some(ShapeSpec::Compound(children)) => w.create_static_compound(children).into(),
		};
		w.create_body(&BodyCreationSettings {
			motion_type: MotionType::Static,
			position: Vec3::zero(),
			rotation: Quat::identity(),
			linear_velocity: Vec3::zero(),
			angular_velocity: Vec3::zero(),
			mass: Fixed::ONE,
			object_layer: 0,
			collision_group: CollisionGroup::INVALID,
			shape,
		});
	}
	let mut recorder = StateRecorder::with_capacity(state.len());
	recorder.write_bytes(state);
	w.restore_state(&mut recorder).expect("restore_state");
	assert!(recorder.is_eof(), "состояние не дочитано");
	// Для разбора редкой сцены оставляем только нужные тела: остальные
	// обнуляем, сохраняя слоты и raw id, чтобы ключи contact cache не сдвинулись.
	if let Some(keep) = only {
		for (index, body) in w.bodies.iter_mut().enumerate() {
			if !keep.contains(&index) {
				body.motion = None;
				body.is_active = false;
			}
		}
	}
	if let Some(index) = wake_body {
		let body = w.bodies.iter_mut().nth(index).expect("тело для пробуждения");
		body.is_active = true;
		body.reset_sleep_tracking();
	}
	if verbose {
		println!("старт: hash={:#018x}, тел={}", w.state_hash(), w.bodies.len());
		if std::env::var("FULCRUM_SNAPSHOT_DUMP").as_deref() == Ok("1") {
			let b = w.bodies.iter().nth(trace_body).expect("тело трассировки");
			let (v, av) = b.motion.map(|m| (m.linear_velocity, m.angular_velocity))
				.unwrap_or((Vec3::zero(), Vec3::zero()));
			println!("DUMP {trace_body}: p=({:.12},{:.12},{:.12}) q=({:.12},{:.12},{:.12},{:.12}) v=({:.12},{:.12},{:.12}) w=({:.12},{:.12},{:.12})",
				b.position.x.to_f64(), b.position.y.to_f64(), b.position.z.to_f64(),
				b.rotation.x.to_f64(), b.rotation.y.to_f64(), b.rotation.z.to_f64(), b.rotation.w.to_f64(),
				v.x.to_f64(), v.y.to_f64(), v.z.to_f64(),
				av.x.to_f64(), av.y.to_f64(), av.z.to_f64());
		}
	}
	let mut samples = Vec::new();
	for step in 0..steps {
		let t0 = std::time::Instant::now();
		w.step();
		let dt = t0.elapsed();
		if verbose && step < 30 {
			println!("шаг {step}: dt={dt:?}");
		}
		if trace_contacts {
			let id = w.bodies.iter().nth(trace_body).expect("тело трассировки").id;
			let ms = w.collect_manifolds().into_iter()
				.filter(|m| m.a == id || m.b == id)
				.map(|m| {
					let key = fulcrum::ContactKey { a: m.a.raw(), b: m.b.raw(), index: 0 };
					let c = w.contacts.cached(key);
					let pts = m.points.iter().map(|p| format!("({:.3},{:.3},{:.3};d={:.4})",
						p.position.x.to_f64(), p.position.y.to_f64(), p.position.z.to_f64(),
						p.penetration.to_f64())).collect::<Vec<_>>().join(" ");
					format!("{} n=({:.3},{:.3},{:.3}) pts={} [{}] J=({:.4},{:.4},{:.4})",
						if m.a == id { "toB" } else { "toA" },
						m.normal.x.to_f64(), m.normal.y.to_f64(), m.normal.z.to_f64(),
						m.points.len(), pts,
						c.map(|c| c.normal_impulse.to_f64()).unwrap_or(-1.0),
						c.map(|c| c.tangent_impulse[0].to_f64()).unwrap_or(-1.0),
						c.map(|c| c.tangent_impulse[1].to_f64()).unwrap_or(-1.0))
				})
				.collect::<Vec<_>>().join(" | ");
			let b = w.bodies.iter().nth(trace_body).expect("тело трассировки");
			let (lv, av) = b.motion.map(|m| (m.linear_velocity, m.angular_velocity))
				.unwrap_or((Vec3::zero(), Vec3::zero()));
			println!("TRACE {step}: p=({:.4},{:.4},{:.4}) q=({:.4},{:.4},{:.4},{:.4}) v2={:.6} w2={:.6} contacts=[{ms}]",
				b.position.x.to_f64(), b.position.y.to_f64(), b.position.z.to_f64(),
				b.rotation.x.to_f64(), b.rotation.y.to_f64(), b.rotation.z.to_f64(), b.rotation.w.to_f64(),
				lv.length_squared().to_f64(), av.length_squared().to_f64());
		}
		if step % 10 == 0 || step + 1 == steps {
			let body = w.bodies.iter().nth(trace_body).expect("тело трассировки");
			let m = body.motion.map(|m| (m.linear_velocity.length_squared(), m.angular_velocity.length_squared()))
				.unwrap_or((Fixed::ZERO, Fixed::ZERO));
			samples.push((step, body.position, m.0, m.1));
			if verbose {
				println!("шаг {step}: body[{trace_body}] p=({:.4},{:.4},{:.4}) v²={:.6} w²={:.6} active={}",
					body.position.x.to_f64(), body.position.y.to_f64(), body.position.z.to_f64(),
					m.0.to_f64(), m.1.to_f64(), body.is_active);
			}
		}
	}
	(w.state_hash(), samples)
}

#[test]
fn replay_snapshot_from_demo() {
	let Some(path) = std::env::var_os("FULCRUM_SNAPSHOT") else {
		eprintln!("пропуск: задайте FULCRUM_SNAPSHOT=path/to/fulcrum_snapshot.bin");
		return;
	};
	let path = path.to_string_lossy();
	let (shapes, state) = decode(&path);
	let steps: usize = std::env::var("FULCRUM_SNAPSHOT_STEPS")
		.ok().and_then(|s| s.parse().ok()).unwrap_or(600);
	let trace_body: usize = std::env::var("FULCRUM_SNAPSHOT_BODY")
		.ok().and_then(|s| s.parse().ok()).unwrap_or(6);
	let only = std::env::var("FULCRUM_SNAPSHOT_ONLY").ok().map(|s| {
		s.split(',').filter_map(|v| v.trim().parse().ok()).collect::<Vec<usize>>()
	});
	let trace_contacts = std::env::var("FULCRUM_SNAPSHOT_TRACE_CONTACTS").as_deref() == Ok("1");
	let wake_body = std::env::var("FULCRUM_SNAPSHOT_WAKE")
		.ok().and_then(|s| s.parse().ok());

	let (hash_a, samples_a) = replay(&shapes, &state, steps, trace_body, true, only.as_deref(), trace_contacts, wake_body);
	let (hash_b, samples_b) = replay(&shapes, &state, steps, trace_body, false, only.as_deref(), false, wake_body);
	println!("финал: hash_a={hash_a:#018x} hash_b={hash_b:#018x}");
	assert_eq!(hash_a, hash_b, "реплей не бит-детерминирован");
	assert_eq!(samples_a, samples_b);
}
