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
//! точку), после чего `u32 len` и байты `StateRecorder` из `PhysicsSystem`.
//! Рядом пишется текстовый файл для визуального осмотра позиций.

use fulcrum::recorder::{SaveState, StateRecorder};
use fulcrum::{
	BodyCreationSettings, BoxShape, CapsuleShape, ConvexHullShape, Fixed, PhysicsSystem, PlaneShape,
	Shape, SphereShape, Vec3,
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

fn decode(path: &str) -> (Vec<Option<Shape>>, Vec<u8>) {
	let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("снимок {path}: {e}"));
	let mut c = Cursor { bytes: &bytes, pos: 0 };
	assert_eq!(c.take(MAGIC.len()), MAGIC, "не снимок fulcrum");
	assert_eq!(c.u32(), VERSION, "неизвестная версия снимка");
	let slots = c.u32() as usize;
	let mut shapes = Vec::with_capacity(slots);
	for _ in 0..slots {
		shapes.push(match c.u8() {
			0 => None,
			1 => Some(BoxShape::new(c.vec3()).into()),
			2 => Some(SphereShape::new(c.fixed()).into()),
			3 => Some(PlaneShape::new(c.vec3(), c.fixed(), c.fixed()).into()),
			4 => Some(CapsuleShape::new(c.fixed(), c.fixed()).into()),
			5 => {
				let n = c.u32() as usize;
				let points: Vec<_> = (0..n).map(|_| c.vec3()).collect();
				Some(ConvexHullShape::new(&points).into())
			}
			tag => panic!("неизвестный тег формы {tag}"),
		});
	}
	let len = c.u32() as usize;
	let state = c.take(len).to_vec();
	assert_eq!(c.pos, bytes.len(), "в снимке есть лишние байты");
	(shapes, state)
}

/// Возвращает хеш состояния и выборку траектории для сравнения двух реплеев.
fn replay(
	shapes: &[Option<Shape>],
	state: &[u8],
	steps: usize,
	trace_body: usize,
	verbose: bool,
) -> (u64, Vec<(usize, Vec3, Fixed, Fixed)>) {
	let mut w = PhysicsSystem::new();
	for shape in shapes {
		w.create_body(&BodyCreationSettings { shape: *shape, ..Default::default() });
	}
	let mut recorder = StateRecorder::with_capacity(state.len());
	recorder.write_bytes(state);
	w.restore_state(&mut recorder).expect("restore_state");
	assert!(recorder.is_eof(), "состояние не дочитано");
	if verbose {
		println!("старт: hash={:#018x}, тел={}", w.state_hash(), w.bodies.len());
	}
	let mut samples = Vec::new();
	for step in 0..steps {
		let t0 = std::time::Instant::now();
		w.step();
		let dt = t0.elapsed();
		if verbose && step < 30 {
			println!("шаг {step}: dt={dt:?}");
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

	let (hash_a, samples_a) = replay(&shapes, &state, steps, trace_body, true);
	let (hash_b, samples_b) = replay(&shapes, &state, steps, trace_body, false);
	println!("финал: hash_a={hash_a:#018x} hash_b={hash_b:#018x}");
	assert_eq!(hash_a, hash_b, "реплей не бит-детерминирован");
	assert_eq!(samples_a, samples_b);
}
