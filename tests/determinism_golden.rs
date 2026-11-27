//! Кросс-проверочный golden-тест: цепочка смешанных операций Fixed хешируется
//! FNV-1a; результат сверен с построчным Python-зеркалом
//! (tools/gen_trig_table.py из первоначальной Фазы 0).
//!
//! Если тест упал после правки prim.rs/trig.rs — вы изменили БИТЫ: это либо
//! баг, либо намеренное изменение формата (тогда перегенерируйте зеркало,
//! не подгоняйте константу под код).

use fulcrum::Fixed;
use fulcrum::hash::{FNV_OFFSET, fnv1a_bytes};

const GOLDEN_HASH: u64 = 3686248336813094880;

#[test]
fn mixed_ops_chain_is_bit_exact() {
	let mut h = FNV_OFFSET;
	for i in 0..1000i64 {
		let a = Fixed::from_int(1000 + i);
		let t = Fixed::from_raw(((i * 1337) % 100000) * 65536 + 12345);
		let mut x = (t * a + Fixed::from_int(42) - Fixed::from_int(7)) / a;
		x = if x.raw() >= 0 { x.sqrt() } else { -(-x).sqrt() };
		for v in [x.raw(), x.sin().raw(), x.cos().raw()] {
			h = fnv1a_bytes(h, &v.to_le_bytes());
		}
	}
	assert_eq!(h, GOLDEN_HASH, "биты Fixed изменились — см. заголовок теста");
}
