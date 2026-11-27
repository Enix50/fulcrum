//! Острова активных тел: union-find с сжатием пути (Jolt, GDC 2022).
//! Массив индексируется слотом BodyManager — это та же плотность, что и в
//! детерминизме шага. Порядок union — порядок отсортированных пар контактов.

/// Родитель/root по индексу слота. `rank` — эвристика, на биты состояния не влияет.
#[derive(Clone, Debug)]
pub struct Islands {
	parent: Vec<u32>,
	rank: Vec<u8>,
}

impl Islands {
	pub fn new(slots: usize) -> Self {
		Self {
			parent: (0..slots as u32).collect(),
			rank: vec![0; slots],
		}
	}

	pub fn find(&mut self, x: u32) -> u32 {
		let mut root = x;
		while self.parent[root as usize] != root {
			root = self.parent[root as usize];
		}
		let mut node = x;
		while self.parent[node as usize] != root {
			let next = self.parent[node as usize];
			self.parent[node as usize] = root;
			node = next;
		}
		root
	}

	pub fn union(&mut self, a: u32, b: u32) {
		let (ra, rb) = (self.find(a), self.find(b));
		if ra == rb {
			return;
		}
		let (ra, rb) = if self.rank[ra as usize] < self.rank[rb as usize] {
			(rb, ra)
		} else {
			(ra, rb)
		};
		self.parent[rb as usize] = ra;
		if self.rank[ra as usize] == self.rank[rb as usize] {
			self.rank[ra as usize] += 1;
		}
	}

	/// Root без сжатия пути — для чтения после построения островов.
	#[inline]
	pub fn root(&self, x: u32) -> u32 {
		let mut r = x;
		while self.parent[r as usize] != r {
			r = self.parent[r as usize];
		}
		r
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	#[test]
	fn unions_are_transitive_and_stable() {
		let mut isl = Islands::new(6);
		isl.union(0, 1);
		isl.union(1, 2);
		isl.union(4, 5);
		assert_eq!(isl.root(0), isl.root(2));
		assert_ne!(isl.root(0), isl.root(3));
		assert_eq!(isl.root(3), 3);
		assert_eq!(isl.root(4), isl.root(5));
		assert_eq!(isl.find(2), isl.root(0));
	}
}
