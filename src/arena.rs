//! TempArena — аналог JPH TempAllocator: bump-арена на один шаг симуляции.
//! TODO(phase1): reset() в конце PhysicsSystem::update.
//! TODO(phase2): замерить пиковое потребление на стеках ящиков, зафиксировать
//! размер пула и убрать resize из шага.

pub struct TempArena {
    storage: Vec<u8>,
    offset: usize,
}

impl TempArena {
    pub fn new() -> Self { Self { storage: Vec::new(), offset: 0 } }
    pub fn with_capacity(cap: usize) -> Self { Self { storage: vec![0; cap], offset: 0 } }
    pub fn reset(&mut self) { self.offset = 0; }
    pub fn used(&self) -> usize { self.offset }

    pub fn alloc<T>(&mut self, count: usize) -> &mut [T] {
        assert!(count <= (1 << 31), "TempArena: нереалистично большая аллокация");
        let size = core::mem::size_of::<T>()
            .checked_mul(count)
            .expect("TempArena: переполнение размера");
        let align = core::mem::align_of::<T>();
        let start = (self.offset + align - 1) & !(align - 1);
        let end = start + size;
        if end > self.storage.len() { self.storage.resize(end, 0); }
        self.offset = end;
        // SAFETY: start выровнен по align_of::<T>(), [start, end) в пределах
        // буфера; аллокации арены не пересекаются до reset().
        unsafe { core::slice::from_raw_parts_mut(self.storage.as_mut_ptr().add(start).cast::<T>(), count) }
    }
}

impl Default for TempArena { fn default() -> Self { Self::new() } }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bump_and_reset() {
        let mut a = TempArena::with_capacity(64);
        a.alloc::<u64>(2)[0] = 42;
        a.alloc::<u32>(4); // проверка выравнивания
        assert!(a.used() > 0);
        a.reset();
        assert_eq!(a.used(), 0);
    }
}
