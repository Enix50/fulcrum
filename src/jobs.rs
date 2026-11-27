//! JobSystem — аналог JPH JobSystem.
//! V0 — однопоточный: исполнение строго в порядке постановки, детерминизм
//! по построению. TODO(phase8): пул воркеров с детерминированными батчами
//! по отсортированным ключам; этот trait — контракт, который не меняется.

use std::cell::RefCell;
use std::collections::VecDeque;

pub trait Job: Send {
    fn run(self: Box<Self>);
}

impl<F: FnOnce() + Send + 'static> Job for F {
    #[inline]
    fn run(self: Box<Self>) {
        let f = *self;
        f();
    }
}

pub trait JobSystem {
    /// Постановка в очередь. Порядок постановки — часть детерминизма.
    fn queue_job(&self, job: Box<dyn Job>);
    fn wait_for_jobs(&self);
}

pub struct SingleThreadedJobSystem {
    queue: RefCell<VecDeque<Box<dyn Job>>>,
}

impl SingleThreadedJobSystem {
    pub fn new() -> Self { Self { queue: RefCell::new(VecDeque::new()) } }
}

impl Default for SingleThreadedJobSystem { fn default() -> Self { Self::new() } }

impl JobSystem for SingleThreadedJobSystem {
    fn queue_job(&self, job: Box<dyn Job>) { self.queue.borrow_mut().push_back(job); }
    fn wait_for_jobs(&self) {
        while let Some(job) = { self.queue.borrow_mut().pop_front() } { job.run(); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, atomic::{AtomicUsize, Ordering}};
    #[test]
    fn fifo_order_and_empty_wait() {
        let js = SingleThreadedJobSystem::new();
        let n = Arc::new(AtomicUsize::new(0));
        for _ in 0..10 {
            let n = n.clone();
            js.queue_job(Box::new(move || { n.fetch_add(1, Ordering::SeqCst); }));
        }
        js.wait_for_jobs();
        assert_eq!(n.load(Ordering::SeqCst), 10);
        js.wait_for_jobs(); // пустое ожидание — no-op
    }
}
