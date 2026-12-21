//! Locking a `std::sync::Mutex` that a panicked thread may have poisoned.

use std::sync::{Mutex, MutexGuard};

/// `.locked()` is `.lock()` that keeps working after another thread panicked while holding the mutex.
///
/// `std` marks such a mutex poisoned, and `.lock().unwrap()` then panics in every later caller: one bug in one
/// thread would take every request of a daemon down, on a drone that must stay updatable. Recovering the guard is
/// safe for every mutex of the agent because each one holds a cache, a de-duplication set, a counter or the event
/// ring, and each update of them is a single insert, assignment or push: a panic leaves the old or the new value,
/// never a half-written one that a later reader could not cope with. (The `store_lock` mutexes hold `()`: they only
/// order access to files, which are written whole.)
pub(crate) trait Locked<T> {
    fn locked(&self) -> MutexGuard<'_, T>;
}

impl<T> Locked<T> for Mutex<T> {
    fn locked(&self) -> MutexGuard<'_, T> {
        self.lock().unwrap_or_else(|e| e.into_inner())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn a_mutex_poisoned_by_a_panicking_thread_can_still_be_locked() {
        let m = Arc::new(Mutex::new(1));
        let m2 = m.clone();
        let _ = std::thread::spawn(move || {
            let _g = m2.locked();
            panic!("a thread dies holding the lock");
        })
        .join();
        assert!(m.lock().is_err(), "the std mutex is poisoned");
        *m.locked() += 1;
        assert_eq!(*m.locked(), 2);
    }
}
