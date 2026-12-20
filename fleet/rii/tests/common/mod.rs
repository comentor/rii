//! Shared by the test files that start whole worlds (two hubs, some drones, proxies) in one process.

use tokio::sync::{Semaphore, SemaphorePermit};

/// How many worlds one test binary runs at the same time.
///
/// Every agent, every proxy and every keep-alive connection between them keeps a descriptor open, and both
/// ends of each localhost connection live in the test process. Measured with the number of entries in
/// `/dev/fd`: a test process starts with 10, a world of two hubs and two drones holds about 45 at its peak,
/// one with three drones about 60, and the count is back at 10 for the next test (nothing leaks). The nine
/// tests of gate.rs at once come to about 450, which is more than the 256 descriptors a macOS shell gives a
/// process by default. Two worlds at a time stay far below that and cost only a little time.
static WORLDS: Semaphore = Semaphore::const_new(2);

/// The right to run one world; keep it for as long as the world lives.
pub async fn a_slot_for_one_world() -> SemaphorePermit<'static> {
    WORLDS.acquire().await.expect("the semaphore of the worlds is never closed")
}
