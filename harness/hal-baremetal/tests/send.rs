//! `Send`/`Sync` compile tests over this crate's types (cohesion pass 4,
//! D5.4): the register and DMA handles, both Hals, their sleep futures,
//! `hw`'s waits over them, and a driver-shaped control future that holds a
//! register handle and a DMA buffer across an `await`. A regression is a
//! compile error here, not a claim in a README.
//!
//! The driver crates' own control futures are checked the same way in
//! `harness/scenarios/src/concurrent.rs`, over the Hal the harness runs.

use core::time::Duration;

use hal_baremetal::{BusyWaitHal, CoherentDma, PollingHal, VolatileMmio};
use halos::pure::drivers::hw::bits::Field;
use halos::pure::drivers::hw::event::Label;
use halos::pure::drivers::hw::hal::Sleep;
use halos::pure::drivers::hw::testing::{assert_send, assert_sync};
use halos::pure::drivers::hw::wait::{self, Bound};
use halos::pure::drivers::hw::{BusAddr, DmaBuffer, Hal, Mmio, Reg};

fn clock() -> u64 {
    0
}

type Polling = PollingHal<fn() -> u64>;
type Busy = BusyWaitHal<fn() -> u64>;

/// A wait label for the generic futures below.
#[derive(Debug, Clone, Copy)]
struct Ready;

impl Label for Ready {
    const DEVICE: &'static str = "send-test";
    fn name(&self) -> &'static str {
        "Ready"
    }
}

const STATUS: Reg<u32> = Reg::new(0);

/// The shape of a driver's control path: owns its registers and a DMA
/// buffer, waits on a register with a bound, sleeps, touches DMA after.
async fn bring_up<H: Hal, M: Mmio, D: DmaBuffer>(hal: &H, regs: M, mut ring: D) -> u32 {
    let ready = wait::bit(
        hal,
        Ready,
        &regs,
        STATUS,
        Field::bit(0),
        true,
        Bound::new(Duration::from_millis(10), Duration::from_micros(100)),
    )
    .await;
    hal.sleep(Duration::from_micros(1)).await;
    ring.write_u32_le(0, u32::from(ready.is_ok()));
    regs.read(STATUS)
}

#[test]
fn handles_and_hals_are_send_and_sync() {
    let mut words = [0u64; 64];
    let base = words.as_mut_ptr().cast::<u8>();
    // SAFETY: `words` is ordinary memory this test owns for its whole
    // body, 8-byte aligned and 512 bytes long; nothing else touches it,
    // and nothing here is ever polled or read through these handles.
    let regs = unsafe { VolatileMmio::new(base, 64) };
    // SAFETY: as above, the upper 256 bytes; the "bus address" is never
    // handed to a device.
    let dma = unsafe { CoherentDma::new(base.wrapping_add(256), 256, BusAddr(0x1000)) };
    assert_send(&regs);
    assert_sync(&regs);
    assert_send(&dma);
    assert_sync(&dma);

    let polling: Polling = PollingHal::new(clock);
    let busy: Busy = BusyWaitHal::new(clock);
    assert_send(&polling);
    assert_sync(&polling);
    assert_send(&busy);
    assert_sync(&busy);

    // Sleep futures: `Deadline` for the polling Hal, `Ready` for the
    // busy-waiting one. Built and dropped, never polled.
    assert_send(&polling.sleep(Duration::from_millis(1)));
    assert_send(&busy.sleep(Duration::ZERO));

    // `hw`'s labelled waits over them.
    let bound = Bound::new(Duration::from_millis(1), Duration::from_micros(10));
    assert_send(&wait::until(&polling, Ready, bound, || Some(())));
    assert_send(&wait::bit(
        &polling,
        Ready,
        &regs,
        STATUS,
        Field::bit(0),
        true,
        bound,
    ));

    // A driver-shaped control future on each Hal, holding the register
    // handle and a DMA buffer across its awaits.
    assert_send(&bring_up(&polling, regs, dma));
    // SAFETY: as for `dma` above; a second view of the same unused bytes,
    // never read or written because the future is never polled.
    let dma2 = unsafe { CoherentDma::new(base.wrapping_add(256), 256, BusAddr(0x1000)) };
    assert_send(&bring_up(&busy, regs, dma2));
}
