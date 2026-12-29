//! The 8254 PIT through `halos-pit` against QEMU's `i8254` at ports
//! `0x40..=0x43`, polled (the PICs are masked, so channel 0's IRQ0 goes
//! nowhere).
//!
//! The crate's "wiring it into a kernel" sequence: check that channel 0
//! counts, read its status back, run `pit_calibrate_tsc()`'s channel-2
//! one-shot against the TSC the harness calibrated on the HPET, then the
//! clockevent operations (periodic, one-shot, disable) with a read-back
//! after each.

use halos::pure::drivers::hw::{PortIo, PortWindow, hal::block_on};
use halos::pure::drivers::pit::regs::{NMI_SC_PORT, PIT_PORT_BASE};
use halos::pure::drivers::pit::wire::calibrate::{PitSamples, pit_calibrate_tsc};
use halos::pure::drivers::pit::wire::gate::{gate_high_speaker_off, gate_low, out2};
use halos::pure::drivers::pit::{Access, Channel, Config, Controller, Mode, NmiSc, StatusInfo};

use crate::clock;
use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

/// `CAL_MS`: the `pit_calibrate_tsc()` window.
const CAL_MS: u32 = 10;
/// `CAL_PIT_LOOPS`.
const CAL_PIT_LOOPS: u32 = 1000;

fn status(
    pit: &Controller<PortWindow<crate::mmio::Ports>>,
    ch: Channel,
) -> core::result::Result<StatusInfo, Failure> {
    pit.read_back(ch)
        .map_err(|e| Failure::new(false, format_args!("read-back {ch:?}: {e}")))
}

/// Channel 0 counts, the read-back agrees with what was programmed, and the
/// channel-2 one-shot measures the TSC within 25 % of the HPET calibration.
pub fn clockevent_and_calibration(ctx: &mut Ctx) -> Result {
    let io = ctx.ports_for("pit");
    let pit = Controller::new(PortWindow::new(io, PIT_PORT_BASE), Config::pc());

    let first = block_on(pit.verify_counting(&ctx.hal, Channel::Ch0), || {})
        .map_err(|e| Failure::new(false, format_args!("channel 0 does not count: {e}")))?;
    let st = status(&pit, Channel::Ch0)?;
    println!("  ch0 counting (latched {first:#06x}); firmware left {st:?}");

    // pit_calibrate_tsc(): gate high, speaker off, channel 2 mode 0, sample
    // the TSC while OUT2 is low.
    let nmi_sc = NmiSc(io.inb(NMI_SC_PORT));
    io.outb(NMI_SC_PORT, gate_high_speaker_off(nmi_sc).raw());
    let before = clock::ticks();
    let latch = pit
        .channel2_oneshot_ms(CAL_MS)
        .ok_or_else(|| Failure::new(false, format_args!("no latch for {CAL_MS} ms")))?;
    let mut s = PitSamples::start(clock::ticks());
    let deadline = clock::now_ns() + 1_000_000_000;
    while !out2(NmiSc(io.inb(NMI_SC_PORT))) {
        s.sample(clock::ticks());
        ensure!(clock::now_ns() < deadline, "OUT2 never went high");
    }
    let after = clock::ticks();
    io.outb(NMI_SC_PORT, gate_low(NmiSc(io.inb(NMI_SC_PORT))).raw());
    let elapsed_khz = s.t2.wrapping_sub(s.t1) / u64::from(CAL_MS);
    let ref_khz = clock::frequency_hz() / 1000;
    let linux = pit_calibrate_tsc(&s, CAL_MS, CAL_PIT_LOOPS);
    println!(
        "  ch2 one-shot latch {latch:#06x}: {} reads, delta {}..{} ticks -> {elapsed_khz} kHz (pit_calibrate_tsc: {linux:?}; HPET says {ref_khz} kHz)",
        s.reads, s.tsc_min, s.tsc_max
    );
    // TCG's port reads are slow and jittery, so Linux's SMI heuristics may
    // reject the run; the elapsed window itself must still agree. The
    // window lies between the samples taken while OUT2 was low and the TSC
    // reads either side of the whole run: a vCPU descheduled by a busy host
    // widens that bracket rather than failing the check.
    let window = u64::from(CAL_MS) * ref_khz;
    let inner = s.t2.wrapping_sub(s.t1);
    let outer = after.wrapping_sub(before);
    ensure!(
        inner <= window + window / 4 && outer + outer / 4 >= window,
        "PIT window {CAL_MS} ms = {window} HPET-calibrated ticks, TSC saw {inner}..={outer}"
    );

    // pit_set_periodic(HZ = 1000).
    let l = pit
        .set_periodic(1000)
        .map_err(|e| Failure::new(false, format_args!("set_periodic: {e}")))?;
    let st = status(&pit, Channel::Ch0)?;
    let c = pit.read_count(Channel::Ch0);
    println!("  periodic 1000 Hz: latch {l:#06x}, {st:?}, count {c:#06x}");
    ensure!(
        st.mode == Mode::RateGenerator && st.access == Access::LsbMsb && !st.bcd,
        "periodic status {st:?}"
    );
    ensure!(c <= l, "count {c:#x} above latch {l:#x}");

    // pit_set_oneshot() + pit_next_event(0x7fff).
    pit.set_oneshot();
    pit.set_next_event(0x7fff)
        .map_err(|e| Failure::new(false, format_args!("set_next_event: {e}")))?;
    let st = status(&pit, Channel::Ch0)?;
    let c = pit.read_count(Channel::Ch0);
    println!("  one-shot 0x7fff: {st:?}, count {c:#06x}");
    ensure!(st.mode == Mode::SoftwareStrobe, "one-shot status {st:?}");
    ensure!(
        pit.set_next_event(0x8000).is_err(),
        "delta above MAX_DELTA accepted"
    );

    // clockevent_i8253_disable(): mode 0, zero count, mode 0 again.
    pit.disable();
    let st = status(&pit, Channel::Ch0)?;
    println!("  disabled: {st:?}");
    // The datasheet sets NULL COUNT after the final mode write; QEMU's
    // i8254 does not model it (the read-back status it latches has bit 6
    // clear), so only the mode is checked.
    ensure!(
        st.mode == Mode::InterruptOnTerminalCount,
        "disabled status {st:?}"
    );
    Ok(())
}
