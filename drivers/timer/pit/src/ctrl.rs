//! The driver: Linux's clockevent operations over channel 0, the latch
//! read of the clocksource, the read-back command, channel 2 one-shot for
//! TSC calibration, and the "does it count at all" check.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::set_periodic`] | `pit_set_periodic()` |
//! | [`Controller::set_oneshot`] | `pit_set_oneshot()` |
//! | [`Controller::set_next_event`] | `pit_next_event()` |
//! | [`Controller::disable`] | `clockevent_i8253_disable()` |
//! | [`Controller::read_count`] | the latch and two reads of `i8253_read()` |
//! | [`Controller::channel2_oneshot`] | the channel 2 setup of `pit_calibrate_tsc()` / `quick_pit_calibrate()` |
//! | [`Controller::read_back`] | the 8254 read-back command (no Linux user; QEMU and every PC chipset implement it) |
//! | [`Controller::verify_counting`] | the reason behind `use_pit()`: a PIT whose clock the chipset gated off |

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Bound, Diag, Mmio, Sleep, wait};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::regs::{PIT_CH0, PIT_CH2, PIT_MODE, PIT_READBACK, Status};
use crate::wire::calibrate::latch_for_ms;
use crate::wire::ctl::{Channel, Control, ReadBackCmd, StatusInfo, latch_command};
use crate::wire::{MAX_DELTA, MIN_DELTA, latch_for_hz};

/// Every bound the control path uses, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// [`Controller::verify_counting`]: the latched count to change. One
    /// PIT tick is 838 ns; Linux has no such check (it trusts the
    /// chipset), so this is the bound a boot-time probe wants.
    pub counting: Bound,
    /// `CAL_MS`: the first `pit_calibrate_tsc()` window.
    pub calibrate: Duration,
    /// `CAL2_MS`: the second window.
    pub calibrate2: Duration,
}

impl Timeouts {
    /// The Linux values (and a 1 ms counting bound).
    pub const LINUX: Self = Self {
        counting: Bound::new(ms(1), us(10)),
        calibrate: ms(10),
        calibrate2: ms(50),
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The chip is an 8254 (has the read-back command). Every PC since
    /// the AT and QEMU's `i8254` are; an 8253 refuses [`Controller::read_back`].
    pub is_8254: bool,
    /// The wait bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// A PC's 8254 at ports `0x40..=0x43`. There is no PCI table: the PIT
    /// is at a fixed address on every PC.
    #[must_use]
    pub const fn pc() -> Self {
        Self {
            is_8254: true,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// The chip. Holds the register handle and the configuration; the chip
/// keeps every other piece of state. All methods take `&self`; exclusion
/// between them is the caller's (`i8253_lock`).
#[derive(Debug)]
pub struct Controller<M: Mmio> {
    regs: M,
    cfg: Config,
}

impl<M: Mmio> Controller<M> {
    /// Attach. Touches nothing: the PIT has no identification register.
    #[inline]
    pub const fn new(regs: M, cfg: Config) -> Self {
        Self { regs, cfg }
    }

    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The register handle.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }

    /// Write a control word then a 16-bit count, LSB first (every Linux
    /// sequence has this shape).
    #[inline]
    fn program(&self, ctl: Control, count: u16) {
        self.regs.write(PIT_MODE, ctl.encode());
        let data = hw::Reg::<u8>::new(ctl.channel.offset());
        self.regs.write(data, count as u8);
        self.regs.write(data, (count >> 8) as u8);
    }

    /// `pit_set_periodic()`: channel 0 in mode 2 at `hz` ("binary, mode
    /// 2, LSB/MSB, ch 0": `0x34`, `PIT_LATCH & 0xff`, `PIT_LATCH >> 8`).
    /// Returns the latch programmed.
    pub fn set_periodic(&self, hz: u32) -> Result<u16> {
        let latch = latch_for_hz(hz)?;
        self.program(Control::PERIODIC_CH0, latch);
        Ok(latch)
    }

    /// `pit_set_oneshot()`: channel 0 to mode 4 (`0x38`); no count yet,
    /// [`set_next_event`](Self::set_next_event) supplies it.
    pub fn set_oneshot(&self) {
        self.regs.write(PIT_MODE, Control::ONESHOT_CH0.encode());
    }

    /// `pit_next_event(delta)`: the count for channel 0, LSB then MSB.
    /// `delta` must be within the bounds Linux registers the clockevent
    /// with (`0xF..=0x7FFF`).
    #[inline]
    pub fn set_next_event(&self, delta: u16) -> Result<()> {
        if !(MIN_DELTA..=MAX_DELTA).contains(&delta) {
            return Err(Invalid::Delta(delta).into());
        }
        self.regs.write(PIT_CH0, delta as u8);
        self.regs.write(PIT_CH0, (delta >> 8) as u8);
        Ok(())
    }

    /// `clockevent_i8253_disable()`: mode 0 with a zero count, then the
    /// mode again. "Writing the MODE register should stop the counter,
    /// according to the datasheet ... some virtual implementations
    /// differ, and the MODE change doesn't have any effect until either
    /// the counter is written (KVM in-kernel PIT) or the next interrupt
    /// (QEMU) ... So: write the MODE and then load the counter, which
    /// ensures that the IRQ is stopped on those buggy virt
    /// implementations. And then write the MODE again, which is the right
    /// way to stop it."
    pub fn disable(&self) {
        self.program(Control::SHUTDOWN_CH0, 0);
        self.regs.write(PIT_MODE, Control::SHUTDOWN_CH0.encode());
    }

    /// Channel 2 in mode 0 counting `count` down once (`pit_calibrate_tsc()`
    /// / `quick_pit_calibrate()`: `0xb0`, LSB, MSB; a count of 0 means
    /// 65536). The gate on port `0x61` must be high for it to count
    /// ([`crate::wire::gate::gate_high_speaker_off`]); OUT goes high at
    /// terminal count ([`crate::wire::gate::out2`]).
    pub fn channel2_oneshot(&self, count: u16) {
        self.program(Control::CALIBRATE_CH2, count);
    }

    /// [`channel2_oneshot`](Self::channel2_oneshot) for a window of `ms`
    /// milliseconds (`CAL_LATCH`, `CAL2_LATCH`); `None` above 54 ms.
    pub fn channel2_oneshot_ms(&self, ms: u32) -> Option<u16> {
        let latch = latch_for_ms(ms)?;
        self.channel2_oneshot(latch);
        Some(latch)
    }

    /// Latch and read a channel's count (`i8253_read()`: `outb_p(0x00,
    /// PIT_MODE); count = inb_p(PIT_CH0); count |= inb_p(PIT_CH0) << 8`).
    /// Sync; three port accesses that must not interleave with another
    /// access to the chip.
    #[inline]
    pub fn read_count(&self, channel: Channel) -> u16 {
        self.regs.write(PIT_MODE, latch_command(channel));
        let data = hw::Reg::<u8>::new(channel.offset());
        let lo = self.regs.read(data);
        let hi = self.regs.read(data);
        u16::from(lo) | u16::from(hi) << 8
    }

    /// The 8254 read-back command for one channel's status: OUT, NULL
    /// COUNT and the mode/access it was programmed with. The count is not
    /// latched, so a following [`read_count`](Self::read_count) is
    /// unaffected.
    pub fn read_back(&self, channel: Channel) -> Result<StatusInfo> {
        if !self.cfg.is_8254 {
            return Err(Unsupported::ReadBack.into());
        }
        self.regs
            .write(PIT_READBACK, ReadBackCmd::status_of(channel).encode());
        let status: Status = self.regs.read(hw::Reg::<Status>::new(channel.offset()));
        // All ones is BCD counting in mode 7 with a null count: nothing
        // Linux (or this driver) programs, and what an empty port reads.
        if status.0 == u8::MAX {
            return Err(Error::Gone);
        }
        Ok(StatusInfo::decode(status))
    }

    /// Does the chip count at all? Latch the count, then poll until it
    /// differs, within [`Timeouts::counting`]. A count of `0xffff` is not
    /// progress: a counting chip shows it for one 838 ns tick, an empty
    /// port forever, so two in a row (polls are microseconds apart) are
    /// [`Error::Gone`] at once, also when the chip vanished after the
    /// first latch. One that never changes is a PIT whose clock the
    /// chipset gated off (`Error::Timeout { waiting_for: Wait::Counting,
    /// .. }`). Returns the first count read.
    pub async fn verify_counting<H: Sleep + Diag>(&self, hal: &H, channel: Channel) -> Result<u16> {
        const EMPTY: u16 = 0xffff;
        let first = self.read_count(channel);
        let mut prev = first;
        wait::until(hal, Wait::Counting, self.cfg.timeouts.counting, || {
            let now = self.read_count(channel);
            let seen = core::mem::replace(&mut prev, now);
            if now == EMPTY {
                (seen == EMPTY).then_some(Err(Error::Gone))
            } else {
                (now != first).then_some(Ok(first))
            }
        })
        .await
        .map_err(|e| if prev == EMPTY { Error::Gone } else { e.into() })?
    }

    /// Channel 2's data register, for a caller implementing
    /// `pit_verify_msb()` (`inb(0x42); inb(0x42) == val`): the two reads
    /// after a `0xb0` LSB/MSB programming return LSB then MSB.
    #[inline]
    pub fn read_ch2_byte(&self) -> u8 {
        self.regs.read(PIT_CH2)
    }
}
