//! Triggered voltage and current sampling. linux: max77779_vimon.c.
//! Read data after the VIMON interrupt, then rearm once consumers have
//! taken their copy. All sizes on the bus are in 16-bit words.
use crate::{Error, Fault, Invalid, Result, error::bus};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{Addr, Client, I2c};

const INT_STS: u8 = 0;
const MASK: u8 = 1;
const CTRL: u8 = 0x10;
const CFG: u8 = 0x60;
const TRIGGER: u8 = 0x62;
const RESULT: u8 = 0x6d;
const FIRST: u8 = 0x6f;
pub(crate) const PAGE: u8 = 0x70;
const WORDS: usize = 3 * 128 + 112;
/// Upper bound on a Linux-compatible acquisition.
pub const MAX_SAMPLES: u8 = 64;
/// A voltage and signed current in device units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pair {
    /// Battery voltage.
    pub voltage: u16,
    /// Battery current.
    pub current: i16,
}
impl Pair {
    /// Voltage in microvolts, truncated at 78,122 nV per LSB.
    pub const fn uv(self) -> u32 {
        ((self.voltage as u64) * 78_122 / 1_000) as u32
    }
    /// Signed current in milliamps, truncated towards zero at 781,250 nA per LSB.
    pub const fn ma(self) -> i32 {
        (self.current as i32) * 25 / 32
    }
}
/// A complete acquisition, borrowing caller storage.
#[derive(Debug)]
pub struct Capture<'a> {
    /// Index of the trigger in the logical trigger mask.
    pub reason: u8,
    bytes: &'a [u8],
}
impl Capture<'_> {
    /// Test the VIMON power-loop threshold without consuming the capture.
    pub fn exceeds(&self, ma: u16) -> bool {
        self.samples().any(|p| p.ma() > i32::from(ma))
    }
    /// Decode pairs in chronological order.
    pub fn samples(&self) -> impl ExactSizeIterator<Item = Pair> + '_ {
        self.bytes.as_chunks::<4>().0.iter().map(|v| Pair {
            voltage: u16::from_le_bytes([v[0], v[1]]),
            current: i16::from_le_bytes([v[2], v[3]]),
        })
    }
}
/// Logical bits 0..6 are immediate, OILO1/2, UVLO1/2, voltage and
/// current. Bits 7..12 are the average, minimum and maximum triggers
/// for voltage and then current. Skip the hardware's reserved bit seven.
pub const fn trigger(mask: u16) -> Option<u16> {
    if mask == 0 || mask > 0x1fff {
        return None;
    }
    Some((mask & 0x7f) | ((mask & 0x1f80) << 1))
}
/// Sampling engine and ownership of the last result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Attached without disturbing a firmware capture.
    Attached,
    /// Disabling the engine. Retry stop or reconfigure after interruption.
    Stopping,
    /// Masked, stopped and available for firmware staging.
    Stopped,
    /// Parameters programmed with stale events cleared.
    Configured,
    /// The start write or interrupt unmask may already have arrived.
    Arming,
    /// Waiting for a completed burst.
    Running,
    /// The worker owns the masked result, possibly after acknowledging it.
    Reading,
    /// Burst delivered. Arm to start a new capture.
    Held,
}
hw::staged! {
    State {
        Attached => Attached,
        Stopping => Reset,
        Stopped => Stopped,
        Configured => Configured,
        Arming => Configured,
        Running => Running,
        Reading => Running,
        Held => Configured,
    }
}

/// A contiguous part of a capture. The fourth page ends at lane 111.
pub(crate) fn window(first: usize, remaining: usize) -> Option<(u16, u8, usize)> {
    if first >= WORDS || remaining == 0 {
        return None;
    }
    let lane = first % 128;
    let n = (128 - lane).min(WORDS - first).min(remaining);
    Some(((first / 128) as u16, 0x80 + lane as u8, n))
}

/// Exclusive owner of the sampling engine and page selector.
pub struct Monitor {
    pub(crate) c: Client,
    state: State,
}
impl Monitor {
    /// Attach without disturbing an ongoing acquisition.
    pub const fn new(addr: Addr) -> Self {
        Self {
            c: Client::new(addr),
            state: State::Attached,
        }
    }
    /// Recovery point after an interruption.
    pub const fn state(&self) -> State {
        self.state
    }

    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<u16> {
        self.c.read_reg16_le(b, h, r).await.map_err(bus)
    }
    async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, r, v).await.map_err(bus)
    }
    async fn checked<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        mask: u16,
        v: u16,
    ) -> Result<()> {
        self.write(b, h, r, v).await?;
        if self.read(b, h, r).await? & mask != v & mask {
            return Err(Fault::Mismatch(r).into());
        }
        Ok(())
    }
    // linux: max77779_vimon_irq. Only bit 0 is W1C. This is safe to
    // repeat while the engine is stopped or holding a completed burst.
    async fn clear<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.read(b, h, INT_STS).await? & 1 != 0 {
            self.write(b, h, INT_STS, 1).await?;
            if self.read(b, h, INT_STS).await? & 1 != 0 {
                return Err(Fault::Mismatch(INT_STS).into());
            }
        }
        Ok(())
    }
    /// Program a bounded burst with the VIO and top-fault stop conditions.
    /// Discards any prior measurement. If interrupted in [`State::Arming`],
    /// finish with [`Self::arm`] to preserve a burst that already completed.
    /// linux: max77779_vimon_init, vimon_update_callback_mask.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: u16,
        count: u8,
    ) -> Result<()> {
        let triggers = trigger(mask).ok_or(Error::Invalid(Invalid::Capture))?;
        if !(1..=MAX_SAMPLES).contains(&count) {
            return Err(Error::Invalid(Invalid::Capture));
        }
        self.stop(b, h).await?;
        self.checked(b, h, CFG, 0xffff, 0xc000 | u16::from(count))
            .await?;
        self.checked(b, h, TRIGGER, 0xff7f, triggers).await?;
        enter(h, &mut self.state, State::Configured);
        self.arm(b, h).await
    }

    async fn active<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        // CTRL can clear between the write and read for immediate triggers.
        // Read the latch second so a completion between reads also counts.
        Ok(self.read(b, h, CTRL).await? & 1 != 0 || self.read(b, h, INT_STS).await? & 1 != 0)
    }

    /// Start another burst and unmask sample-ready interrupts. A retry
    /// checks for an accepted trigger before issuing another. Calling
    /// from [`State::Reading`] explicitly discards the buffered data.
    pub async fn arm<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let issue = match self.state {
            State::Arming => !self.active(b, h).await?,
            State::Held | State::Configured => true,
            State::Reading => {
                self.clear(b, h).await?;
                true
            }
            _ => return Err(Invalid::State.into()),
        };
        if issue {
            enter(h, &mut self.state, State::Arming);
            self.write(b, h, CTRL, 1).await?;
            if !self.active(b, h).await? {
                return Err(Fault::Mismatch(CTRL).into());
            }
        }
        self.checked(b, h, MASK, 1, 0).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Discard a pending sample, stop acquisition and leave the output
    /// masked. Firmware staging may reuse the buffer only after success.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.checked(b, h, MASK, 1, 1).await?;
        self.checked(b, h, CTRL, 1, 0).await?;
        self.clear(b, h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Sample-ready on the bus worker, including an interrupted drain.
    /// Does not read the window or acknowledge the parent.
    pub async fn ready<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        match self.state {
            State::Running | State::Attached => Ok(self.read(b, h, INT_STS).await? & 1 != 0),
            State::Reading => Ok(true),
            State::Held | State::Stopped => Ok(false),
            _ => Err(Invalid::State.into()),
        }
    }

    /// Mask, acknowledge and drain one completed burst. Supply four bytes
    /// per sample. On an interrupted read retry the capture in full. The
    /// buffer belongs to the monitor until this function succeeds.
    /// linux: max77779_vimon_irq and max77779_vimon_handle_data.
    pub async fn capture<'a, B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        out: &'a mut [u8],
    ) -> Result<Capture<'a>> {
        if !self.ready(b, h).await? {
            return Err(Invalid::State.into());
        }
        if self.state != State::Reading {
            self.checked(b, h, MASK, 1, 1).await?;
            enter(h, &mut self.state, State::Reading);
        }
        self.clear(b, h).await?;
        let status = self.read(b, h, RESULT).await?;
        let mut first = usize::from(self.read(b, h, FIRST).await?);
        let count = status & 0x1ff;
        if count == 0 || count > u16::from(MAX_SAMPLES) || first >= WORDS {
            return Err(Fault::Capture.into());
        }
        let bytes = out
            .get_mut(..usize::from(count) * 4)
            .ok_or(Error::Invalid(Invalid::Capture))?;
        let mut done = 0;
        while done < bytes.len() {
            let (page, start, words) =
                window(first, (bytes.len() - done) / 2).ok_or(Fault::Capture)?;
            let end = done + words * 2;
            self.checked(b, h, PAGE, 3, page).await?;
            self.c
                .write_read(b, h, &[start], &mut bytes[done..end])
                .await
                .map_err(bus)?;
            done = end;
            first = (first + words) % WORDS;
        }
        enter(h, &mut self.state, State::Held);
        Ok(Capture {
            reason: ((status >> 9) & 15) as u8,
            bytes,
        })
    }
}
