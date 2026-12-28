//! Program memory update. `nu1669_upgrade_firmware` and `write_mtp_*`.
use crate::wire::reg;
use crate::{Controller, Error, Fault, Invalid, Result, State, Wait};
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    wait::{Paced, delay},
};
use i2c::I2c;

const TM_CUST: u16 = 0x1f23;
const TM_GEN_DIG: u16 = 0x1002;
const MCU_MTP_CTRL: u16 = 0x4918;
const MTP_LOCK: u16 = 0x008c;
const MTP_WDATA0: u16 = 0x001c;
const MTP_CTRL0: u16 = 0x0017;
const MTP_CTRL2: u16 = 0x0019;
const MTP_CMD: u16 = 0x001a;
const MTP_STAT: u16 = 0x001b;
const PATTERN: u8 = 0x88;

/// Test mode with the MCU halted and memory access requested.
const UNLOCK: [(u16, u8); 10] = [
    (TM_CUST, 0x00),
    (TM_CUST, 0x2d),
    (TM_CUST, 0xd2),
    (TM_CUST, 0x22),
    (TM_CUST, 0xdd),
    (TM_GEN_DIG, 0x88),
    (reg::SP_CTRL0, 0x40),
    (0x4a28, 0x01),
    (0x4a30, 0x61),
    (MCU_MTP_CTRL, 0x80),
];
/// Release memory, reset the chip and leave test mode.
const RELEASE: [(u16, u8); 9] = [
    (MTP_CMD, 0),
    (MTP_CTRL0, 0),
    (MCU_MTP_CTRL, 0),
    (TM_GEN_DIG, 0x08),
    (0x5000, 1),
    (0x5008, 3),
    (reg::SP_CTRL0, 0),
    (TM_GEN_DIG, 0),
    (TM_CUST, 0),
];

/// A firmware file from the caller.
#[derive(Clone, Copy, Debug)]
pub struct Image<'a>(&'a [u8]);
impl<'a> Image<'a> {
    /// Check the shape. Whole words, with the inverted version twelve
    /// bytes from the end.
    pub fn new(data: &'a [u8]) -> Result<Self> {
        let image = Self(data);
        if data.len() < 16
            || !data.len().is_multiple_of(4)
            || matches!(image.version(), 0 | u8::MAX)
        {
            return Err(Invalid::Image.into());
        }
        Ok(image)
    }
    /// Version the chip reports for this image.
    #[must_use]
    pub const fn version(&self) -> u8 {
        !self.0[self.0.len() - 12]
    }
}
/// Outcome of a successful call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Programmed {
    /// The chip already ran this version.
    Current,
    /// Written, restarted and checked.
    Updated,
}
impl Controller {
    /// Write program memory if the version differs. Both power paths must
    /// be stopped. The caller sets the boost supply to 5.5 V, waits 100 ms
    /// before the call and removes the supply after it. After a failure or
    /// cancellation, remove the supply, then call again.
    pub async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
    ) -> Result<Programmed> {
        if !matches!(self.state, State::Attached | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        let r = self.update(b, h, image).await;
        let next = match r {
            Ok(_) => State::Stopped,
            Err(Error::Gone) => State::Gone,
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        r
    }
    async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        image: Image<'_>,
    ) -> Result<Programmed> {
        let wake = self.cfg.timeouts.wake;
        self.write(b, h, reg::SP_CTRL0, 0x80).await?;
        delay(h, wake).await;
        self.write(b, h, reg::LENGTH, PATTERN).await?;
        delay(h, wake).await;
        let mut v = [0];
        self.read(b, h, reg::LENGTH, &mut v).await?;
        if v != [PATTERN] {
            return Err(Fault::Access.into());
        }
        match self.identity(b, h).await {
            Ok(()) => {
                if self.checksum(b, h).await? == image.version() {
                    return Ok(Programmed::Current);
                }
            }
            // An empty or foreign chip is written without a check.
            Err(Error::Unsupported(_)) => {}
            Err(e) => return Err(e),
        }
        self.sequence(b, h, &UNLOCK).await?;
        let mut wait = Paced::start(h, Wait::Unlock, self.cfg.timeouts.unlock);
        loop {
            self.read(b, h, MTP_LOCK, &mut v).await?;
            if v[0] & 3 == 2 {
                wait.ready(());
                break;
            }
            wait.not_yet(v[0]).await?;
        }
        let words = image.0.as_chunks::<4>().0;
        // All sectors, address zero.
        self.sequence(b, h, &[(0x12, 0xff), (0x10, 0), (0x11, 0)])
            .await?;
        if let Some(first) = words.first() {
            self.word(b, h, *first).await?;
        }
        self.sequence(b, h, &[(MTP_CTRL0, 1), (MTP_CTRL2, 1), (MTP_CTRL2, 0)])
            .await?;
        self.written(b, h).await?;
        // Streaming mode starts with the first word again.
        self.write(b, h, MTP_CMD, 0x5a).await?;
        for w in words {
            self.word(b, h, *w).await?;
            self.written(b, h).await?;
        }
        self.sequence(b, h, &RELEASE).await?;
        // The restarted firmware does not know about an old transfer.
        delay(h, self.cfg.timeouts.restart).await;
        self.identity(b, h).await?;
        let got = self.checksum(b, h).await?;
        if got != image.version() {
            return Err(Fault::Firmware(got).into());
        }
        Ok(Programmed::Updated)
    }
    async fn sequence<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        writes: &[(u16, u8)],
    ) -> Result<()> {
        for (at, v) in writes {
            self.write(b, h, *at, *v).await?;
        }
        Ok(())
    }
    async fn word<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        w: [u8; 4],
    ) -> Result<()> {
        for (at, v) in (MTP_WDATA0..).zip(w.iter().rev()) {
            self.write(b, h, at, *v).await?;
        }
        Ok(())
    }
    async fn written<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Program, self.cfg.timeouts.program);
        loop {
            let mut v = [0];
            self.read(b, h, MTP_STAT, &mut v).await?;
            if v[0] & 0x80 == 0 {
                return wait.ready(Ok(()));
            }
            wait.not_yet(v[0]).await?;
        }
    }
}
