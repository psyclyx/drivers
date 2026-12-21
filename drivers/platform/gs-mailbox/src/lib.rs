//! Whitechapel mailbox register family.
//!
//! Two directions share one payload bank. In the AoC transport the AP
//! receives on side one. In the GSA transport it receives on side zero.
//!
//! ## Layers
//!
//! [`regs`] defines a single common register map. [`Mailbox`] owns
//! interrupt routing, posting, shared payloads and acknowledgment.
//!
//! ## Who owns what
//!
//! The mailbox holds the register mapping. Clients supply the channel
//! allocation and coordinate the lifetime of any shared payload.
//!
//! ## Concurrency contract
//!
//! One owner per MMIO region. Serialize payload transactions through
//! reply delivery. IRQ-only posts can be coalesced and wake any number
//! of channels. Mask, drain and quiesce the peer before cutting clocks.
//!
//! ## Lifecycle
//!
//! Attach, install a receive mask, post and claim interrupts. Save
//! masks with `suspend`, restore them with `enable`. Sample a wake payload
//! with `shared_word` before dispatching pending events. The client owns
//! higher-level transaction state, power, DMA mapping and recovery.
//!
//! ## Wiring it into a kernel
//!
//! Map the mailbox bank on the local side and select the receive half
//! for that instance. Deliver enabled receive bits to their registered
//! owners. Keep payload storage live until the peer has acknowledged it.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep, wait};
use regs::{INTCR, INTGR, INTMR, INTSR, SHARED};
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use error::{Error, Invalid, Result, Wait};
/// Device label.
pub const DEVICE: &str = "gs-mailbox";
/// Number of channels in either direction.
pub const CHANNELS: u8 = 16;
/// Maximum shared words.
pub const WORDS: usize = 16;

/// Local receive interrupt bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Side {
    /// Host receives bank zero.
    Zero,
    /// Host receives bank one.
    One,
}

/// Receive flag placement. The transmit side always uses low bits.
/// linux: exynos-adv-tracer.c, intr-bitoffset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Half {
    /// Flags start at bit zero.
    Low = 0,
    /// Flags start at bit sixteen.
    High = 16,
}
impl Half {
    /// Decode a local channel mask.
    #[inline]
    #[must_use]
    pub const fn extract(self, word: u32) -> u16 {
        (word >> (self as u8)) as u16
    }
    /// Convert flags to a hardware mask.
    #[inline]
    #[must_use]
    pub const fn place(self, bits: u16) -> u32 {
        (bits as u32) << (self as u8)
    }
}

/// One instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Local interrupt bank.
    pub receive: Side,
    /// Number of implemented shared words.
    pub words: u8,
}

impl Config {
    /// Whitechapel AoC mailbox geometry.
    pub const AOC: Self = Self {
        receive: Side::One,
        words: 8,
    };
    /// ACPM shared-SRAM queue doorbells.
    pub const ACPM: Self = Self {
        receive: Side::Zero,
        words: 0,
    };
    /// DBGC firmware manages its own variable-length register windows.
    pub const DBGC: Self = Self {
        receive: Side::One,
        words: 0,
    };
    /// GSA command mailbox geometry.
    pub const GSA: Self = Self {
        receive: Side::Zero,
        words: 16,
    };
}
/// Validated channel bit.
pub const fn channel(index: u8) -> Option<u16> {
    if index < CHANNELS {
        Some(1 << index)
    } else {
        None
    }
}
/// Snapshot and payload before the W1C.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// Channels claimed.
    pub pending: u16,
    data: [u32; WORDS],
    len: u8,
}
impl Event {
    /// Shared words before acknowledgment.
    pub fn data(&self) -> &[u32] {
        &self.data[..usize::from(self.len)]
    }
}
/// Register owner. Can also use borrowed MMIO.
#[derive(Clone)]
pub struct Mailbox<M> {
    half: Half,
    m: M,
    cfg: Config,
}
impl<M: Mmio> Mailbox<M> {
    /// Verify the geometry without touching the mailbox.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        Self::with_receive_half(m, cfg, Half::Low)
    }
    /// Bind a mailbox whose receive flags occupy a selected half word.
    pub fn with_receive_half(m: M, cfg: Config, half: Half) -> Result<Self> {
        if usize::from(cfg.words) > WORDS {
            return Err(Error::Invalid(Invalid::Length));
        }
        Ok(Self { half, m, cfg })
    }
    /// Access separately allocated data windows of this mailbox.
    pub const fn registers(&self) -> &M {
        &self.m
    }
    /// Return the resource when the transport is quiescent.
    pub fn into_registers(self) -> M {
        self.m
    }
    fn rx(&self, r: Reg<u32>) -> Reg<u32> {
        r.at(self.cfg.receive as usize, 32)
    }
    fn tx(&self, r: Reg<u32>) -> Reg<u32> {
        r.at(1 - self.cfg.receive as usize, 32)
    }
    fn flags(&self, r: Reg<u32>) -> Result<u32> {
        match self.m.read(r) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// Hardware layout.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Incoming channels, including masked interrupts.
    pub fn pending(&self) -> Result<u16> {
        Ok(self.half.extract(self.flags(self.rx(INTSR))?))
    }
    /// Channels which the remote has yet to acknowledge.
    pub fn outgoing(&self) -> Result<u16> {
        Ok(self.flags(self.tx(INTSR))? as u16)
    }
    /// Currently enabled local channels.
    pub fn enabled(&self) -> Result<u16> {
        Ok(!self.half.extract(self.flags(self.rx(INTMR))?))
    }
    /// Enable exactly the given local channel mask.
    pub fn enable(&mut self, mask: u16) -> Result<()> {
        let reg = self.rx(INTMR);
        let old = self.m.read(reg);
        if old == u32::MAX {
            return Err(Error::Gone);
        }
        self.m.write(
            reg,
            (old & !self.half.place(u16::MAX)) | self.half.place(!mask),
        );
        Ok(())
    }
    /// Limit delivery to enabled wake channels, returning the previous mask.
    pub fn suspend(&mut self, wake: u16) -> Result<u16> {
        let old = self.enabled()?;
        self.enable(old & wake)?;
        Ok(old)
    }
    /// Acknowledge selected interrupt bits without fetching payload data.
    pub fn ack(&mut self, mask: u16) -> Result<()> {
        let v = self.pending()? & mask;
        if v != 0 {
            self.m.write(self.rx(INTCR), self.half.place(v));
        }
        Ok(())
    }
    /// Ring a doorbell without changing the shared words.
    pub fn notify(&self, f: &(impl Barrier + ?Sized), mask: u16) -> Result<()> {
        if mask == 0 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        self.outgoing()?;
        self.kick(f, mask);
        Ok(())
    }
    fn kick(&self, f: &(impl Barrier + ?Sized), mask: u16) {
        f.fence(Fence::DmaWrite);
        self.m.write(self.tx(INTGR), u32::from(mask));
    }
    /// Post a payload when the shared bank is free. Pad unused words
    /// with zero to avoid leaking a previous message.
    pub fn post(&mut self, f: &(impl Barrier + ?Sized), mask: u16, words: &[u32]) -> Result<bool> {
        if !mask.is_power_of_two() {
            return Err(Error::Invalid(Invalid::Channel));
        }
        if words.len() > usize::from(self.cfg.words) {
            return Err(Error::Invalid(Invalid::Length));
        }
        if self.outgoing()? != 0 {
            return Ok(false);
        }
        for i in 0..usize::from(self.cfg.words) {
            self.m
                .write(SHARED.at(i, 4), words.get(i).copied().unwrap_or(0));
        }
        self.kick(f, mask);
        Ok(true)
    }
    /// Sample a peer-owned shared register without acknowledging any IRQ.
    /// Serialize with the receiver and use the PMU wake indication (or
    /// equivalent peer signal) to establish when a value is meaningful.
    pub fn shared_word(&self, f: &(impl Barrier + ?Sized), index: u8) -> Result<u32> {
        if index >= self.cfg.words {
            return Err(Invalid::Length.into());
        }
        f.fence(Fence::DmaRead);
        let word = self.m.read(SHARED.at(usize::from(index), 4));
        // Payloads can contain all ones. Use a flag register for liveness.
        self.pending()?;
        Ok(word)
    }

    /// Consume only selected channels. A payload of all ones is valid.
    pub fn take(&mut self, f: &(impl Barrier + ?Sized), mask: u16) -> Result<Option<Event>> {
        let pending = self.pending()? & mask;
        if pending == 0 {
            return Ok(None);
        }
        f.fence(Fence::DmaRead);
        let mut event = Event {
            pending,
            data: [0; WORDS],
            len: self.cfg.words,
        };
        for (i, d) in event
            .data
            .iter_mut()
            .take(usize::from(self.cfg.words))
            .enumerate()
        {
            *d = self.m.read(SHARED.at(i, 4));
        }
        self.pending()?;
        self.m.write(self.rx(INTCR), self.half.place(pending));
        Ok(Some(event))
    }
    /// Bounded wait to post shared payload words.
    pub async fn send<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        mask: u16,
        data: &[u32],
        bound: Bound,
    ) -> Result<()> {
        wait::until(h, Wait::Space, bound, || match self.post(h, mask, data) {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    /// Bounded wait for an incoming message on selected channels.
    pub async fn receive<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        mask: u16,
        bound: Bound,
    ) -> Result<Event> {
        if mask == 0 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        wait::until(h, Wait::Response, bound, || self.take(h, mask).transpose()).await?
    }
}
