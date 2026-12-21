//! A volatile legacy RPMB target for eMMC and UFS simulations. Enforces
//! command order, frame counts, region bounds, write counter and reliable
//! write selection. The host supplies a model-only tag function. Without
//! a provider this is an unprovisioned target. No key material or crypto.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use rpmb::{BLOCK, Frame, Geometry, Mac, Medium, Message, Nonce, SIZE};
use std::collections::BTreeMap;

/// Geometry and initial counter for a simulated partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Accessible blocks and maximum reliable transfer.
    pub geometry: Geometry,
    /// Initial persistent write count.
    pub counter: u32,
}

/// One fault on the next incoming response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Return a stale nonce.
    Nonce,
    /// Return an unexpected write count.
    Counter,
    /// Corrupt the authenticator after generation.
    Mac,
    /// Inject a device status.
    Result(u16),
}

#[derive(Debug, Clone, Copy)]
enum Pending {
    Counter(Nonce),
    Read(u16, u16, Nonce),
    Write(u16, u16, bool),
}

/// A sparse RAM-backed target. The simulator may remove power without
/// changing previously written data or the write counter.
#[derive(Debug, Clone)]
pub struct Target {
    cfg: ModelConfig,
    counter: u32,
    blocks: BTreeMap<u16, [u8; BLOCK]>,
    mac: Option<fn(&[Frame]) -> Mac>,
    pending: Option<Pending>,
    fault: Option<Fault>,
}

impl Target {
    /// A reset target. Bind a tag function with [`Self::set_provider`]
    /// to exercise signed exchanges.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            counter: cfg.counter,
            blocks: BTreeMap::new(),
            mac: None,
            pending: None,
            fault: None,
        }
    }
    /// Original configuration.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Select a simulated MAC provider, or leave the target unprovisioned.
    pub fn set_provider(&mut self, f: fn(&[Frame]) -> Mac) {
        self.mac = Some(f);
    }
    /// Current software write counter.
    #[must_use]
    pub const fn counter(&self) -> u32 {
        self.counter
    }
    /// Inject a single response fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Interrupt the sequence without undoing any committed writes.
    pub fn reset(&mut self) {
        self.pending = None;
    }

    fn in_range(&self, start: u16, count: u16) -> bool {
        count != 0
            && start
                .checked_add(count - 1)
                .is_some_and(|n| u32::from(n) < self.cfg.geometry.capacity)
    }
    fn write(&mut self, frames: &[Frame]) -> u16 {
        let Some(tag) = self.mac else { return 7 };
        let Some(last) = frames.last() else { return 1 };
        let addr = last.address();
        if usize::from(last.count()) != frames.len()
            || last.count() > self.cfg.geometry.write
            || !self.in_range(addr, last.count())
        {
            return 4;
        }
        if frames.iter().any(|f| {
            f.message() != Some(Message::Write) || f.address() != addr || f.count() != last.count()
        }) {
            return 1;
        }
        if frames.iter().any(|f| f.counter() != self.counter) || self.counter == u32::MAX {
            return 3;
        }
        if tag(frames) != last.mac() {
            return 2;
        }
        for (i, f) in frames.iter().enumerate() {
            let mut data = [0; BLOCK];
            data.copy_from_slice(f.data());
            self.blocks.insert(addr + i as u16, data);
        }
        self.counter += 1;
        0
    }
    /// Submit a host-to-target transfer, with the eMMC CMD23 flag if present.
    /// False indicates a malformed command at the transport level.
    pub fn send(&mut self, bytes: &[u8], reliable: bool) -> bool {
        if bytes.is_empty()
            || !bytes.len().is_multiple_of(SIZE)
            || bytes.len() / SIZE > usize::from(u16::MAX)
        {
            return false;
        }
        let frames: Vec<_> = bytes
            .as_chunks::<SIZE>()
            .0
            .iter()
            .map(|b| {
                let mut f = Frame::EMPTY;
                f.0.copy_from_slice(b);
                f
            })
            .collect();
        let first = &frames[0];
        let is_emmc = self.cfg.geometry.medium == Medium::Emmc;
        if reliable != (is_emmc && first.message() == Some(Message::Write)) {
            return false;
        }
        self.pending = Some(match first.message() {
            Some(Message::Read) if frames.len() == 1 && (first.count() == 0) == is_emmc => {
                Pending::Read(first.address(), first.count(), first.nonce())
            }
            Some(Message::Counter) if frames.len() == 1 => Pending::Counter(first.nonce()),
            Some(Message::Write) => Pending::Write(first.address(), self.write(&frames), false),
            Some(Message::Result) if frames.len() == 1 && first == &Frame::RESULT => {
                let Some(Pending::Write(addr, status, false)) = self.pending else {
                    return false;
                };
                Pending::Write(addr, status, true)
            }
            _ => return false,
        });
        true
    }

    /// Receive a target-to-host transfer. Data is made visible only
    /// after a full sequence, including a result request on writes.
    pub fn receive(&mut self, bytes: &mut [u8]) -> bool {
        if !bytes.len().is_multiple_of(SIZE) {
            return false;
        }
        let Ok(count @ 1..) = u16::try_from(bytes.len() / SIZE) else {
            return false;
        };
        let (kind, addr, mut nonce, mut result, mut counter) = match self.pending {
            Some(Pending::Counter(nonce)) if count == 1 => {
                (Message::CounterReply, 0, nonce, 0, self.counter)
            }
            Some(Pending::Write(addr, status, true)) if count == 1 => {
                (Message::WriteReply, addr, [0; 16], status, self.counter)
            }
            Some(Pending::Read(addr, n, nonce)) if n == 0 || n == count => {
                let status = if self.in_range(addr, count) && count <= self.cfg.geometry.read {
                    0
                } else {
                    4
                };
                (Message::ReadReply, addr, nonce, status, 0)
            }
            _ => return false,
        };
        self.pending = None;
        let fault = self.fault.take();
        match fault {
            Some(Fault::Nonce) => nonce[0] ^= 1,
            Some(Fault::Counter) => counter = counter.wrapping_add(1),
            Some(Fault::Result(status)) => result = status,
            _ => {}
        }
        if self.mac.is_none() {
            result = 7;
        }
        if self.counter == u32::MAX {
            result |= 0x80;
        }
        let n = if kind == Message::ReadReply { count } else { 0 };
        let mut frames =
            vec![Frame::new(kind, addr, n, nonce, counter, result); usize::from(count)];
        if kind == Message::ReadReply && matches!(result, 0 | 0x80) && self.in_range(addr, count) {
            for (i, f) in frames.iter_mut().enumerate() {
                if let Some(data) = self.blocks.get(&(addr + i as u16)) {
                    f.set_data(data);
                }
            }
        }
        if let Some(tag) = self.mac {
            let mut mac = tag(&frames);
            if fault == Some(Fault::Mac) {
                mac[0] ^= 1;
            }
            if let Some(last) = frames.last_mut() {
                last.set_mac(&mac);
            }
        }
        for (dst, f) in bytes.as_chunks_mut::<SIZE>().0.iter_mut().zip(&frames) {
            dst.copy_from_slice(&f.0);
        }
        true
    }
}

/// Noncryptographic fixture tag for DMA tests. Deliberately has no key
/// and no security properties. Never use for a physical device.
#[must_use]
pub fn fixture_tag(frames: &[Frame]) -> Mac {
    let mut tag = [0u8; 32];
    for (i, byte) in frames.iter().flat_map(Frame::authenticated).enumerate() {
        tag[i % 32] = tag[i % 32].rotate_left(1) ^ *byte;
    }
    tag
}
