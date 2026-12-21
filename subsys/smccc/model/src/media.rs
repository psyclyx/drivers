//! Independent Samsung media protection endpoint. Embed one in the
//! simulated engine, forward [`crate::Endpoint`] input and output, and
//! publish [`Service::complete`] at [`crate::COMPLETE`].
//! linux: exynos-smc.h, mfc_core_ops.c, bigo.c.
use smccc::Registers;

/// One accepted secure-world change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Engine access switched.
    Engine(bool),
    /// MFC firmware ownership changed.
    Firmware(bool),
}

/// Failure at the next monitor entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The operation is refused with the supplied nonzero code.
    Deny(u32),
    /// The operation executes but its transport completion is lost.
    LostAck,
}

/// A single serialized engine and its optional secure firmware region.
pub struct Service {
    id: u32,
    iova: Option<u32>,
    engine: bool,
    image: bool,
    input: Option<Registers>,
    calls: Vec<Registers>,
    reply: Registers,
    complete: bool,
    next: Option<Fault>,
}

impl Service {
    /// Match raw engine IDs and, for MFC, the secure firmware IOVA.
    pub const fn new(id: u32, iova: Option<u32>) -> Self {
        Self {
            id,
            iova,
            engine: false,
            image: false,
            input: None,
            calls: Vec::new(),
            reply: [0; 8],
            complete: false,
            next: None,
        }
    }

    /// Schedule one fault.
    pub fn inject(&mut self, fault: Fault) {
        self.next = Some(fault);
    }

    /// Calls that actually crossed the simulation boundary.
    pub fn calls(&self) -> &[Registers] {
        &self.calls
    }

    /// Last hardware-side engine state, independent of transport delivery.
    pub const fn engine(&self) -> bool {
        self.engine
    }

    /// Last hardware-side MFC firmware state.
    pub const fn firmware(&self) -> bool {
        self.image
    }

    /// Stage a frame for the next entry.
    pub fn input(&mut self, r: Registers) {
        self.input = Some(r);
        self.complete = false;
        self.reply = [0; 8];
    }

    /// Response registers.
    pub const fn output(&self) -> Registers {
        self.reply
    }

    /// The operation completed and its reply is available.
    pub const fn complete(&self) -> bool {
        self.complete
    }

    /// Execute the staged operation on a write to [`crate::ENTER`].
    /// Refuse ownership changes while the model still has live DMA.
    pub fn enter(&mut self, selector: u32, idle: bool) -> Option<Change> {
        let frame = self.input.take()?;
        self.calls.push(frame);
        let fault = self.next.take();
        self.complete = fault != Some(Fault::LostAck);
        self.reply[0] = u64::from(u32::MAX);
        if let Some(Fault::Deny(status)) = fault {
            self.reply[0] = u64::from(status.max(1));
            return None;
        }
        if !idle || frame[0] != u64::from(selector) {
            return None;
        }
        let change = match frame {
            [0x8200_2010, 0, id, on @ 0..=1, 0, 0, 0, 0]
                if id == u64::from(self.id) && (on == 0 || self.iova.is_none() || self.image) =>
            {
                self.engine = on != 0;
                Change::Engine(self.engine)
            }
            [op @ (0x8200_2112 | 0x8200_2113), addr, 0, 0, 0, 0, 0, 0]
                if !self.engine && self.iova.map(u64::from) == Some(addr) =>
            {
                self.image = op == 0x8200_2112;
                Change::Firmware(self.image)
            }
            _ => return None,
        };
        self.reply[0] = 0;
        Some(change)
    }
}
