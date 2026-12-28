//! Doorbells between the processor and the CPUs.
//!
//! Two control processors of the SM8850 (PDP0 and PDP1) share one receive
//! block and one interrupt. So the two directions are separate values:
//! one [`Receiver`] and [`Irq`] for the receive block, one [`Sender`] for
//! each processor.
use crate::{Error, Invalid, Result, regs};
use hw::Mmio;

/// Channels of a mailbox.
pub const CHANNELS: u8 = 8;

/// Doorbells to one processor.
#[derive(Clone, Copy, Debug)]
pub struct Sender<M> {
    m: M,
}
impl<M: Mmio> Sender<M> {
    /// The `tx` window.
    pub const fn new(m: M) -> Self {
        Self { m }
    }
    /// Ring a channel. The write comes after all writes before it.
    /// linux: `qcom_cpucp_mbox_send_data()`.
    pub fn ring(&self, channel: u8, value: u32) -> Result<()> {
        if channel >= CHANNELS {
            return Err(Invalid::Channel(channel).into());
        }
        self.m
            .write(regs::COMMAND.at(usize::from(channel), 8), value);
        Ok(())
    }
}
/// Switches the channels of a receive block.
#[derive(Debug)]
pub struct Receiver<M> {
    m: M,
    enabled: u64,
}
impl<M: Mmio> Receiver<M> {
    /// The `rx` window. Nothing is read or written.
    pub const fn new(m: M) -> Self {
        Self { m, enabled: 0 }
    }
    /// All channels off and cleared, then routed to the interrupt.
    /// linux: `qcom_cpucp_mbox_probe()`, which clears no channel, as it
    /// writes zero. Here old rings are dropped.
    pub fn start(&mut self) -> Result<()> {
        self.enabled = 0;
        self.m.write(regs::ENABLE, 0);
        self.m.write(regs::CLEAR, u64::MAX);
        self.m.write(regs::MAP, u64::MAX);
        self.check()
    }
    /// Channels that can interrupt.
    pub const fn enabled(&self) -> u64 {
        self.enabled
    }
    /// Let a channel interrupt, or not.
    /// linux: `qcom_cpucp_mbox_startup()`, `qcom_cpucp_mbox_shutdown()`.
    pub fn enable(&mut self, channel: u8, on: bool) -> Result<()> {
        if channel >= CHANNELS {
            return Err(Invalid::Channel(channel).into());
        }
        let bit = 1 << channel;
        self.enabled = if on {
            self.enabled | bit
        } else {
            self.enabled & !bit
        };
        self.m.write(regs::ENABLE, self.enabled);
        self.check()
    }
    /// Write the channels again after a power loss.
    pub fn restore(&mut self) -> Result<()> {
        self.m.write(regs::MAP, u64::MAX);
        self.m.write(regs::ENABLE, self.enabled);
        self.check()
    }
    /// No channel interrupts any more.
    pub fn stop(&mut self) -> Result<()> {
        self.enabled = 0;
        self.m.write(regs::ENABLE, 0);
        self.check()
    }
    // Only eight channels exist, so all ones is no device.
    fn check(&self) -> Result<()> {
        if self.m.read(regs::ENABLE) == u64::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }
}
/// Channels that rang, with their commands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rings {
    channels: u8,
    data: [u64; CHANNELS as usize],
}
impl Rings {
    /// If no channel rang. The interrupt was not from here.
    pub const fn is_empty(&self) -> bool {
        self.channels == 0
    }
    /// The command, if this channel rang.
    pub fn get(&self, channel: u8) -> Option<u64> {
        let on = channel < CHANNELS && self.channels & 1 << channel != 0;
        on.then(|| self.data[usize::from(channel)])
    }
    /// Channel and command of each ring.
    pub fn iter(&self) -> impl Iterator<Item = (u8, u64)> + '_ {
        (0..CHANNELS).filter_map(|c| Some((c, self.get(c)?)))
    }
}
/// The interrupt side of a receive block.
#[derive(Clone, Copy, Debug)]
pub struct Irq<M> {
    m: M,
}
impl<M: Mmio> Irq<M> {
    /// The same window as the [`Receiver`].
    pub const fn new(m: M) -> Self {
        Self { m }
    }
    /// Take the rings of the channels in `mask`. A channel is cleared after
    /// its command is read, and only that one.
    /// linux: `qcom_cpucp_mbox_irq_fn()`. The vendor driver clears all
    /// channels at the first one and can lose a ring.
    pub fn take(&self, mask: u8) -> Result<Rings> {
        let status = self.m.read(regs::STATUS);
        if status == u64::MAX {
            return Err(Error::Gone);
        }
        let mut rings = Rings {
            channels: status as u8 & mask,
            ..Rings::default()
        };
        for c in 0..CHANNELS {
            if rings.channels & 1 << c != 0 {
                let n = usize::from(c);
                rings.data[n] = self.m.read(regs::DATA.at(n, 8));
                self.m.write(regs::CLEAR, 1 << c);
            }
        }
        // A command may be all ones, the status not.
        if !rings.is_empty() && self.m.read(regs::STATUS) == u64::MAX {
            return Err(Error::Gone);
        }
        Ok(rings)
    }
}
