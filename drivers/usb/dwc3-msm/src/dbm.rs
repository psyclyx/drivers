//! DBM 1.5 endpoint bridge for a separately owned BAM. The BAM client
//! owns data FIFOs. The DWC3 gadget owner reserves each endpoint,
//! allocates its two TRBs and issues the command returned by
//! [`Dbm::prepare`]. Quiesce both engines before releasing a channel.
use crate::{Invalid, Result, Timeouts, Unsupported, regs as r};
use core::time::Duration;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Instant, Mmio, Segment, Sleep, wait};

/// A posted global or channel reset, retained through cancellation
/// and a failed release readback. The register is shared by all pipes.
pub(super) struct Pulse {
    bit: u8,
    until: Instant,
}

async fn pulse(
    h: &(impl Sleep + ?Sized),
    m: &impl Mmio,
    pending: &mut Option<Pulse>,
    bit: u8,
    delay: Duration,
) -> Result<()> {
    if let Some(p) = pending {
        if p.bit != bit {
            return Err(Invalid::Busy.into());
        }
    } else {
        let mask = 1 << bit;
        r::update(m, r::SOFT_RESET, mask, mask)?;
        *pending = Some(Pulse {
            bit,
            until: h.now() + delay,
        });
    }
    finish(h, m, pending).await
}

pub(super) async fn finish(
    h: &(impl Sleep + ?Sized),
    m: &impl Mmio,
    pending: &mut Option<Pulse>,
) -> Result<()> {
    if let Some(p) = pending {
        wait::delay(h, p.until - h.now()).await;
        r::update(m, r::SOFT_RESET, 1 << p.bit, 0)?;
        *pending = None;
    }
    Ok(())
}

pub(super) async fn reset(
    h: &(impl Sleep + ?Sized),
    m: &impl Mmio,
    pending: &mut Option<Pulse>,
    delay: Duration,
) -> Result<()> {
    // linux: dwc3_msm_block_reset, DBM 1.5.
    pulse(h, m, pending, r::DBM_SFT_RST.trailing_zeros() as u8, delay).await?;
    r::update(m, r::GENERAL_CFG, r::DBM_EN, r::DBM_EN)?;
    r::update(m, r::DATA_FIFO_ADDR_EN, 0xff, 0xff)?;
    r::update(m, r::DATA_FIFO_SIZE_EN, 0xff, 0xff)
}

hw::flags! {
    /// DBM endpoint configuration bits.
    pub struct Flags(u32) {
        /// Produce data for BAM.
        PRODUCER = 8, "DBM_PRODUCER";
        /// Suppress writeback.
        DISABLE_WB = 9, "DBM_DISABLE_WB";
        /// Use the internal RAM.
        INTERNAL = 10, "DBM_INT_RAM_ACC";
    }
}
/// One DBM endpoint assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pipe {
    /// DBM endpoint, zero through seven.
    pub channel: u8,
    /// Physical DWC3 endpoint, two through 31.
    pub endpoint: u8,
    /// Mapped data FIFO, up to 65535 bytes.
    pub fifo: Segment,
    /// BAM mode.
    pub flags: Flags,
    /// Raise completion IRQ, available on channels zero through three.
    pub ioc: bool,
}

fn valid(s: Segment) -> bool {
    s.addr.is_aligned(4)
        && !s.is_empty()
        && s.len <= 0xffff
        && s.len.is_multiple_of(4)
        && s.addr.0.checked_add(u64::from(s.len)).is_some()
}
impl Pipe {
    /// DBM EP_CFG value including the enable strobe.
    pub fn encode(self) -> Result<u32> {
        if self.channel >= 8 || !(2..32).contains(&self.endpoint) || self.flags.0 & !0x700 != 0 {
            return Err(Invalid::Channel.into());
        }
        if self.channel == 7 && self.flags.contains(Flags::PRODUCER) {
            return Err(Unsupported::Producer.into());
        }
        if self.channel >= 4 && self.ioc {
            return Err(Unsupported::LowChannels.into());
        }
        if !valid(self.fifo) {
            return Err(Invalid::Dma.into());
        }
        Ok(self.flags.0 | (u32::from(self.endpoint) << 1) | 1)
    }
}

/// One owner per DBM block, active after [`crate::Controller::start`]
/// in device mode with [`crate::Config::dbm`] selected.
pub struct Dbm<M> {
    mmio: M,
    event: Segment,
    slots: [u8; 8],
    active: u8,
    reset: Option<Pulse>,
    timeouts: Timeouts,
}
impl<M: Mmio> Dbm<M> {
    /// Mirror the regular DWC3 event ring's mapping. Its ownership
    /// remains with the core.
    pub fn new(mmio: M, event: Segment, timeouts: Timeouts) -> Result<Self> {
        if !valid(event) {
            return Err(Invalid::Dma.into());
        }
        Ok(Self {
            mmio,
            event,
            slots: [0; 8],
            active: 0,
            reset: None,
            timeouts,
        })
    }
    /// Mapped physical endpoint for this DBM channel.
    #[must_use]
    pub fn endpoint(&self, channel: u8) -> Option<u8> {
        self.slots
            .get(usize::from(channel))
            .copied()
            .filter(|&ep| ep != 0)
    }
    /// Channel that still owns the shared SOFT_RESET register.
    /// Resume [`Self::reset_endpoint`] on this channel with the same clock.
    #[must_use]
    pub fn resetting(&self) -> Option<u8> {
        self.reset.as_ref().map(|p| p.bit)
    }

    fn available(&self) -> Result<()> {
        if self.reset.is_some() {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    fn count(&self) -> usize {
        self.slots.iter().filter(|&&ep| ep != 0).count()
    }

    /// Configure FIFO, event mirror and USB mapping. linux:
    /// `msm_data_fifo_config`, `dbm_event_buffer_config`, `dbm_ep_config`.
    /// A failed final enable keeps the slot reserved for [`Self::unbind`].
    pub fn bind(&mut self, h: &(impl Barrier + ?Sized), pipe: Pipe) -> Result<()> {
        self.available()?;
        let value = pipe.encode()?;
        let i = usize::from(pipe.channel);
        if self.slots[i] != 0 || self.slots.contains(&pipe.endpoint) {
            return Err(Invalid::Busy.into());
        }
        let m = &self.mmio;
        if r::read(m, r::GENERAL_CFG)? & r::DBM_EN == 0 {
            return Err(Invalid::State.into());
        }
        h.fence(Fence::DmaWrite);
        if self.count() == 0 {
            r::write(m, r::DBM_GEVNTADR_LSB, self.event.addr.0 as u32)?;
            r::write(m, r::DBM_GEVNTADR_MSB, (self.event.addr.0 >> 32) as u32)?;
            r::update(m, r::DBM_GEVNTSIZ, 0xffff, self.event.len)?;
        }
        r::write(m, r::DATA_FIFO_LSB.at(i, 8), pipe.fifo.addr.0 as u32)?;
        r::write(
            m,
            r::DATA_FIFO_MSB.at(i, 8),
            (pipe.fifo.addr.0 >> 32) as u32,
        )?;
        r::update(m, r::DATA_FIFO_SIZE.at(i, 4), 0xffff, pipe.fifo.len)?;
        let bit = 1 << i;
        if i < 4 {
            r::update(m, r::DBG_CNFG, bit, if pipe.ioc { bit } else { 0 })?;
        }
        r::update(m, r::EP_CFG.at(i, 4), 0x73f, value & !1)?;
        self.slots[i] = pipe.endpoint;
        r::update(m, r::EP_CFG.at(i, 4), 1, 1)?;
        r::update(m, r::DISABLE_UPDXFER, bit, 0)?;
        self.active |= 1 << i;
        Ok(())
    }

    /// Construct the chained data and link TRBs. Issue StartTransfer
    /// with command IOC and the returned address. Keep the supplied
    /// descriptor memory pinned and device-owned through completion.
    /// linux: `__dwc3_msm_ep_queue` and `dwc3_msm_ep_queue`.
    pub fn prepare(
        &self,
        h: &(impl Barrier + ?Sized),
        channel: u8,
        trbs: &mut impl DmaBuffer,
        bytes: u32,
        super_speed: bool,
    ) -> Result<BusAddr> {
        self.available()?;
        let ep = self.endpoint(channel).ok_or(Invalid::Channel)?;
        if self.active & (1 << channel) == 0 {
            return Err(Invalid::State.into());
        }
        let base = trbs.bus_addr();
        if !base.is_aligned(16) || base.0 > (1 << 56) - 32 || trbs.len() < 32 {
            return Err(Invalid::Dma.into());
        }
        if !(0x2000..=0xff_ffff).contains(&bytes) {
            return Err(Invalid::Channel.into());
        }
        let tag = 0xa000_0000 | (u32::from(ep) << 24);
        let addr = u64::from(tag) << 32;
        trbs.write_u64_le(0, addr);
        trbs.write_u32_le(8, bytes);
        // NORMAL | CHN | HWO, plus CSP for OUT.
        trbs.write_u32_le(12, 0x15 | if ep & 1 == 0 { 8 } else { 0 });
        trbs.write_u64_le(16, base.0 | addr);
        trbs.write_u32_le(24, 0);
        trbs.write_u32_le(28, 0x81);
        trbs.sync_for_device(0, 32);
        h.fence(Fence::DmaWrite);
        r::update(&self.mmio, r::GEN_CFG, 1, u32::from(super_speed))?;
        Ok(base)
    }

    /// Prevent further updates before ending an active transfer.
    /// Even on error, retry the disable and unbind before reuse.
    pub fn disable_updates(&mut self, channel: u8) -> Result<()> {
        self.available()?;
        self.endpoint(channel).ok_or(Invalid::Channel)?;
        self.active &= !(1 << channel);
        let bit = 1 << channel;
        r::update(&self.mmio, r::DISABLE_UPDXFER, bit, bit)
    }

    /// linux: `msm_dwc3_reset_dbm_ep`. The low four channels have
    /// individual reset bits. Other active endpoints need a longer pulse.
    /// An interrupted pulse blocks mapping changes and new descriptors.
    /// Finish it by repeating this call with the same channel and clock.
    pub async fn reset_endpoint(&mut self, h: &(impl Sleep + ?Sized), channel: u8) -> Result<()> {
        self.endpoint(channel).ok_or(Invalid::Channel)?;
        if channel >= 4 {
            return Err(Unsupported::LowChannels.into());
        }
        let delay = if self.count() > 1 {
            self.timeouts.shared_reset
        } else {
            self.timeouts.single_reset
        };
        pulse(h, &self.mmio, &mut self.reset, channel, delay).await
    }

    /// Disable a drained endpoint and remove the last event mirror.
    pub fn unbind(&mut self, channel: u8) -> Result<()> {
        self.disable_updates(channel)?;
        let i = usize::from(channel);
        let m = &self.mmio;
        r::update(m, r::EP_CFG.at(i, 4), 1, 0)?;
        if i < 4 {
            r::update(m, r::DBG_CNFG, 1 << i, 0)?;
            r::update(m, r::SOFT_RESET, 1 << i, 0)?;
        }
        if self.count() == 1 {
            r::update(m, r::DBM_GEVNTSIZ, 0xffff, 0)?;
            r::write(m, r::DBM_GEVNTADR_LSB, 0)?;
            r::write(m, r::DBM_GEVNTADR_MSB, 0)?;
        }
        self.slots[i] = 0;
        Ok(())
    }
}
