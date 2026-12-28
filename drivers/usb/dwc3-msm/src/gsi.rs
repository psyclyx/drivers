//! GSI event interrupters and IPA channel handoff. Linux
//! `dwc3_msm_notify_event` and `usb_gsi_ep_op`. The caller maps
//! payloads and programs the two external clients, the DWC3 gadget
//! endpoint and IPA, from [`Info`]. Only the GSI event buffers and
//! transfer descriptors are owned here.
use crate::{Invalid, Result, Timeouts, Wait, regs as r};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Fence, Field, Mmio, Reg, Segment, Sleep, wait};

const SLOTS: usize = 31;
const TYPE_GSI: u32 = 3 << 22;
const INTMASK: u32 = 1 << 31;
const ENABLE: u32 = 1;
const BLOCK: u32 = 1 << 1;
const CLK: u32 = 1 << 12;
const RESTART: u32 = 1 << 20;
const FLAG_TRB: u64 = (1 << 55) | (1 << 53);
const LIMIT: u64 = 1 << 48;
const TRB: usize = 16;
const NORMAL: u32 = 0x10;
const IOC: u32 = 1 << 11;
const HWO: u32 = 1;
const LINK: u32 = 0x80;
const CSP: u32 = 1 << 3;
const ISP: u32 = 1 << 10;

hw::regs! {
    /// External IPA doorbell dwords, mapped as an adjacent pair.
    pub map DOORBELL {
        /// Low address.
        DB_LO:u32=0;
        /// High address.
        DB_HI:u32=4;
    }
}

/// Silicon-specific register layout. All offsets are byte offsets
/// relative to QSCRATCH. Four address arrays each contain one dword
/// per event slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// GSI general control.
    pub control: u16,
    /// IPA doorbell mappings, low.
    pub doorbell_lo: u16,
    /// IPA doorbell mappings, high.
    pub doorbell_hi: u16,
    /// Transfer ring mappings, low.
    pub ring_lo: u16,
    /// Transfer ring mappings, high.
    pub ring_hi: u16,
    /// Interface status.
    pub status: u16,
}
impl Layout {
    /// `qcom,gsi-reg-offset` of the SM8850, for three event slots.
    pub const SM8850: Self = Self {
        control: 0xfc,
        doorbell_lo: 0x110,
        doorbell_hi: 0x120,
        ring_lo: 0x130,
        ring_hi: 0x144,
        status: 0x1a4,
    };
    /// Check that all registers are aligned, distinct and inside the
    /// GSI aperture. Exclude the optional second power status word.
    #[must_use]
    pub fn valid(self, slots: usize) -> bool {
        if !(1..=SLOTS).contains(&slots) {
            return false;
        }
        let a = (slots * 4) as u16;
        let banks = [
            (self.control, 4),
            (self.doorbell_lo, a),
            (self.doorbell_hi, a),
            (self.ring_lo, a),
            (self.ring_hi, a),
            (self.status, 4),
        ];
        for (i, &(off, size)) in banks.iter().enumerate() {
            if off < 0x60
                || off > 0x800 - size
                || !off.is_multiple_of(4)
                || (off <= 0x1dc && off + size > 0x1dc)
            {
                return false;
            }
            if banks[..i]
                .iter()
                .any(|&(prev, len)| prev < off + size && off < prev + len)
            {
                return false;
            }
        }
        true
    }
}

fn reg(offset: u16, i: usize) -> Reg<u32> {
    Reg::new(r::QSCRATCH + usize::from(offset) + 4 * i)
}

/// Immutable mappings for the bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Registers to use on this IP.
    pub layout: Layout,
    /// Core physical or I/O virtual base as seen by GSI.
    pub core: BusAddr,
    /// Mapped sink for doorbell writes while IPA is not bound. Keep
    /// at least one aligned writable doubleword pinned until stopped.
    pub dummy: BusAddr,
    /// Idle poll budget.
    pub timeouts: Timeouts,
}

/// Storage for one GSI interrupter.
pub struct Buffers<D> {
    /// Interrupt-masked event ring.
    pub events: D,
    /// A transfer ring sized and aligned for this channel.
    pub trbs: D,
}

/// One mapped request. linux: `usb_gsi_request`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Interrupter number, one based.
    pub interrupt: u8,
    /// Physical endpoint.
    pub endpoint: u8,
    /// Number of non-ZLP TRBs.
    pub buffers: u16,
    /// Size of each buffer in KiB, one through 31.
    pub kib: u8,
    /// Caller-mapped payload area.
    pub payload: Segment,
}
impl Channel {
    /// Direction from the gadget's perspective.
    #[must_use]
    pub const fn is_in(self) -> bool {
        self.endpoint & 1 == 1
    }
    /// Transfer ring bytes including link and placeholder TRBs. Must
    /// fit the GSI 16-bit length field. linux: `gsi_get_channel_info`.
    #[must_use]
    pub const fn ring_bytes(self) -> Option<u16> {
        let factor = if self.is_in() { 2 } else { 1 };
        let bytes = (self.buffers as u32 * factor + 2) * 16;
        if self.buffers == 0 || bytes > u16::MAX as u32 {
            None
        } else {
            Some(bytes as u16)
        }
    }
    /// Minimum alignment including the rollover requirement.
    #[must_use]
    pub fn alignment(self) -> Option<u64> {
        self.ring_bytes()
            .map(|len| u64::from(len).next_power_of_two())
    }
    /// Check a channel and produce the external command handoff.
    pub fn info(self, core: BusAddr, ring: BusAddr) -> Result<Info> {
        let len = self.ring_bytes().ok_or(Invalid::Channel)?;
        let slot = usize::from(self.interrupt);
        if !(1..=SLOTS).contains(&slot)
            || !(2..32).contains(&self.endpoint)
            || !(1..32).contains(&self.kib)
        {
            return Err(Invalid::Channel.into());
        }
        let bytes = u32::from(self.kib) * 1024 * u32::from(self.buffers);
        if !core.is_aligned(4)
            || core.0 > u64::MAX - r::SIZE as u64
            || !ring.is_aligned(u64::from(len).next_power_of_two())
            || ring.0 > LIMIT - u64::from(len)
            || self.payload.len < bytes
            || !self.payload.addr.is_aligned(4)
            || self.payload.addr.0.checked_add(u64::from(bytes)).is_none()
        {
            return Err(Invalid::Dma.into());
        }
        let last = ring.offset(u64::from(len) - 16);
        Ok(Info {
            channel: self,
            ring,
            len,
            last,
            start: self.tagged(ring),
            depcmd: core.offset(r::DEPCMD.at(usize::from(self.endpoint), 16).offset as u64),
            count: core.offset(r::GEVNTCOUNT.at(slot - 1, 16).offset as u64),
        })
    }
    fn tagged(self, ring: BusAddr) -> u64 {
        ring.0 | FLAG_TRB | (u64::from(self.interrupt) << 48)
    }
}

/// Information for IPA and the endpoint command owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Validated endpoint, interrupter and payload mapping.
    pub channel: Channel,
    /// Transfer ring base.
    pub ring: BusAddr,
    /// Transfer ring length in bytes.
    pub len: u16,
    /// Final link TRB address. Supply low 16 bits for IPA rollover.
    pub last: BusAddr,
    /// Tagged address for DWC3 StartTransfer.
    pub start: u64,
    /// Endpoint command dword accessible to IPA.
    pub depcmd: BusAddr,
    /// Event count dword accessible to IPA.
    pub count: BusAddr,
}

fn write_trb(buf: &mut impl DmaBuffer, i: usize, addr: u64, size: u32, ctrl: u32) {
    buf.write_u64_le(i * TRB, addr);
    buf.write_u32_le(i * TRB + 8, size);
    buf.write_u32_le(i * TRB + 12, ctrl);
}

fn prepare(buf: &mut impl DmaBuffer, info: Info) {
    // linux: gsi_prepare_trbs. A GSI IN ring has n+1 ZLP placeholders
    // followed by n data TRBs. OUT starts with an unowned link to TRB 1.
    let c = info.channel;
    let n = usize::from(c.buffers);
    let last = usize::from(info.len) / TRB - 1;
    let size = u32::from(c.kib) * 1024;
    let mut addr = c.payload.addr.0;
    if c.is_in() {
        for i in 0..=n {
            write_trb(buf, i, 0, 0, NORMAL | IOC);
        }
        for i in n + 1..last {
            write_trb(buf, i, addr, 0, NORMAL | IOC);
            addr += u64::from(size);
        }
    } else {
        write_trb(buf, 0, info.ring.0 + 16, 0, LINK);
        for i in 1..last {
            write_trb(buf, i, addr, size, NORMAL | IOC | CSP | ISP);
            addr += u64::from(size);
        }
    }
    write_trb(buf, last, info.start, 0, LINK | HWO);
    buf.sync_for_device(0, usize::from(info.len));
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Off,
    Setup,
    Ready,
    Enabled,
    Draining,
    Blocked,
    Stopping,
}

/// One wrapper with `N` reserved event interrupters, numbered 1 to `N`.
/// Regular gadget events continue through interrupt zero.
pub struct Gsi<M, D, const N: usize> {
    mmio: M,
    cfg: Config,
    slots: [Buffers<D>; N],
    channels: [Option<Info>; N],
    connected: u32,
    armed: u32,
    state: State,
}

fn mapping(d: &impl DmaBuffer) -> Result<(u64, u64)> {
    let begin = d.bus_addr().0;
    let end = begin.checked_add(d.len() as u64).ok_or(Invalid::Dma)?;
    if begin >= end || end > LIMIT || !d.bus_addr().is_aligned(4) {
        return Err(Invalid::Dma.into());
    }
    Ok((begin, end))
}

fn overlap((a, b): (u64, u64), (c, d): (u64, u64)) -> bool {
    a < d && c < b
}
fn check_slots<D: DmaBuffer>(slots: &[Buffers<D>], dummy: BusAddr) -> Result<()> {
    if !dummy.is_aligned(4) || dummy.0 > LIMIT - 8 {
        return Err(Invalid::Dma.into());
    }
    let hole = (dummy.0, dummy.0 + 8);
    for (i, slot) in slots.iter().enumerate() {
        if !(16..=0xfffc).contains(&slot.events.len())
            || !slot.events.len().is_multiple_of(4)
            || slot.trbs.len() < 48
            || !slot.trbs.bus_addr().is_aligned(16)
        {
            return Err(Invalid::Dma.into());
        }
        let ring = mapping(&slot.trbs)?;
        let event = mapping(&slot.events)?;
        if overlap(ring, event) || overlap(hole, ring) || overlap(hole, event) {
            return Err(Invalid::Dma.into());
        }
        for other in &slots[..i] {
            for d in [&other.events, &other.trbs] {
                let prev = mapping(d)?;
                if overlap(prev, ring) || overlap(prev, event) {
                    return Err(Invalid::Dma.into());
                }
            }
        }
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer, const N: usize> Gsi<M, D, N> {
    /// Validate reserved event buffers and caller layout before I/O.
    pub fn new(mmio: M, cfg: Config, slots: [Buffers<D>; N]) -> Result<Self> {
        if !cfg.layout.valid(N) {
            return Err(Invalid::Layout.into());
        }
        check_slots(&slots, cfg.dummy)?;
        Ok(Self {
            mmio,
            cfg,
            slots,
            channels: [None; N],
            connected: 0,
            armed: 0,
            state: State::Off,
        })
    }

    fn control(&self, mask: u32, bits: u32) -> Result<()> {
        r::update(&self.mmio, reg(self.cfg.layout.control, 0), mask, bits)
    }
    fn db(&self, i: usize, addr: BusAddr) -> Result<()> {
        let l = self.cfg.layout;
        r::write(&self.mmio, reg(l.doorbell_hi, i), (addr.0 >> 32) as u32)?;
        r::write(&self.mmio, reg(l.doorbell_lo, i), addr.0 as u32)?;
        Ok(())
    }
    fn index(interrupt: u8) -> Result<usize> {
        if !(1..=N).contains(&usize::from(interrupt)) {
            return Err(Invalid::Channel.into());
        }
        Ok(usize::from(interrupt) - 1)
    }
    /// Install event interrupters in the core. Keep the dummy mapping
    /// in place until after [`Self::connect`]. linux: `DWC3_GSI_EVT_BUF_SETUP`.
    pub fn setup(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.state != State::Off {
            return Err(Invalid::State.into());
        }
        self.state = State::Setup;
        self.control(BLOCK | ENABLE, BLOCK)?;
        for (i, slot) in self.slots.iter_mut().enumerate() {
            let events = &mut slot.events;
            let addr = events.bus_addr().0;
            let len = events.len();
            events.zero(0, len);
            events.sync_for_device(0, len);
            h.fence(Fence::DmaWrite);
            let hi = ((addr >> 32) as u32) | TYPE_GSI | (((i + 1) as u32) << 16);
            r::write(&self.mmio, r::GEVNTADRLO.at(i, 16), addr as u32)?;
            r::write(&self.mmio, r::GEVNTADRHI.at(i, 16), hi)?;
            r::write(&self.mmio, r::GEVNTSIZ.at(i, 16), INTMASK | len as u32)?;
            self.mmio.write(r::GEVNTCOUNT.at(i, 16), 0);
        }
        for i in 0..N {
            self.db(i, self.cfg.dummy)?;
        }
        r::read(&self.mmio, reg(self.cfg.layout.control, 0))?;
        self.state = State::Ready;
        Ok(())
    }
    /// Prepare the descriptor ring. Use the returned interrupt and
    /// endpoint for SetEpConfig, then bind this channel to IPA.
    pub fn configure(&mut self, h: &(impl Barrier + ?Sized), c: Channel) -> Result<Info> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let i = Self::index(c.interrupt)?;
        if self.channels[i].is_some()
            || self
                .channels
                .iter()
                .flatten()
                .any(|info| info.channel.endpoint == c.endpoint)
        {
            return Err(Invalid::Busy.into());
        }
        let ring = &self.slots[i].trbs;
        let info = c.info(self.cfg.core, ring.bus_addr())?;
        if ring.len() < usize::from(info.len) {
            return Err(Invalid::Dma.into());
        }
        let used = u64::from(c.buffers) * u64::from(c.kib) * 1024;
        let payload = (c.payload.addr.0, c.payload.addr.0 + used);
        if overlap(payload, (self.cfg.dummy.0, self.cfg.dummy.0 + 8)) {
            return Err(Invalid::Dma.into());
        }
        for slot in &self.slots {
            if overlap(payload, mapping(&slot.events)?) || overlap(payload, mapping(&slot.trbs)?) {
                return Err(Invalid::Dma.into());
            }
        }
        prepare(&mut self.slots[i].trbs, info);
        h.fence(Fence::DmaWrite);
        self.channels[i] = Some(info);
        Ok(info)
    }

    /// Commit the real mapped doorbell after the external GSI channel
    /// has been allocated. linux: `gsi_store_ringbase_dbl_info`.
    pub fn connect(
        &mut self,
        h: &(impl Barrier + ?Sized),
        interrupt: u8,
        doorbell: BusAddr,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let i = Self::index(interrupt)?;
        let info = self.channels[i].ok_or(Invalid::Channel)?;
        if !doorbell.is_aligned(4) || doorbell.0 > LIMIT - 8 || doorbell == self.cfg.dummy {
            return Err(Invalid::Dma.into());
        }
        h.fence(Fence::DmaWrite);
        let l = self.cfg.layout;
        r::write(&self.mmio, reg(l.ring_lo, i), info.ring.0 as u32)?;
        r::write(&self.mmio, reg(l.ring_hi, i), (info.ring.0 >> 32) as u32)?;
        self.db(i, doorbell)?;
        r::read(&self.mmio, reg(l.control, 0))?;
        self.connected |= 1 << i;
        Ok(())
    }

    /// Clock the bridge, reset its pointer and unblock doorbell writes.
    /// linux: `gsi_enable` and `gsi_set_clear_dbell`.
    pub fn enable(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.state != State::Ready || self.connected == 0 {
            return Err(Invalid::State.into());
        }
        for (i, c) in self.channels.iter().enumerate() {
            if c.is_some() && self.connected & (1 << i) == 0 {
                return Err(Invalid::Channel.into());
            }
        }
        h.fence(Fence::DmaWrite);
        self.control(CLK, CLK)?;
        self.control(RESTART, RESTART)?;
        self.control(RESTART, 0)?;
        self.control(ENABLE, ENABLE)?;
        self.control(BLOCK, 0)?;
        self.state = State::Enabled;
        Ok(())
    }

    /// After StartTransfer on OUT, hand ownership of the first `n`
    /// descriptors to the engine, leaving the rolling spare. Issue
    /// UpdateTransfer with the resource returned by StartTransfer.
    /// linux: `gsi_updatexfer_for_ep`.
    pub fn arm_out(&mut self, h: &(impl Barrier + ?Sized), interrupt: u8) -> Result<()> {
        if self.state != State::Enabled {
            return Err(Invalid::State.into());
        }
        let i = Self::index(interrupt)?;
        let c = self.channels[i].ok_or(Invalid::Channel)?.channel;
        if c.is_in() {
            return Err(Invalid::Channel.into());
        }
        if self.armed & (1 << i) != 0 {
            return Err(Invalid::Busy.into());
        }
        self.armed |= 1 << i;
        let buf = &mut self.slots[i].trbs;
        let n = usize::from(c.buffers);
        for j in 0..n {
            let offset = j * TRB + 12;
            let ctrl = if j == 0 {
                LINK
            } else {
                NORMAL | IOC | CSP | ISP
            };
            buf.write_u32_le(offset, ctrl | HWO);
        }
        buf.sync_for_device(0, n * TRB);
        h.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Supply the address of the last TRB through the external IPA
    /// doorbell. linux: `gsi_ring_db`.
    #[inline]
    pub fn ring(
        &self,
        h: &(impl Barrier + ?Sized),
        interrupt: u8,
        doorbell: &impl Mmio,
    ) -> Result<()> {
        if self.state != State::Enabled {
            return Err(Invalid::State.into());
        }
        let i = Self::index(interrupt)?;
        let last = self.channels[i].ok_or(Invalid::Channel)?.last.0;
        h.fence(Fence::DmaWrite);
        doorbell.write(DB_LO, last as u32);
        doorbell.write(DB_HI, (last >> 32) as u32);
        Ok(())
    }

    /// Block new doorbells and drain all prior writes before PM entry.
    pub async fn suspend(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(
            self.state,
            State::Enabled | State::Draining | State::Blocked
        ) {
            return Err(Invalid::State.into());
        }
        self.control(BLOCK, BLOCK)?;
        self.state = State::Draining;
        self.idle(h).await?;
        self.state = State::Blocked;
        Ok(())
    }
    async fn idle(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        wait::bit(
            h,
            Wait::GsiIdle,
            &self.mmio,
            reg(self.cfg.layout.status, 0),
            Field::bit(15),
            false,
            self.cfg.timeouts.gsi_idle,
        )
        .await?;
        Ok(())
    }

    /// Release a retained or aborted suspend.
    pub fn resume(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Blocked | State::Draining) {
            return Err(Invalid::State.into());
        }
        h.fence(Fence::DmaWrite);
        self.control(BLOCK, 0)?;
        self.state = State::Enabled;
        Ok(())
    }
    /// Clear only complete event dwords when the event consumer is idle.
    /// linux: `DWC3_GSI_EVT_BUF_CLEAR`.
    pub fn clear_events(&mut self) -> Result<()> {
        if !matches!(self.state, State::Blocked | State::Ready) {
            return Err(Invalid::State.into());
        }
        self.clear_counts()
    }

    fn clear_counts(&self) -> Result<()> {
        for i in 0..N {
            let count = r::GEVNTCOUNT.at(i, 16);
            self.mmio.write(count, r::read(&self.mmio, count)? & 0xfffc);
        }
        Ok(())
    }

    /// Call after ending the DWC3 transfers and stopping IPA. A failed
    /// drain leaves all mappings pinned for retry.
    pub async fn stop(&mut self, h: &(impl hw::Hal + ?Sized)) -> Result<()> {
        if self.state == State::Off {
            return Ok(());
        }
        self.control(BLOCK, BLOCK)?;
        self.state = State::Stopping;
        self.idle(h).await?;
        self.control(ENABLE | CLK | RESTART, 0)?;
        self.clear_counts()?;
        for i in 0..N {
            r::write(&self.mmio, r::GEVNTSIZ.at(i, 16), INTMASK)?;
            r::write(&self.mmio, r::GEVNTADRLO.at(i, 16), 0)?;
            r::write(&self.mmio, r::GEVNTADRHI.at(i, 16), 0)?;
            self.db(i, BusAddr(0))?;
            r::write(&self.mmio, reg(self.cfg.layout.ring_lo, i), 0)?;
            r::write(&self.mmio, reg(self.cfg.layout.ring_hi, i), 0)?;
        }
        r::read(&self.mmio, reg(self.cfg.layout.control, 0))?;
        h.fence(Fence::DmaRead);
        for slot in &self.slots {
            slot.events.sync_for_cpu(0, slot.events.len());
            slot.trbs.sync_for_cpu(0, slot.trbs.len());
        }
        self.connected = 0;
        self.armed = 0;
        self.channels = [None; N];
        self.state = State::Off;
        Ok(())
    }

    /// Reclaim all memory after a successful stop or hardware removal.
    pub fn into_buffers(self) -> [Buffers<D>; N] {
        self.slots
    }
}
