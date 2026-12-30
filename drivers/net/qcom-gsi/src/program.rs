//! Firmware, context programming and per-group ownership.
//! linux: gsi_configure_bck_prs_matrix, gsi_configure_ieps,
//! gsi_channel_setup_one, gsi_channel_program and gsi_evt_ring_program.
use crate::{
    Controller, EventRing, Fault, Group, Invalid, QueueState as State, Queues, Result, Version,
    command::{Op, Target},
    regs::{
        ChannelContext, GSI_PERIPH_BASE_ADDR_LSB, GSI_PERIPH_BASE_ADDR_MSB, IC_BCK_PRS_LSB,
        IC_BCK_PRS_MSB, IRAM_PTR_CH_CMD, IRAM_PTR_CH_DB, IRAM_PTR_CH_DIS_COMP, IRAM_PTR_CH_EMPTY,
        IRAM_PTR_EE_GENERIC_CMD, IRAM_PTR_EV_DB, IRAM_PTR_EVENT_GEN_COMP, IRAM_PTR_INT_MOD_STOPPED,
        IRAM_PTR_MSI_DB, IRAM_PTR_NEW_RE, IRAM_PTR_PERIPH_IF_TLV_IN_0, IRAM_PTR_PERIPH_IF_TLV_IN_1,
        IRAM_PTR_PERIPH_IF_TLV_IN_2, IRAM_PTR_READ_ENG_COMP, IRAM_PTR_TIMER_EXPIRED,
        IRAM_PTR_TLV_CH_NOT_FULL, IRAM_PTR_UC_GP_INT, IRAM_PTR_WRITE_ENG_COMP,
    },
    regs::{EventContext, read, v5::LOW_LATENCY},
    row::Row,
};
use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio, Segment, lifecycle::enter, wait::delay};

/// Per-engine dependency exclusions. The low and high halves are
/// consecutive words in each IC_BCK_PRS row.
const BACKPRESSURE: [u64; 11] = [
    !1,
    !(1 << 6),
    !(1 << 12),
    !(1 << 12),
    0,
    !(3 << 25),
    !(3 << 25),
    !(1 << 32),
    !(1 << 44),
    !(1 << 45),
    !(0x3f << 50),
];
pub(crate) fn prepare(m: &impl Mmio, peripheral: u32) {
    m.write(GSI_PERIPH_BASE_ADDR_MSB, 0);
    m.write(GSI_PERIPH_BASE_ADDR_LSB, peripheral);
    for (row, mask) in BACKPRESSURE.into_iter().enumerate() {
        m.write(IC_BCK_PRS_LSB.at(row, 8), mask as u32);
        m.write(IC_BCK_PRS_MSB.at(row, 8), (mask >> 32) as u32);
    }
    let entries = [
        IRAM_PTR_CH_CMD,
        IRAM_PTR_CH_DB,
        IRAM_PTR_CH_DIS_COMP,
        IRAM_PTR_CH_EMPTY,
        IRAM_PTR_EE_GENERIC_CMD,
        IRAM_PTR_EVENT_GEN_COMP,
        IRAM_PTR_INT_MOD_STOPPED,
        IRAM_PTR_PERIPH_IF_TLV_IN_0,
        IRAM_PTR_PERIPH_IF_TLV_IN_2,
        IRAM_PTR_PERIPH_IF_TLV_IN_1,
        IRAM_PTR_NEW_RE,
        IRAM_PTR_READ_ENG_COMP,
        IRAM_PTR_TIMER_EXPIRED,
        IRAM_PTR_EV_DB,
        IRAM_PTR_UC_GP_INT,
        IRAM_PTR_WRITE_ENG_COMP,
        IRAM_PTR_TLV_CH_NOT_FULL,
        IRAM_PTR_MSI_DB,
    ];
    for (reg, value) in entries.into_iter().zip(1..) {
        m.write(reg, value);
    }
}

pub(crate) struct EventImage {
    pub(crate) config: EventRing,
    pub(crate) context: EventContext,
    pub(crate) region: Segment,
    pub(crate) vector: u32,
    pub(crate) msi: u64,
    pub(crate) update: u64,
}
impl EventImage {
    pub(crate) fn write(&self, m: &impl Mmio, row: &Row) {
        let id = self.config.id as usize;
        let base = self.region.addr.0;
        for (reg, value) in [
            (row.ev, row.version.event(self.context)),
            (row.ev.at(1, 4), self.region.len),
            (row.ev.at(2, 4), base as u32),
            (row.ev.at(3, 4), (base >> 32) as u32),
            (row.ev.at(8, 4), self.config.moderation()),
            (row.ev.at(9, 4), self.vector),
            (row.ev.at(10, 4), self.msi as u32),
            (row.ev.at(11, 4), (self.msi >> 32) as u32),
            (row.ev.at(12, 4), self.update as u32),
            (row.ev.at(13, 4), (self.update >> 32) as u32),
        ] {
            m.write(reg.at(id, 128), value);
        }
    }
    pub(crate) fn prime(&self, m: &impl Mmio, row: &Row, b: &impl Barrier, addr: u64) {
        let id = self.config.id as usize;
        m.write(row.ev_db.at(1, 4).at(id, 8), (addr >> 32) as u32);
        b.fence(Fence::DmaWrite);
        m.write(row.ev_db.at(id, 8), addr as u32);
    }
}
pub(crate) struct ChannelImage {
    pub(crate) id: u8,
    pub(crate) context: ChannelContext,
    pub(crate) region: Segment,
    pub(crate) qos: u32,
    pub(crate) scratch: [u32; 4],
}
impl ChannelImage {
    pub(crate) fn write(self, m: &impl Mmio, row: &Row) {
        let id = self.id as usize;
        let base = self.region.addr.0;
        let [context, length] = row.version.channel(self.context, self.region.len);
        for (reg, value) in [
            (row.ch, context),
            (row.ch.at(1, 4), length),
            (row.ch.at(2, 4), base as u32),
            (row.ch.at(3, 4), (base >> 32) as u32),
            (row.ch_qos, self.qos),
            (row.ch_scratch, self.scratch[0]),
            (row.ch_scratch.at(1, 4), self.scratch[1]),
            (row.ch_scratch.at(2, 4), self.scratch[2]),
            (row.ch_scratch.at(3, 4), self.scratch[3]),
        ] {
            m.write(reg.at(id, 128), value);
        }
    }
}
/// The command engine has no interest in who owns the descriptors.
pub(crate) trait Resource {
    fn event(&self) -> EventRing;
    fn channels(&self) -> u32;
    // IPA 4.11 coalescing channels must start and stop before the default path.
    fn priority(&self) -> u32 {
        0
    }
    fn state(&mut self) -> &mut State;
    /// The register generation this resource can be programmed into.
    fn supports(&self, version: Version) -> bool;
    fn initialize(&mut self, m: &impl Mmio, row: &Row, b: &impl Barrier);
    fn program(&mut self, m: &impl Mmio, row: &Row, id: u8) -> Result<()>;
    fn high(&self, id: u8) -> u32;
    fn needs_reap(&self) -> bool;
}
impl<M: Mmio, D: DmaBuffer> Resource for Group<'_, '_, M, D> {
    fn event(&self) -> EventRing {
        self.event
    }
    fn channels(&self) -> u32 {
        self.members().fold(0, |m, c| m | (1 << c.id))
    }
    fn priority(&self) -> u32 {
        self.members()
            .filter(|c| c.kind.coalesces())
            .fold(0, |m, c| m | (1 << c.id))
    }
    fn state(&mut self) -> &mut State {
        self.state
    }
    fn needs_reap(&self) -> bool {
        self.outstanding != 0
    }
    fn supports(&self, version: Version) -> bool {
        self.row.version == version
    }
    fn initialize(&mut self, m: &impl Mmio, row: &Row, b: &impl Barrier) {
        *self.cursor = 0;
        self.events.zero(0, self.events.len());
        self.events.sync_for_device(0, self.events.len());
        let addr = self.events.bus_addr();
        let mut update = 0;
        if let Some(u) = self.update.as_mut() {
            u.write_u64_le(0, addr.0);
            u.sync_for_device(0, 8);
            update = u.bus_addr().0;
        }
        let image = EventImage {
            config: self.event,
            context: EventContext(0)
                .with(EventContext::PROTOCOL, 2)
                .with(EventContext::SIZE, 16)
                .with(EventContext::INTERRUPT, 1),
            region: Segment::new(addr, self.events.len() as u32),
            vector: 0,
            msi: 0,
            update,
        };
        image.write(m, row);
        image.prime(m, row, b, addr.0 + u64::from(image.region.len) - 16);
    }
    fn program(&mut self, m: &impl Mmio, row: &Row, id: u8) -> Result<()> {
        let c = self
            .channels
            .iter_mut()
            .find(|c| c.channel.id == id)
            .ok_or(Invalid::Index)?;
        c.ring.reset();
        c.ring.zero();
        let channel = c.channel;
        let mut scratch = [u32::from(channel.nlo), 0, 0, 0];
        if channel.outstanding {
            scratch[2] = u32::from(channel.tlvs) << 20;
            scratch[3] =
                (m.read(row.ch_scratch.at(3, 4).at(id as usize, 128)) & 0xffff) | (32 << 16);
        }
        ChannelImage {
            id,
            context: ChannelContext(channel.context(self.event.id)?),
            region: Segment::new(c.ring.bus_addr(), c.ring.len_bytes() as u32),
            qos: channel.qos() | if c.urgent { LOW_LATENCY } else { 0 },
            scratch,
        }
        .write(m, row);
        Ok(())
    }
    fn high(&self, id: u8) -> u32 {
        let c = self
            .channels
            .iter()
            .find(|c| c.channel.id == id)
            .expect("reserved channel");
        (c.ring.bus_addr().0 >> 32) as u32
    }
}
fn ids(mask: u32) -> impl DoubleEndedIterator<Item = u8> {
    (0..32).filter(move |id| mask & (1 << id) != 0)
}
impl<M: Mmio> Controller<M> {
    fn reserve(&mut self, h: &impl Hal, g: &mut impl Resource) -> Result<()> {
        let mask = g.channels();
        let id = g.event().id;
        let caps = self.detected().ok_or(Invalid::State)?;
        if !g.supports(self.row.version) {
            return Err(Invalid::Protocol.into());
        }
        if mask == 0 || u64::from(mask) >> caps.channels.min(32) != 0 || id >= caps.events {
            return Err(Invalid::Index.into());
        }
        if self.active.is_some()
            || mask & self.channels != 0
            || self.events & (1 << id) != 0
            || Target::Event(id).state(&self.m, self.row)? != 0
        {
            return Err(Invalid::Busy.into());
        }
        for ch in ids(mask) {
            if Target::Channel(ch).state(&self.m, self.row)? != 0 {
                return Err(Invalid::Busy.into());
            }
        }
        self.channels |= mask;
        self.events |= 1 << id;
        enter(h, g.state(), State::Allocating);
        Ok(())
    }
    async fn resume(&mut self, h: &impl Hal, g: &impl Resource) -> Result<()> {
        if self.detected().is_none()
            || g.channels() & self.channels != g.channels()
            || self.events & (1 << g.event().id) == 0
        {
            return Err(Invalid::State.into());
        }
        if let Some(a) = self.active {
            match a.target {
                Target::Event(id) if id == g.event().id => {}
                Target::Channel(id) if g.channels() & (1 << id) != 0 => {}
                _ => return Err(Invalid::Busy.into()),
            }
            self.finish_local(h).await?;
        }
        Ok(())
    }
    async fn allocate(&mut self, h: &impl Hal, target: Target) -> Result<()> {
        match target.state(&self.m, self.row)? {
            0 => self.local(h, target, Op::Allocate).await,
            1 => Ok(()),
            s => Err(Fault::State(s).into()),
        }
    }
    pub(crate) async fn setup_group(&mut self, h: &impl Hal, g: &mut impl Resource) -> Result<()> {
        let state = *g.state();
        match state {
            State::New | State::Released if !g.needs_reap() => self.reserve(h, g)?,
            State::Allocating => self.resume(h, g).await?,
            _ => return Err(Invalid::State.into()),
        }
        self.allocate(h, Target::Event(g.event().id)).await?;
        self.clear_ready(g.event().id);
        g.initialize(&self.m, self.row, h);
        for id in ids(g.channels()) {
            self.allocate(h, Target::Channel(id)).await?;
            g.program(&self.m, self.row, id)?;
        }
        read(&self.m, self.row.status)?;
        enter(h, g.state(), State::Ready);
        Ok(())
    }
    pub(crate) async fn start_group(&mut self, h: &impl Hal, g: &mut impl Resource) -> Result<()> {
        let state = *g.state();
        match state {
            State::Ready if g.needs_reap() => return Err(Invalid::Busy.into()),
            State::Ready | State::Starting | State::Paused => {}
            _ => return Err(Invalid::State.into()),
        }
        self.resume(h, g).await?;
        enter(h, g.state(), State::Starting);
        let ev = g.event();
        self.interrupt(ev.id, ev.enabled)?;
        let first = g.priority();
        for id in ids(first).chain(ids(g.channels() & !first)) {
            let target = Target::Channel(id);
            match target.state(&self.m, self.row)? {
                1 | 3 => self.local(h, target, Op::Start).await?,
                2 | 5 => {}
                s => return Err(Fault::State(s).into()),
            }
            self.m
                .write(self.row.ch_db.at(1, 4).at(id as usize, 8), g.high(id));
        }
        read(&self.m, self.row.status)?;
        enter(h, g.state(), State::Running);
        Ok(())
    }
    async fn stop_one(&mut self, h: &impl Hal, id: u8, db: bool) -> Result<()> {
        let target = Target::Channel(id);
        let mut retries = self.config.retries.stop;
        loop {
            match target.state(&self.m, self.row)? {
                0 | 1 | 3 | 15 => return Ok(()),
                2 | 4 | 5 => {}
                s => return Err(Fault::State(s).into()),
            }
            self.local(h, target, if db { Op::DoorbellStop } else { Op::Stop })
                .await?;
            if target.state(&self.m, self.row)? != 4 {
                return Ok(());
            }
            if retries == 0 {
                return Err(Fault::Busy.into());
            }
            retries -= 1;
            delay(h, self.config.timeouts.stop).await;
        }
    }
    pub(crate) async fn stop_group(
        &mut self,
        h: &impl Hal,
        g: &mut impl Resource,
        db: bool,
    ) -> Result<()> {
        if !matches!(
            *g.state(),
            State::Running | State::Pausing | State::Starting
        ) {
            return Err(Invalid::State.into());
        }
        self.resume(h, g).await?;
        enter(h, g.state(), State::Pausing);
        let first = g.priority();
        for id in ids(first).chain(ids(g.channels() & !first).rev()) {
            self.stop_one(h, id, db).await?;
            let state = Target::Channel(id).state(&self.m, self.row)?;
            if !matches!(state, 1 | 3) {
                return Err(Fault::State(state).into());
            }
        }
        self.interrupt(g.event().id, false)?;
        h.fence(Fence::DmaRead);
        enter(h, g.state(), State::Paused);
        Ok(())
    }
    pub(crate) async fn reset_group(
        &mut self,
        h: &impl Hal,
        g: &mut impl Resource,
        free: bool,
    ) -> Result<()> {
        if matches!(*g.state(), State::New | State::Released)
            || !free && matches!(*g.state(), State::Releasing | State::Allocating)
        {
            return Err(Invalid::State.into());
        }
        self.resume(h, g).await?;
        enter(
            h,
            g.state(),
            if free {
                State::Releasing
            } else {
                State::Resetting
            },
        );
        let ev = g.event().id;
        self.interrupt(ev, false)?;
        let first = g.priority();
        for id in ids(first).chain(ids(g.channels() & !first).rev()) {
            let target = Target::Channel(id);
            self.stop_one(h, id, false).await?;
            match target.state(&self.m, self.row)? {
                0 if free => continue,
                1 => {}
                3 | 15 => self.local(h, target, Op::Reset).await?,
                s => return Err(Fault::State(s).into()),
            }
            if free {
                self.local(h, target, Op::Free).await?;
            }
        }
        let target = Target::Event(ev);
        match target.state(&self.m, self.row)? {
            0 if free => {}
            1 | 15 => {
                self.local(h, target, Op::Reset).await?;
                if free {
                    self.local(h, target, Op::Free).await?;
                }
            }
            s => return Err(Fault::State(s).into()),
        }
        h.fence(Fence::DmaRead);
        self.clear_ready(ev);
        if free {
            read(&self.m, self.row.status)?;
            self.events &= !(1 << ev);
            self.channels &= !g.channels();
            enter(h, g.state(), State::Released);
        } else {
            g.initialize(&self.m, self.row, h);
            for id in ids(g.channels()) {
                g.program(&self.m, self.row, id)?;
            }
            read(&self.m, self.row.status)?;
            enter(h, g.state(), State::Ready);
        }
        Ok(())
    }
    /// Free what an earlier owner of this execution environment has left:
    /// firmware that nobody can stop keeps channels and events when their
    /// driver dies. Call it after [`Self::handoff`] and before the first group.
    /// The old rings and buffers must stay out of reach of others, behind an
    /// IOMMU or unused, until this returns. It can be called again after an
    /// error. Returns how many contexts there were.
    pub async fn reclaim(&mut self, h: &impl Hal) -> Result<usize> {
        let caps = self.detected().ok_or(Invalid::State)?;
        if self.channels != 0 || self.events != 0 {
            return Err(Invalid::Busy.into());
        }
        if self.active.is_some() {
            self.finish_local(h).await?;
        }
        let mut found = 0;
        for id in 0..caps.channels.min(32) {
            let target = Target::Channel(id);
            if target.state(&self.m, self.row)? == 0 {
                continue;
            }
            found += 1;
            self.stop_one(h, id, false).await?;
            if target.state(&self.m, self.row)? != 1 {
                self.local(h, target, Op::Reset).await?;
            }
            self.local(h, target, Op::Free).await?;
        }
        // No channel writes to them any more.
        for id in 0..caps.events.min(32) {
            let target = Target::Event(id);
            if target.state(&self.m, self.row)? == 0 {
                continue;
            }
            found += 1;
            self.local(h, target, Op::Reset).await?;
            self.local(h, target, Op::Free).await?;
        }
        h.fence(Fence::DmaRead);
        Ok(found)
    }
    /// Allocate a group and program the event ring before any transfer
    /// channels. Retry to resume, or release to undo partial allocation.
    pub async fn setup<X: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &impl Hal,
        q: &mut Queues<'_, X, D, N>,
    ) -> Result<()> {
        self.setup_group(h, &mut q.group()).await
    }
    /// Start a configured group or resume paused rings.
    pub async fn start<X: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &impl Hal,
        q: &mut Queues<'_, X, D, N>,
    ) -> Result<()> {
        self.start_group(h, &mut q.group()).await
    }
    /// Pause, retaining outstanding descriptors and unreaped completions.
    pub async fn stop<X: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &impl Hal,
        q: &mut Queues<'_, X, D, N>,
    ) -> Result<()> {
        self.stop_group(h, &mut q.group(), false).await
    }
    /// Quiesce, reset the channels and event ring, and reprogram the group.
    /// Reclaim cancelled tags before restarting.
    pub async fn reset<X: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &impl Hal,
        q: &mut Queues<'_, X, D, N>,
    ) -> Result<()> {
        self.reset_group(h, &mut q.group(), false).await
    }
    /// Quiesce, reset and deallocate every context. Safe to repeat after a
    /// timeout or a dropped control future. Keep allocations pinned on error.
    pub async fn release<X: Mmio, D: DmaBuffer, const N: usize>(
        &mut self,
        h: &impl Hal,
        q: &mut Queues<'_, X, D, N>,
    ) -> Result<()> {
        self.reset_group(h, &mut q.group(), true).await
    }
}
