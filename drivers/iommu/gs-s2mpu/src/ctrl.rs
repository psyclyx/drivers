//! Non-secure protection and completion barriers. linux:
//! __initialize_ctx, __set_control_regs_v9, __range_invalidation_init,
//! __invalidation_barrier_complete and s2mpu_suspend.
use crate::{
    Domain, Error, Fault, Flush, Invalid, Result, Unsupported, Wait,
    domain::Key,
    regs::{
        ALL_INVALIDATION, CFG_MPTW_ATTRIBUTE, CONTEXT_CFG_VALID_VID, CTRL_ERR_RESP_T_PER_VID_SET,
        CTRL_PROT_EN_PER_VID_SET, CTRL0, FAULT_STATUS, INTERRUPT_ENABLE_PER_VID_SET,
        INVALIDATION_BARRIER_CMD, INVALIDATION_BARRIER_COMP, L1ENTRY_ATTR, L1ENTRY_L2TABLE_ADDR,
        NUM_CONTEXT, RANGE_INVALIDATION, RANGE_INVALIDATION_END_PPN, RANGE_INVALIDATION_START_PPN,
        STATUS, SYNC_CMD, SYNC_COMP, VERSION,
    },
    regs::{l1, read},
    wire::{self, Entry, WRITABLE},
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Field, Hal, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Wait budgets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// First barrier completion budget.
    pub sync: Bound,
    /// Final invalidation and memory idle.
    pub idle: Bound,
}

impl Timeouts {
    /// Linux starts with five sync probes. Use a microsecond cadence and
    /// replace its open-ended busy loop with a bounded wait.
    pub const LINUX: Self = Self {
        sync: Bound::new(us(5), us(1)),
        idle: Bound::new(ms(2), us(1)),
    };
}
/// Sync resubmission policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum reissues.
    pub sync: u8,
    /// Time budget multiplier per reissue.
    pub multiplier: u8,
}

impl Retries {
    /// SYNC_MAX_RETRIES and SYNC_TIMEOUT_MULTIPLIER.
    pub const LINUX: Self = Self {
        sync: 5,
        multiplier: 3,
    };
}
/// Platform integration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// VM IDs emitted by the upstream SSMT, defaulting to the lowest supported IDs.
    pub vids: Option<u8>,
    /// Use the built-in barrier in place of external children.
    pub embedded: bool,
    /// Permanently reject attachments.
    pub deny_all: bool,
    /// Wait budgets.
    pub timeouts: Timeouts,
    /// Sync resubmissions.
    pub retries: Retries,
}

impl Config {
    /// V9 with internal synchronization.
    pub const EMBEDDED: Self = Self {
        vids: None,
        embedded: true,
        deny_all: false,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
    /// Use the supplied child sync windows. With none, poll unit status only.
    pub const EXTERNAL: Self = Self {
        embedded: false,
        ..Self::EMBEDDED
    };
}
/// Initialized context assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Raw revision.
    pub version: u32,
    /// Available contexts.
    pub contexts: u8,
    /// Configured identities.
    pub vids: u8,
    /// Packed VID assignment.
    pub assignment: u32,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unit not yet programmed.
    New,
    /// Taking ownership.
    Handoff,
    /// Accepting permission updates.
    Ready,
    /// Invalidation commands outstanding.
    Syncing,
    /// Hardware denying access while asleep.
    Suspended,
    /// Deny all programmed and synchronized.
    Stopped,
    /// Quiesce clients then retry stop.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Handoff => Handoff,
        Ready => Running,
        Syncing => Configured,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Controller and optional external synchronization windows.
#[derive(Debug)]
pub struct Controller<'a, M> {
    pub(crate) m: M,
    syncs: &'a [M],
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    bindings: [Option<Key>; 8],
    // Permission updates on a bound domain do not invalidate its IRQs.
    pub(crate) epochs: [u64; 8],
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// External child mappings, when present, must begin at the stage-2
    /// SYNC_CMD register. Each child has a separate 32 KiB window.
    pub const fn new(m: M, syncs: &'a [M], cfg: Config) -> Self {
        Self {
            m,
            syncs,
            cfg,
            state: State::New,
            detected: None,
            bindings: [None; 8],
            epochs: [0; 8],
        }
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active register configuration, if probed.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    pub(crate) fn ready(&self) -> Result<Detected> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.detected.ok_or(Error::Invalid(Invalid::State))
    }
    /// Read the v9 revision and select an implementable VID mask.
    pub fn identify(&self) -> Result<Detected> {
        if self.cfg.embedded && !self.syncs.is_empty() {
            return Err(Invalid::Sync.into());
        }
        let version = read(&self.m, VERSION)?;
        if version & 0xffff_0000 != 0x9000_0000 {
            return Err(Unsupported::Version(version).into());
        }
        let contexts = (read(&self.m, NUM_CONTEXT)? & 15) as u8;
        if !(1..=8).contains(&contexts) {
            return Err(Unsupported::Contexts.into());
        }
        let vids = self.cfg.vids.unwrap_or(((1_u16 << contexts) - 1) as u8);
        if vids == 0 || vids.count_ones() > u32::from(contexts) {
            return Err(Invalid::Vid.into());
        }
        Ok(Detected {
            version,
            contexts,
            vids,
            assignment: wire::context_word(vids),
        })
    }
    fn write(&self, r: Reg<u32>, v: u32) -> Result<()> {
        self.m.write(r, v);
        if read(&self.m, r)? != v {
            return Err(Fault::Write(r.offset).into());
        }
        Ok(())
    }
    fn entry(&self, vid: u8, gb: u8, e: Entry) -> Result<()> {
        if e.attr & 1 != 0 {
            self.write(l1(L1ENTRY_L2TABLE_ADDR, vid, gb), e.address)?;
        }
        self.write(l1(L1ENTRY_ATTR, vid, gb), e.attr)
    }
    fn launch(&self, h: &(impl Barrier + ?Sized), range: Option<(u64, u64)>) {
        h.fence(Fence::DmaWrite);
        if let Some((first, last)) = range {
            self.m
                .write(RANGE_INVALIDATION_START_PPN, (first >> 12) as u32);
            self.m
                .write(RANGE_INVALIDATION_END_PPN, (last >> 12) as u32);
            self.m.write(RANGE_INVALIDATION, 1);
        } else {
            self.m.write(ALL_INVALIDATION, 1);
        }
        h.fence(Fence::Full);
        if self.cfg.embedded {
            self.m.write(INVALIDATION_BARRIER_CMD, 1);
        }
        for m in self.syncs {
            m.write(SYNC_CMD, 1);
        }
    }

    async fn wait_sync<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        m: &M,
        cmd: Reg<u32>,
        comp: Reg<u32>,
    ) -> Result<()> {
        let mut b = self.cfg.timeouts.sync;
        let mut left = self.cfg.retries.sync;
        loop {
            match wait::bit(h, Wait::Sync, m, comp, Field::<u32>::bit(0), true, b).await {
                Ok(_) => return Ok(()),
                Err(wait::Waited::TimedOut { .. }) if left > 0 => {
                    left -= 1;
                    m.write(cmd, 1);
                    b = b.with_limit(
                        b.limit
                            .saturating_mul(u32::from(self.cfg.retries.multiplier)),
                    );
                }
                Err(e) => return Err(e.into()),
            }
        }
    }
    async fn drain<H: Hal + ?Sized>(&self, h: &H) -> Result<()> {
        if self.cfg.embedded {
            self.wait_sync(
                h,
                &self.m,
                INVALIDATION_BARRIER_CMD,
                INVALIDATION_BARRIER_COMP,
            )
            .await?;
        }
        for m in self.syncs {
            self.wait_sync(h, m, SYNC_CMD, SYNC_COMP).await?;
        }
        wait::field(
            h,
            Wait::Idle,
            &self.m,
            STATUS,
            Field::<u32>::range(0, 2),
            0,
            self.cfg.timeouts.idle,
        )
        .await?;
        h.fence(Fence::Full);
        Ok(())
    }
    fn control(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let m = &self.m;
        m.write(CTRL_ERR_RESP_T_PER_VID_SET, 255);
        m.write(INTERRUPT_ENABLE_PER_VID_SET, 255);
        self.write(CTRL0, 0)?;
        h.fence(Fence::DmaWrite);
        m.write(CTRL_PROT_EN_PER_VID_SET, 255);
        self.write(CFG_MPTW_ATTRIBUTE, 0)?;
        h.fence(Fence::Full);
        read(m, STATUS)?;
        Ok(())
    }
    async fn deny<H: Hal + ?Sized>(&mut self, h: &H, next: State) -> Result<()> {
        let info = self.identify()?;
        self.detected = Some(info);
        enter(h, &mut self.state, State::Handoff);
        let r = async {
            self.write(CONTEXT_CFG_VALID_VID, info.assignment)?;
            h.fence(Fence::DmaWrite);
            for vid in selected(info.vids) {
                for i in 0..WRITABLE {
                    self.entry(vid, gb(i), Entry::DENY)?;
                }
            }
            self.launch(h, None);
            self.drain(h).await?;
            self.control(h)?;
            self.bindings = [None; 8];
            for epoch in &mut self.epochs {
                *epoch = epoch.wrapping_add(1);
            }
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() { next } else { State::Failed },
        );
        r
    }
    /// Establish deny-all protection before any domain is installed.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.deny(h, State::Ready).await?;
        self.ready()
    }
    fn verify_vid(&self, vid: u8) -> Result<()> {
        let info = self.ready()?;
        if vid >= 8 || info.vids & (1 << vid) == 0 {
            return Err(Invalid::Vid.into());
        }
        Ok(())
    }
    /// Domain ID bound to the VID. None indicates deny-all.
    pub fn bound(&self, vid: u8) -> Result<Option<u64>> {
        self.verify_vid(vid)?;
        Ok(self.bindings[usize::from(vid)].map(|k| k.id))
    }
    fn install(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        vid: u8,
        key: Option<Key>,
        entry: impl Fn(usize) -> Entry,
    ) -> Result<()> {
        h.fence(Fence::DmaWrite);
        // The initiator is drained. An outstanding hardware syndrome
        // must be captured against the old binding. Emergency deny-all
        // bypasses this check, even if the syndrome is malformed.
        if read(&self.m, FAULT_STATUS)? & (1 << vid) != 0 {
            return Err(Invalid::FaultPending(vid).into());
        }
        enter(h, &mut self.state, State::Syncing);
        for i in 0..WRITABLE {
            if let Err(e) = self.entry(vid, gb(i), entry(i)) {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        let index = usize::from(vid);
        self.bindings[index] = key;
        self.epochs[index] = self.epochs[index].wrapping_add(1);
        self.launch(h, None);
        Ok(())
    }
    /// Install this domain for one VID. Keep all tables pinned. Drain the
    /// initiator and collect its faults with `IrqHandle::take_irq` first.
    pub async fn attach<H: Hal + ?Sized, D: DmaBuffer>(
        &mut self,
        h: &H,
        vid: u8,
        domain: &Domain<D>,
    ) -> Result<()> {
        self.verify_vid(vid)?;
        if self.cfg.deny_all {
            return Err(Invalid::Denied.into());
        }
        if domain.pending() {
            return Err(Invalid::Pending.into());
        }
        let key = domain.key();
        if self
            .bindings
            .iter()
            .flatten()
            .any(|k| k.id == key.id && *k != key)
        {
            return Err(Invalid::Binding.into());
        }
        self.install(h, vid, Some(key), |i| domain.descriptor(i))?;
        self.complete(h).await
    }
    /// Deny every access from this VID. Collect pending faults first, or
    /// use [`Self::stop`] to isolate the entire unit immediately.
    pub async fn detach<H: Hal + ?Sized>(&mut self, h: &H, vid: u8) -> Result<()> {
        self.verify_vid(vid)?;
        self.install(h, vid, None, |_| Entry::DENY)?;
        self.complete(h).await
    }
    fn targets(&self, f: &Flush) -> Result<u8> {
        self.ready()?;
        let mut vids = 0;
        for (i, key) in self.bindings.iter().enumerate() {
            if let Some(k) = key
                && k.id == f.key.id
            {
                if k.seq.wrapping_add(1) != f.key.seq {
                    return Err(Invalid::Stale.into());
                }
                vids |= 1 << i;
            }
        }
        if vids == 0 {
            return Err(Invalid::Binding.into());
        }
        Ok(vids)
    }
    /// Apply changed links and issue a range invalidation. A new
    /// transaction requires completing this one first.
    pub fn begin<H: Barrier + Diag + ?Sized>(&mut self, h: &H, f: &Flush) -> Result<()> {
        let vids = self.targets(f)?;
        enter(h, &mut self.state, State::Syncing);
        h.fence(Fence::DmaWrite);
        let mut changed = f.changed;
        while changed != 0 {
            let region = changed.trailing_zeros() as u8;
            changed &= changed - 1;
            let i = wire::slot(region).expect("driver-produced update");
            for vid in selected(vids) {
                if let Err(e) = self.entry(vid, region, f.image[i]) {
                    enter(h, &mut self.state, State::Failed);
                    return Err(e);
                }
            }
        }
        for vid in selected(vids) {
            self.bindings[usize::from(vid)] = Some(f.key);
        }
        self.launch(h, Some(f.range()));
        Ok(())
    }

    /// Drain all issued barriers. Re-enter after cancellation.
    pub async fn complete<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Syncing {
            return Err(Invalid::State.into());
        }
        let r = self.drain(h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        r
    }
    /// Deny access before removing power. Reattach domains after resume.
    pub async fn suspend<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.ready()?;
        self.deny(h, State::Suspended).await
    }
    /// Restore a blocking assignment after power-up.
    pub async fn resume<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.deny(h, State::Ready).await
    }
    /// Deny access and synchronize. This deliberately leaves hardware
    /// protection enabled. After a failed command, quiesce the initiator
    /// before calling this method and retain memory until it succeeds.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        self.deny(h, State::Stopped).await
    }
}
fn selected(mask: u8) -> impl Iterator<Item = u8> {
    (0..8).filter(move |&i| mask & (1 << i) != 0)
}
fn gb(i: usize) -> u8 {
    wire::gigabyte(i).expect("bounded table index")
}
impl<M: Mmio, D: DmaBuffer> iommu::Attach<Domain<D>, ()> for Controller<'_, M> {
    type Device = u8;
    type Error = Error;
    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        (): &mut (),
        vid: u8,
        domain: &Domain<D>,
    ) -> Result<()> {
        self.attach(h, vid, domain).await
    }
    async fn detach_device<H: Hal + ?Sized>(&mut self, h: &H, (): &mut (), vid: u8) -> Result<()> {
        self.detach(h, vid).await
    }
}
impl<M: Mmio> iommu::Invalidate<Flush> for Controller<'_, M> {
    type Error = Error;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, f: &Flush) -> Result<()> {
        self.begin(h, f)?;
        self.complete(h).await
    }
}
/// Publish to all units first, then wait on each. On failure inspect
/// individual states and stop all affected units before reclaiming memory.
pub async fn sync_group<H: Hal + ?Sized, M: Mmio>(
    units: &mut [Controller<'_, M>],
    h: &H,
    f: &Flush,
) -> Result<()> {
    if units.is_empty() {
        return Err(Invalid::Binding.into());
    }
    for c in units.iter() {
        c.targets(f)?;
    }
    for c in units.iter_mut() {
        c.begin(h, f)?;
    }
    for c in units {
        c.complete(h).await?;
    }
    Ok(())
}
