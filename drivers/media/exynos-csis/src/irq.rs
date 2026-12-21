//! Receiver and channel interrupts in Linux `csi_hw_g_irq_src`,
//! `csi_hw_g_err0_types` and `csi_hw_g_err1_types`. The common four
//! banks are also the event interface in GS LWIS `isp_fe.h`.
use crate::{
    Controller, Error, Fault, Invalid, Options, Result, Revision, Wait,
    ctrl::{full, read},
    regs as r,
};
use hw::{Diag, Mmio, Reg, Sleep, wait::Paced};

hw::flags! {
    /// INT0 receiver and lane errors.
    pub struct Receiver(u32) {
        /// Unknown packet identifier.
        ID=0,"ID";
        /// Payload CRC.
        CRC=1,"CRC";
        /// Packet ECC.
        ECC=2,"ECC";
        /// Invalid link configuration.
        CONFIG=3,"CONFIG";
        /// Data overflow.
        OVERFLOW=4,"OVERFLOW";
        /// Packet header CRC.
        CRC_PH=5,"CRC_PH";
        /// Malformed CRC.
        MAL_CRC=6,"MAL_CRC";
        /// Skew calibration.
        SKEW=7,"SKEW";
        /// Deskew overflow.
        DESKEW=8,"DESKEW";
        /// Invalid high-speed code on lane 0.
        CODE0=12,"CODE0";
        /// Invalid high-speed code on lane 1.
        CODE1=13,"CODE1";
        /// Invalid high-speed code on lane 2.
        CODE2=14,"CODE2";
        /// Invalid high-speed code on lane 3.
        CODE3=15,"CODE3";
        /// Start of transmission on lane 0.
        SOT0=16,"SOT0";
        /// Start of transmission on lane 1.
        SOT1=17,"SOT1";
        /// Start of transmission on lane 2.
        SOT2=18,"SOT2";
        /// Start of transmission on lane 3.
        SOT3=19,"SOT3";
        /// Start-of-transmission synchronization on lane 0.
        SYNC0=20,"SYNC0";
        /// Start-of-transmission synchronization on lane 1.
        SYNC1=21,"SYNC1";
        /// Start-of-transmission synchronization on lane 2.
        SYNC2=22,"SYNC2";
        /// Start-of-transmission synchronization on lane 3.
        SYNC3=23,"SYNC3";
        /// PHY timing.
        TIMING=24,"TIMING";
    }
}

impl Receiver {
    /// Lanes with invalid received high-speed codes.
    #[must_use]
    pub const fn invalid(self) -> u8 {
        ((self.0 >> 12) & 15) as u8
    }
    /// Lanes with start-of-transmission errors.
    #[must_use]
    pub const fn sot(self) -> u8 {
        ((self.0 >> 16) & 15) as u8
    }
    /// Lanes with synchronization errors.
    #[must_use]
    pub const fn sync(self) -> u8 {
        ((self.0 >> 20) & 15) as u8
    }
}
hw::flags! {
    /// INT1 channel summaries.
    pub struct Summary(u32) {
        /// Selected line reached.
        LINE=0,"LINE";
        /// Frame end.
        END=1,"END";
        /// Frame start.
        START=2,"START";
        /// Missing frame end.
        LOST_END=3,"LOST_END";
        /// Missing frame start.
        LOST_START=4,"LOST_START";
        /// Horizontal size mismatch.
        WIDTH=5,"WIDTH";
        /// Vertical size mismatch.
        HEIGHT=6,"HEIGHT";
    }
}

impl Summary {
    /// Summary bits requiring error service.
    pub const ERRORS: Self = Self(0x78);
}

/// Status from one pass over the hardware. Start and end bits identify
/// local outputs. Error details and debug are zero on the events-only
/// interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// Receiver failure bits.
    pub receiver: Receiver,
    /// Channel events.
    pub summary: Summary,
    /// Frame-start outputs.
    pub start: u32,
    /// Frame-end outputs.
    pub end: u32,
    /// Line-end outputs.
    pub line: u32,
    /// Missing frame starts.
    pub lost_start: u32,
    /// Missing frame ends.
    pub lost_end: u32,
    /// Horizontal resolution errors.
    pub width: u32,
    /// Vertical resolution errors.
    pub height: u32,
    /// 8.0 debug status.
    pub debug: u32,
}
impl Irq {
    /// Any represented channel or link error.
    #[inline]
    #[must_use]
    pub const fn has_errors(self) -> bool {
        !self.receiver.is_empty()
            || self.summary.intersects(Summary::ERRORS)
            || self.bad_outputs() != 0
    }
    /// Outputs named by frame sequencing and size errors.
    #[inline]
    #[must_use]
    pub const fn bad_outputs(self) -> u32 {
        self.width | self.height | self.lost_start | self.lost_end
    }
    /// Coalesce notifications from several IRQs without losing other channels.
    #[inline]
    pub fn merge(&mut self, next: Self) {
        self.receiver = self.receiver.with(next.receiver);
        self.summary = self.summary.with(next.summary);
        self.start |= next.start;
        self.end |= next.end;
        self.line |= next.line;
        self.lost_start |= next.lost_start;
        self.lost_end |= next.lost_end;
        self.width |= next.width;
        self.height |= next.height;
        self.debug |= next.debug;
    }
}

/// Accumulated observations. Counts represent asserted channel bits.
/// The hardware frame counters remain authoritative if events coalesce.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Metrics {
    /// Frame starts.
    pub starts: u64,
    /// Frame ends.
    pub ends: u64,
    /// Line events.
    pub lines: u64,
    /// Snapshots containing errors.
    pub errors: u64,
}

#[inline]
fn clear(m: &impl Mmio, reg: Reg<u32>, bits: u32) {
    if bits != 0 {
        m.write(reg, bits);
    }
}

#[inline]
pub(crate) fn take(m: &impl Mmio, rev: Revision, detail: bool) -> Result<Irq> {
    let mut snap = Irq {
        receiver: Receiver(read(m, r::SOURCE0)? & rev.errors()),
        summary: Summary(read(m, r::SOURCE1)? & 0x7f),
        start: full(m, r::START)? & rev.mask(),
        end: full(m, r::END)? & rev.mask(),
        ..Irq::default()
    };
    if detail {
        if rev == Revision::V80 {
            snap.debug = full(m, r::DEBUG)?;
        }
        snap.line = full(m, r::LINE_END)? & rev.mask();
        if snap.summary.intersects(Summary::ERRORS) {
            snap.lost_start = full(m, r::LOST_START)? & rev.mask();
            snap.lost_end = full(m, r::LOST_END)? & rev.mask();
            snap.width = full(m, r::BAD_WIDTH)? & rev.mask();
            snap.height = full(m, r::BAD_HEIGHT)? & rev.mask();
        }
    }
    // Capture all banks before acknowledging. Avoid clearing bits
    // arriving after the snapshot by writing only the observed ones.
    clear(m, r::SOURCE0, snap.receiver.0);
    clear(m, r::SOURCE1, snap.summary.0);
    clear(m, r::START, snap.start);
    clear(m, r::END, snap.end);
    if detail {
        clear(m, r::LINE_END, snap.line);
        clear(m, r::LOST_START, snap.lost_start);
        clear(m, r::LOST_END, snap.lost_end);
        clear(m, r::BAD_WIDTH, snap.width);
        clear(m, r::BAD_HEIGHT, snap.height);
        clear(m, r::DEBUG, snap.debug);
    }
    Ok(snap)
}

/// A single-context interrupt view. Does not borrow the link owner.
pub struct IrqHandle<M> {
    regs: M,
    revision: Revision,
    detail: bool,
}
impl<M: Mmio> IrqHandle<M> {
    /// Independently service an externally configured CSIS link with
    /// the four LWIS-style W1C banks only. The mapping starts at the
    /// link context. No other offsets than 0x14, 0x1c, 0x24 and 0x2c are
    /// touched. The integration layer owns masks and any extra banks.
    pub const fn events(regs: M, revision: Revision) -> Self {
        Self {
            regs,
            revision,
            detail: false,
        }
    }
    /// Snapshot and acknowledge enabled hardware's latched events.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.revision, self.detail)
    }
}

impl<M: Mmio> Controller<M> {
    /// Create the full owner-side interrupt view. Drain before changing state.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            revision: self.cfg.revision,
            detail: true,
        }
    }
    /// Take and dispatch one snapshot synchronously.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Irq> {
        self.live()?;
        self.on_irq(h, take(&self.regs, self.cfg.revision, true))
    }
    /// Process one snapshot. A link or resolution error quiesces
    /// forwarding and retains the full report in [`Self::last_fault`].
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, snapshot: Result<Irq>) -> Result<Irq> {
        if snapshot == Err(Error::Gone) {
            return Err(self.fail(h, Error::Gone));
        }
        self.live()?;
        let irq = snapshot?;
        let m = &mut self.metrics;
        m.starts = m.starts.saturating_add(u64::from(irq.start.count_ones()));
        m.ends = m.ends.saturating_add(u64::from(irq.end.count_ones()));
        m.lines = m.lines.saturating_add(u64::from(irq.line.count_ones()));
        if irq.has_errors() {
            m.errors = m.errors.saturating_add(1);
            self.last_fault = Some(irq);
            return Err(self.fail(
                h,
                Fault::Link {
                    receiver: irq.receiver.0,
                    summary: irq.summary.0,
                }
                .into(),
            ));
        }
        Ok(irq)
    }
    /// Poll until the selected output ends a frame. Use without a
    /// separate IRQ handler. Return coalesced events from all outputs.
    /// A timeout leaves the link running.
    pub async fn wait_frame<H: Sleep + Diag + ?Sized>(&mut self, h: &H, id: u8) -> Result<Irq> {
        self.live()?;
        self.output(id)?;
        self.wait_ends(h, 1 << id, Wait::Frame(id)).await
    }
    /// Poll for at least one frame end on every selected local output.
    /// Use without a separate IRQ handler. The hardware coalesces events
    /// by output and does not compare CSI-2 frame sequence numbers. Arm a
    /// shared capture before triggering the producer and check downstream
    /// completion for frame identity. Timeout preserves the running link.
    pub async fn wait_frames<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mask: u32) -> Result<Irq> {
        self.live()?;
        if mask == 0 || mask & !self.plan().active != 0 {
            return Err(Invalid::Routes.into());
        }
        self.wait_ends(h, mask, Wait::Outputs(mask)).await
    }
    async fn wait_ends<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mask: u32,
        reason: Wait,
    ) -> Result<Irq> {
        if self.cfg.options.contains(Options::ERRORS_ONLY) {
            return Err(Invalid::State.into());
        }
        let mut wait = Paced::start(h, reason, self.cfg.timeouts.frame);
        let mut seen = Irq::default();
        loop {
            seen.merge(self.poll(h)?);
            if seen.end & mask == mask {
                return wait.ready(Ok(seen));
            }
            wait.not_yet(seen.end).await?;
        }
    }
}
