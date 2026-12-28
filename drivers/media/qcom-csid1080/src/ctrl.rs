//! Reset, programming, register update and stop.

use crate::irq::{read, take};
use crate::regs as r;
use crate::wire::{Config, Mark, Path, Paths, Plan, Update, Variant};
use crate::{Error, Events, Fault, Invalid, Irq, IrqHandle, Result, Unsupported, Wait, wire::Row};
use hw::{Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Untouched mapping.
    Attached,
    /// A reset runs.
    Resetting,
    /// Paths programmed, receiver off.
    Ready,
    /// Receiver on.
    Running,
    /// Halted and reset.
    Stopped,
    /// Needs [`Controller::configure`] or [`Controller::stop`].
    Failed,
    /// The hardware is gone.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Resetting=>Reset,Ready=>Configured,Running=>Running,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// One decoder.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    plan: Plan,
    state: State,
    version: Option<u32>,
    active: Paths,
    crc: u16,
    bank: bool,
}

impl<M: Mmio> Controller<M> {
    /// Validate the setup without touching the device.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            cfg,
            plan,
            state: State::Attached,
            version: None,
            active: Paths::NONE,
            crc: 0,
            bank: false,
        })
    }
    /// Lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Revision seen by the last reset.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Paths that forward packets.
    #[must_use]
    pub const fn active(&self) -> Paths {
        self.active
    }
    /// The register words in use.
    #[must_use]
    pub const fn plan(&self) -> &Plan {
        &self.plan
    }
    /// Return the mapping. Stop first.
    pub fn into_inner(self) -> M {
        self.regs
    }
    /// The mapping for the interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            variant: self.cfg.variant,
            paths: self.plan.paths,
        }
    }

    fn rows(&self) -> impl Iterator<Item = (Path, Row)> + use<M> {
        let (variant, paths) = (self.cfg.variant, self.plan.paths);
        Path::ALL
            .into_iter()
            .filter(move |p| paths.has(*p))
            .filter_map(move |p| variant.row(p).map(|row| (p, row)))
    }

    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let state = if e == Error::Gone {
            State::Gone
        } else {
            self.mask();
            State::Failed
        };
        self.active = Paths::NONE;
        enter(h, &mut self.state, state);
        e
    }

    // linux: cam_ife_csid_ver2_maskout_all_irqs()
    fn mask(&self) {
        for reg in [
            r::TOP_MASK,
            r::TOP2_MASK,
            r::DONE_MASK,
            r::RX_MASK,
            r::RX2_MASK,
        ] {
            self.regs.write(reg, 0);
        }
        for (_, row) in self.rows() {
            self.regs.write(row.irq(1), 0);
        }
    }

    // linux: cam_ife_csid_ver2_enable_hw()
    fn acknowledge(&self) {
        self.regs.write(r::TOP_CLEAR, r::RESET_DONE);
        self.regs.write(r::TOP2_CLEAR, 1);
        self.regs.write(r::RX_CLEAR, 0x0fff_ffff);
        self.regs.write(r::RX2_CLEAR, 0x0fff_ffff);
        for (_, row) in self.rows() {
            self.regs.write(row.irq(2), r::PATH_ALL);
        }
        self.regs.write(r::IRQ_CMD, 1);
    }

    // linux: cam_ife_csid_ver2_internal_reset()
    async fn reset<H: Sleep + Diag + ?Sized>(&self, h: &H, what: Wait) -> Result<()> {
        // A completion of an earlier reset must not satisfy this wait.
        self.regs.write(r::TOP_CLEAR, r::RESET_DONE);
        self.regs.write(r::IRQ_CMD, 1);
        let (scope, cmd) = if what == Wait::Software {
            // Cut the input off first.
            self.regs.write(r::RX_CFG0, 0);
            self.regs.write(r::RX_CFG1, 0);
            (r::RESET_ALL, r::RESET_SOFTWARE)
        } else {
            (0, r::RESET_HARDWARE)
        };
        self.regs.write(r::RESET_CFG, scope | r::RESET_NOW);
        self.regs.write(r::RESET_CMD, cmd);
        wait::bit(
            h,
            what,
            &self.regs,
            r::TOP_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.regs.write(r::TOP_CLEAR, r::RESET_DONE);
        self.regs.write(r::IRQ_CMD, 1);
        Ok(())
    }

    fn program(&self) {
        for (p, row) in self.rows() {
            let Some(w) = self.plan.programs[p as usize] else {
                continue;
            };
            let set = |rel: Reg<u32>, v: Option<u32>| {
                if let Some(v) = v {
                    self.regs.write(row.reg(rel), v);
                }
            };
            set(r::CFG0, Some(w.cfg0 & !(1 << 31)));
            set(r::TYPES0, w.types[0]);
            set(r::TYPES1, w.types[1]);
            set(r::HCROP, w.crop.map(|c| c[0]));
            set(r::VCROP, w.crop.map(|c| c[1]));
            set(r::CFG1, w.cfg1);
            set(r::CFG0, Some(w.cfg0));
            set(r::EPOCH, w.epoch);
            set(r::CTRL, Some(row.start));
        }
        if let Some(v) = self.plan.coupled_channel {
            self.regs.write(r::RX_MODE_ID, v);
        }
        if let Some(v) = self.plan.coupling {
            self.regs.write(r::SHDR_CFG, v);
        }
        if let Some(v) = self.cfg.composite {
            self.regs.write(r::IPP_COMPOSITE, u32::from(v));
        }
    }

    async fn setup<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        if self.cfg.expected.is_some_and(|v| v != version) {
            return Err(Unsupported::Version(version).into());
        }
        self.version = Some(version);
        self.mask();
        self.acknowledge();
        self.reset(h, Wait::Software).await?;
        self.crc = 0;
        self.program();
        read(&self.regs, r::HW_VERSION)?;
        Ok(())
    }

    /// Reset the decoder and program every path, receiver off.
    ///
    /// Dropping the future leaves a reset running; call it again or
    /// [`Self::stop`].
    pub async fn configure<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running => return Err(Invalid::State.into()),
            _ => {}
        }
        enter(h, &mut self.state, State::Resetting);
        match self.setup(h).await {
            Ok(()) => {
                enter(h, &mut self.state, State::Ready);
                Ok(())
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }

    /// Words that make `paths` take over what was written since the last
    /// frame. `addresses` includes the front end's write addresses.
    pub fn update_words(&self, paths: Paths, addresses: bool) -> Result<Update> {
        if paths.is_empty() || !self.plan.paths.contains(paths) {
            return Err(Invalid::Paths(paths.0).into());
        }
        let set = self
            .rows()
            .filter(|(p, _)| paths.has(*p))
            .fold(0, |set, (_, row)| set | row.update);
        Ok(Update {
            registers: set,
            addresses: addresses.then_some(set),
            apply: 1 | u32::from(self.bank) << self.cfg.variant.bank_shift(),
        })
    }

    fn apply(&self, u: Update) {
        for (reg, v) in u.pairs().into_iter().flatten() {
            self.regs.write(reg, v);
        }
    }

    /// Take over new settings at the next frame boundary. Write the front
    /// end's buffer addresses first.
    pub fn update(&mut self, paths: Paths, addresses: bool) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.apply(self.update_words(paths, addresses)?);
        Ok(())
    }

    /// Pick the other sensor mode bank for the updates that follow.
    pub fn select_bank(&mut self, second: bool) {
        self.bank = second;
    }

    /// Enable interrupts and the receiver, then resume every path at the
    /// next frame boundary. The front end must be able to take data.
    // linux: cam_ife_csid_ver2_start()
    pub fn resume<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let mut top = r::TOP_RX | r::TOP_SWITCH | r::TOP_TOP2;
        for (_, row) in self.rows() {
            top |= row.top;
            self.regs.write(
                row.irq(1),
                row.fatal | r::PATH_WARN | r::RUP_DONE | r::RUP_MISS | r::EOF | r::EPOCH0,
            );
        }
        if self.cfg.buffers != 0 {
            top |= r::TOP_DONE;
            self.regs.write(r::DONE_MASK, self.cfg.buffers);
        }
        if self.cfg.composite.is_some() {
            top |= r::TOP_COMPOSITE_DONE;
        }
        self.regs
            .write(r::TOP2_MASK, self.cfg.variant.top2_errors());
        self.regs.write(r::TOP_MASK, top);
        self.apply(self.update_words(self.plan.paths, true)?);
        self.regs.write(r::RX_CFG0, self.plan.rx[0]);
        self.regs.write(r::RX_CFG1, self.plan.rx[1]);
        self.regs
            .write(r::RX_MASK, r::RX_FATAL | r::RX_CRC_ERROR | r::RX_UNMAPPED);
        for (_, row) in self.rows() {
            self.regs.write(row.reg(r::CTRL), row.start | 1);
        }
        self.active = self.plan.paths;
        enter(h, &mut self.state, State::Running);
        read(&self.regs, r::HW_VERSION).map_err(|e| self.fail(h, e))?;
        Ok(())
    }

    /// Consume one acknowledged interrupt. A fatal receiver error masks the
    /// interrupts, ends the stream and returns [`Fault::Receiver`].
    // linux: cam_ife_csid_ver2_rx_err_process_top_half()
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Result<Irq>) -> Result<Events> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = irq.map_err(|e| self.fail(h, e))?;
        let mut e = Events::decode(&irq, self.cfg.variant);
        if self.state != State::Running {
            return Ok(e);
        }
        if irq.rx & r::RX_CRC_ERROR != 0 {
            self.crc = self.crc.saturating_add(1);
        }
        if irq.rx & r::RX_FATAL != 0 || self.crc > self.cfg.crc_limit {
            return Err(self.fail(h, Fault::Receiver(irq.rx).into()));
        }
        e.receiver = irq.rx & (r::RX_CRC_ERROR | r::RX_UNMAPPED);
        Ok(e)
    }

    /// Acknowledge and apply what is pending, without an interrupt.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Events> {
        let irq = take(&self.regs, self.cfg.variant, self.plan.paths);
        self.on_irq(h, irq)
    }

    /// Timestamp of a frame boundary in 19.2 MHz ticks. A second channel on
    /// the path costs the two lowest bits.
    // linux: cam_ife_csid_ver2_get_time_stamp()
    pub async fn timestamp<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        p: Path,
        mark: Mark,
    ) -> Result<u64> {
        let (Some(row), Some(w)) = (self.cfg.variant.row(p), self.plan.programs[p as usize]) else {
            return Err(Invalid::Path(p as u8).into());
        };
        let first = if p.is_raw() { 0x124 } else { 0x0e0 };
        let low: Reg<u32> = Reg::new(row.base + first + 8 * mark as usize);
        let high: Reg<u32> = Reg::new(low.offset + 4);
        // The kernel reads each half once; a carry between the two reads
        // would move the time by 224 s.
        let mut pace = wait::Paced::start(h, Wait::Timestamp(p as u8), self.cfg.timeouts.timestamp);
        let mut top = read(&self.regs, high)?;
        loop {
            let ticks = self.regs.read(low);
            let again = read(&self.regs, high)?;
            if again == top {
                pace.ready(u64::from(top));
                let mixed = if w.types[0].is_some() { 3 } else { 0 };
                return Ok(u64::from(top) << 32 | u64::from(ticks & !mixed));
            }
            pace.not_yet(u64::from(again)).await?;
            top = again;
        }
    }

    /// Packets, corrected headers and checksum errors since the last reset.
    pub fn counters(&self) -> Result<[u32; 3]> {
        Ok([
            read(&self.regs, r::RX_PACKETS)?,
            read(&self.regs, r::RX_ECC)?,
            read(&self.regs, r::RX_CRC)?,
        ])
    }

    /// Halt every path now and reset it. Works in every state but
    /// [`State::Gone`], also after a dropped [`Self::configure`].
    // linux: cam_ife_csid_ver2_stop()
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.state, State::Resetting);
        self.active = Paths::NONE;
        self.mask();
        if let Err(e) = self.reset(h, Wait::Paths).await {
            return Err(self.fail(h, e));
        }
        // Clean the decoder, which the kernel does when the PHY enters
        // standby, and the interrupt controller.
        self.regs.write(r::RX_CFG0, 0);
        self.regs.write(r::RESET_CFG, r::RESET_ALL | r::RESET_NOW);
        self.regs.write(r::RESET_CMD, r::RESET_IRQ);
        read(&self.regs, r::HW_VERSION).map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Full or lite.
    #[must_use]
    pub const fn variant(&self) -> Variant {
        self.cfg.variant
    }
}
