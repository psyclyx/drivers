//! The control path: attach (read the ID registers), bring-up
//! (`arm_smmu_device_reset()`), disable, global bypass, and the global
//! error interrupt.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `arm_smmu_device_hw_probe()` + `arm_smmu_device_iidr_probe()` |
//! | [`Controller::enable`] | `arm_smmu_device_reset()` (+ `arm_smmu_write_strtab()`, `arm_smmu_setup_irqs()`) |
//! | [`Controller::disable`] | `arm_smmu_device_disable()` |
//! | [`Controller::set_gbpa`] | `arm_smmu_update_gbpa()` |
//! | [`IrqHandle::take_irq`] + [`Controller::on_irq`] | `arm_smmu_gerror_handler()` |

use hw::time::{s, us};
use hw::{Bound, Diag, DmaBuffer, Fence, Hal, Mmio, Reg, Sleep, ignore, lifecycle, log, wait};

use crate::caps::{Caps, Features, IdRegs};
use crate::error::{Error, Fault, Result, Wait};
use crate::queue::{CmdQueue, EventQueue};
use crate::quirks::{Firmware, Options, options_for};
use crate::regs::{
    ARM_SMMU_CMDQ_BASE, ARM_SMMU_CMDQ_CONS, ARM_SMMU_CMDQ_PROD, ARM_SMMU_CR0, ARM_SMMU_CR0ACK,
    ARM_SMMU_CR1, ARM_SMMU_CR2, ARM_SMMU_EVTQ_BASE, ARM_SMMU_GBPA, ARM_SMMU_GERROR,
    ARM_SMMU_GERRORN, ARM_SMMU_IDR0, ARM_SMMU_IDR1, ARM_SMMU_IDR3, ARM_SMMU_IDR5, ARM_SMMU_IIDR,
    ARM_SMMU_IRQ_CTRL, ARM_SMMU_IRQ_CTRLACK, ARM_SMMU_SH_ISH, ARM_SMMU_STRTAB_BASE,
    ARM_SMMU_STRTAB_BASE_CFG, CR1_CACHE_WB, Cr0, Cr1, Cr2, GERROR_ERR_MASK, Gbpa, Gerror, IrqCtrl,
    evtq_cons, evtq_prod,
};
use crate::strtab::StreamTable;
use crate::wire::Cmd;
use crate::wire::cmd::{CMDQ_OP_TLBI_EL2_ALL, CMDQ_OP_TLBI_NSNH_ALL};
use crate::wire::queue::Q_OVERFLOW_FLAG;

/// Every bounded wait, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `CR0ACK`/`IRQ_CTRLACK` to follow a write (`arm_smmu_write_reg_sync()`:
    /// `readl_relaxed_poll_timeout_atomic(.., 1, ARM_SMMU_POLL_TIMEOUT_US)`):
    /// 1 s, polled every 1 µs.
    pub ack: Bound,
    /// `GBPA.Update` to clear (`arm_smmu_update_gbpa()`): 1 s, every 1 µs.
    pub gbpa: Bound,
    /// A `CMD_SYNC` to be consumed, or room in the command queue
    /// (`queue_poll()` under `ARM_SMMU_POLL_TIMEOUT_US`): 1 s. Linux spins
    /// then backs off from 1 µs; the poll here is that first 1 µs.
    pub sync: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ack: Bound::new(s(1), us(1)),
        gbpa: Bound::new(s(1), us(1)),
        sync: Bound::new(s(1), us(1)),
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Options from firmware ([`options_for`]); the `IIDR` errata add
    /// theirs at attach.
    pub options: Options,
    /// `ARM_SMMU_FEAT_COHERENCY` from firmware (`dma-coherent`).
    pub coherent: bool,
    /// The kernel runs at EL2 with VHE.
    pub host_vhe: bool,
    /// Wait bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's configuration for an SMMU firmware describes as `fw`
    /// (`arm_smmu_device_dt_probe()` / `arm_smmu_device_acpi_probe()`).
    /// The SMMU is a platform device: there is no PCI id to key on.
    #[must_use]
    pub fn for_firmware(fw: &Firmware<'_>) -> Self {
        Self {
            options: options_for(fw),
            coherent: fw.coherent,
            host_vhe: fw.host_vhe,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Where the SMMU is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: only the ID registers were read.
    New,
    /// `CR0` is clear: no queue runs, traffic follows `GBPA`.
    Disabled,
    /// Queues running, translation enabled (`SMMUEN`).
    Enabled,
    /// A wait failed, the device vanished, or it entered Service Failure
    /// Mode; [`Controller::enable`] again (Linux reprobes).
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Disabled => Reset,
        Enabled => Running,
        Failed => Failed,
    }
}

/// What the owner must do after [`Controller::on_irq`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing beyond what the [`Irq`] says (drain events, skip a command
    /// error).
    None,
    /// The SMMU is in Service Failure Mode: [`Controller::disable`] it
    /// ("device has entered Service Failure Mode!").
    Disable,
}

/// What `take_irq` found, as plain data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// The global errors that were active (`GERROR ^ GERRORN`, masked by
    /// `GERROR_ERR_MASK`). `take_irq` acknowledges none of them: the
    /// command queue's owner does, with
    /// [`CmdQueue::acknowledge`](crate::CmdQueue::acknowledge) (which
    /// skips a failed command first), so `GERRORN` has one writer.
    pub gerror: Gerror,
    /// The event queue holds records (`EVTQ_PROD != EVTQ_CONS`).
    pub events: bool,
    /// The event queue overflowed.
    pub overflow: bool,
    /// The registers read all ones.
    pub gone: bool,
}

impl Irq {
    /// Is a command error waiting for
    /// [`CmdQueue::acknowledge`](crate::CmdQueue::acknowledge)?
    #[must_use]
    pub const fn cmdq_error(&self) -> bool {
        self.gerror.is_set(Gerror::CMDQ_ERR)
    }
}

/// The interrupt side: a register handle and nothing else. `take_irq`
/// reads and returns plain data the owner applies; it writes nothing.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    page1: usize,
}

impl<M: Mmio> IrqHandle<M> {
    /// The SMMU's combined/GERROR/EVTQ interrupt: read `GERROR`/`GERRORN`
    /// and the event queue indices (`arm_smmu_gerror_handler()`'s reads).
    /// Acknowledging is not done here: Linux writes `GERRORN = GERROR`
    /// only after `arm_smmu_cmdq_skip_err()`, which needs the command
    /// queue, so the queue's owner acknowledges
    /// ([`CmdQueue::acknowledge`](crate::CmdQueue::acknowledge)) and
    /// `GERRORN` is written from one context only. SMMUv3 interrupts are
    /// MSIs or edge-triggered lines (as firmware describes them), so an
    /// error left active until then does not re-interrupt; an embedder
    /// with a level-triggered line masks it until the acknowledgement.
    /// Takes no `hal`: it cannot log or wait.
    #[must_use]
    pub fn take_irq(&self) -> Irq {
        let gerror = self.regs.read(ARM_SMMU_GERROR);
        if gerror.raw() == u32::MAX {
            return Irq {
                gone: true,
                ..Irq::default()
            };
        }
        let gerrorn = self.regs.read(ARM_SMMU_GERRORN);
        let active = (gerror.raw() ^ gerrorn.raw()) & GERROR_ERR_MASK;
        let prod = self.regs.read(evtq_prod(self.page1));
        let cons = self.regs.read(evtq_cons(self.page1));
        Irq {
            gerror: Gerror(active),
            events: (prod ^ cons) & !Q_OVERFLOW_FLAG != 0,
            overflow: (prod ^ cons) & Q_OVERFLOW_FLAG != 0,
            gone: false,
        }
    }
}

/// The SMMU: its registers, capabilities and lifecycle. The queues, the
/// stream table, CD tables and domains are separate values the caller
/// owns.
#[derive(Debug)]
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    caps: Caps,
    state: State,
    enabled_at_attach: bool,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `IDR0/1/3/5`, `IIDR` and `CR0`, decode what the SMMU
    /// offers and apply the `IIDR` errata. Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let idr0 = regs.read(ARM_SMMU_IDR0);
        if idr0.raw() == u32::MAX {
            return Err(Error::Gone);
        }
        let id = IdRegs {
            idr0: idr0.raw(),
            idr1: regs.read(ARM_SMMU_IDR1).raw(),
            idr3: regs.read(ARM_SMMU_IDR3).raw(),
            idr5: regs.read(ARM_SMMU_IDR5).raw(),
            iidr: regs.read(ARM_SMMU_IIDR).raw(),
        };
        let cr0 = regs.read(ARM_SMMU_CR0);
        if [id.idr1, id.idr3, id.idr5, id.iidr, cr0.raw()].contains(&u32::MAX) {
            return Err(Error::Gone);
        }
        let mut c = Self::attach_with(regs, cfg, id)?;
        c.enabled_at_attach = cr0.is_set(Cr0::SMMUEN);
        Ok(c)
    }

    /// Attach with ID register values the caller already has (a control
    /// process handed them by another, a captured dump, an emulator):
    /// reads and writes nothing. [`enabled_at_attach`](Self::enabled_at_attach)
    /// is then `false`; `enable` still checks `CR0` itself.
    pub fn attach_with(regs: M, cfg: Config, id: IdRegs) -> Result<Self> {
        let fw = Firmware {
            coherent: cfg.coherent,
            host_vhe: cfg.host_vhe,
            ..Firmware::default()
        };
        let caps = Caps::decode(id, &fw, cfg.options)?;
        Ok(Self {
            regs,
            cfg,
            caps,
            state: State::New,
            enabled_at_attach: false,
        })
    }

    /// What the SMMU offers.
    #[must_use]
    pub const fn caps(&self) -> &Caps {
        &self.caps
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }

    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// Was translation enabled when we attached (firmware or a previous
    /// kernel left it on)? `enable` then aborts traffic through `GBPA`
    /// while it resets ("SMMU currently enabled! Resetting...").
    #[must_use]
    pub const fn enabled_at_attach(&self) -> bool {
        self.enabled_at_attach
    }

    /// A clone of the register handle (for the queues and the
    /// [`IrqHandle`]).
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }

    /// The interrupt side.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            page1: self.caps.page1(),
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    /// `arm_smmu_write_reg_sync()`: write `reg`, wait for `ack` to read the
    /// same value.
    async fn write_reg_sync<H, T>(
        &self,
        hal: &H,
        reg: Reg<T>,
        ack: Reg<T>,
        val: T,
        what: Wait,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        T: hw::mmio::Access + Copy + PartialEq + Into<u32>,
    {
        self.regs.write(reg, val);
        let want: u32 = val.into();
        wait::until(hal, what, self.cfg.timeouts.ack, || {
            let v: u32 = self.regs.read(ack).into();
            if v == u32::MAX && want != u32::MAX {
                Some(Err(Error::Gone))
            } else {
                (v == want).then_some(Ok(()))
            }
        })
        .await?
    }

    async fn write_cr0<H: Sleep + Diag + ?Sized>(&self, hal: &H, cr0: Cr0) -> Result<()> {
        self.write_reg_sync(
            hal,
            ARM_SMMU_CR0,
            ARM_SMMU_CR0ACK,
            cr0,
            Wait::Cr0Ack { cr0: cr0.raw() },
        )
        .await
    }

    /// `arm_smmu_update_gbpa()`: wait out any update, set or clear
    /// `GBPA.ABORT` (what happens to traffic while `SMMUEN` is clear),
    /// and wait for the update to land.
    pub async fn set_gbpa<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, abort: bool) -> Result<()> {
        let t = self.cfg.timeouts.gbpa;
        let reg = wait::bit(
            hal,
            Wait::Gbpa,
            &self.regs,
            ARM_SMMU_GBPA,
            Gbpa::UPDATE,
            false,
            t,
        )
        .await?;
        let new = reg
            .with(Gbpa::ABORT, u32::from(abort))
            .with(Gbpa::UPDATE, 1);
        self.regs.write(ARM_SMMU_GBPA, new);
        // "GBPA not responding to update"
        wait::bit(
            hal,
            Wait::Gbpa,
            &self.regs,
            ARM_SMMU_GBPA,
            Gbpa::UPDATE,
            false,
            t,
        )
        .await?;
        Ok(())
    }

    /// `arm_smmu_device_reset()`: disable, program the table and queue
    /// attributes, the stream table and the command queue; start the
    /// command queue and invalidate every cached configuration and TLB
    /// entry; start the event queue; enable the GERROR and EVTQ
    /// interrupts; then translation (`SMMUEN`). Each `CR0` change waits
    /// for `CR0ACK`.
    ///
    /// The stream table must hold an STE for every StreamID that may DMA
    /// (Linux fills it with abort STEs; bypass ones keep devices working
    /// untranslated). The PRI queue is not used (see the README).
    pub async fn enable<H, M1, D1, M2, D2, D3, const L2: usize>(
        &mut self,
        hal: &H,
        cmdq: &mut CmdQueue<M1, D1>,
        evtq: &mut EventQueue<M2, D2>,
        strtab: &StreamTable<D3, L2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M1: Mmio,
        D1: DmaBuffer,
        M2: Mmio,
        D2: DmaBuffer,
        D3: DmaBuffer,
    {
        match self.enable_inner(hal, cmdq, evtq, strtab).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Enabled);
                log!(
                    hal,
                    Info,
                    "enabled: {} StreamID bits ({} table), cmdq {} evtq {} entries, oas {}, features {:?}",
                    strtab.log2size(),
                    if strtab.is_two_level() {
                        "2-level"
                    } else {
                        "linear"
                    },
                    cmdq.entries(),
                    evtq.entries(),
                    self.caps.oas,
                    self.caps.features
                );
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn enable_inner<H, M1, D1, M2, D2, D3, const L2: usize>(
        &mut self,
        hal: &H,
        cmdq: &mut CmdQueue<M1, D1>,
        evtq: &mut EventQueue<M2, D2>,
        strtab: &StreamTable<D3, L2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M1: Mmio,
        D1: DmaBuffer,
        M2: Mmio,
        D2: DmaBuffer,
        D3: DmaBuffer,
    {
        // The tables and queues the caller filled are device memory: order
        // them before the first register write.
        hal.fence(Fence::DmaWrite);

        // "Clear CR0 and sync (disables SMMU and queue processing)"
        let cr0 = self.regs.read(ARM_SMMU_CR0);
        if cr0.raw() == u32::MAX {
            return Err(Error::Gone);
        }
        if cr0.is_set(Cr0::SMMUEN) {
            log!(hal, Warn, "SMMU currently enabled! Resetting...");
            // linux: arm_smmu_device_reset() ignores arm_smmu_update_gbpa()
            let r = self.set_gbpa(hal, true).await;
            ignore(hal, Wait::Gbpa, r);
        }
        self.write_cr0(hal, Cr0(0)).await?;
        lifecycle::enter(hal, &mut self.state, State::Disabled);

        // CR1 (table and queue memory attributes)
        let cr1 = Cr1(0)
            .with(Cr1::TABLE_SH, ARM_SMMU_SH_ISH)
            .with(Cr1::TABLE_OC, CR1_CACHE_WB)
            .with(Cr1::TABLE_IC, CR1_CACHE_WB)
            .with(Cr1::QUEUE_SH, ARM_SMMU_SH_ISH)
            .with(Cr1::QUEUE_OC, CR1_CACHE_WB)
            .with(Cr1::QUEUE_IC, CR1_CACHE_WB);
        self.regs.write(ARM_SMMU_CR1, cr1);
        // CR2 (random crap)
        let cr2 = Cr2(0).with(Cr2::PTM, 1).with(Cr2::RECINVSID, 1).with(
            Cr2::E2H,
            u32::from(self.caps.features.contains(Features::E2H)),
        );
        self.regs.write(ARM_SMMU_CR2, cr2);

        // Stream table
        self.regs.write(ARM_SMMU_STRTAB_BASE, strtab.base_reg());
        self.regs.write(ARM_SMMU_STRTAB_BASE_CFG, strtab.base_cfg());

        // Command queue
        cmdq.reset_to_prod();
        self.regs.write(ARM_SMMU_CMDQ_BASE, cmdq.q_base());
        self.regs.write(ARM_SMMU_CMDQ_PROD, cmdq.prod());
        self.regs.write(ARM_SMMU_CMDQ_CONS, cmdq.prod());
        let mut enables = Cr0(0).with(Cr0::CMDQEN, 1);
        self.write_cr0(hal, enables).await?;

        // "Invalidate any cached configuration"
        cmdq.issue(hal, [Cmd::cfgi_all()]).await?;
        // "Invalidate any stale TLB entries"
        if self.caps.features.contains(Features::HYP) {
            cmdq.issue(hal, [Cmd::op(CMDQ_OP_TLBI_EL2_ALL)]).await?;
        }
        cmdq.issue(hal, [Cmd::op(CMDQ_OP_TLBI_NSNH_ALL)]).await?;

        // Event queue
        evtq.reset();
        let page1 = evtq.page1();
        self.regs.write(ARM_SMMU_EVTQ_BASE, evtq.q_base());
        self.regs.write(evtq_prod(page1), 0);
        self.regs.write(evtq_cons(page1), 0);
        enables = enables.with(Cr0::EVTQEN, 1);
        self.write_cr0(hal, enables).await?;

        if self.caps.features.contains(Features::ATS) {
            enables = enables.with(Cr0::ATSCHK, 1);
            self.write_cr0(hal, enables).await?;
        }

        // arm_smmu_setup_irqs(): "Disable IRQs first", then enable
        // GERROR and EVTQ interrupt generation (failure only warns).
        self.write_reg_sync(
            hal,
            ARM_SMMU_IRQ_CTRL,
            ARM_SMMU_IRQ_CTRLACK,
            IrqCtrl(0),
            Wait::IrqCtrlAck { irq_ctrl: 0 },
        )
        .await?;
        let irqen = IrqCtrl(0)
            .with(IrqCtrl::EVTQ_IRQEN, 1)
            .with(IrqCtrl::GERROR_IRQEN, 1);
        let r = self
            .write_reg_sync(
                hal,
                ARM_SMMU_IRQ_CTRL,
                ARM_SMMU_IRQ_CTRLACK,
                irqen,
                Wait::IrqCtrlAck {
                    irq_ctrl: irqen.raw(),
                },
            )
            .await;
        // linux: "failed to enable irqs" is a warning, reset carries on
        ignore(
            hal,
            Wait::IrqCtrlAck {
                irq_ctrl: irqen.raw(),
            },
            r,
        );

        // "Enable the SMMU interface"
        enables = enables.with(Cr0::SMMUEN, 1);
        self.write_cr0(hal, enables).await?;
        Ok(())
    }

    /// `arm_smmu_device_disable()`: clear `CR0` (translation and every
    /// queue) and wait for `CR0ACK`. Traffic then follows `GBPA` (bypass
    /// unless [`set_gbpa`](Self::set_gbpa) said abort).
    pub async fn disable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.write_cr0(hal, Cr0(0)).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Disabled);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// Apply what [`IrqHandle::take_irq`] found: Service Failure Mode
    /// fails the controller and asks the owner to disable it, as
    /// `arm_smmu_gerror_handler()` does. Never waits, never logs.
    pub fn on_irq(&mut self, irq: Irq) -> Escalation {
        if irq.gone {
            self.state = State::Failed;
            return Escalation::None;
        }
        if irq.gerror.is_set(Gerror::SFM_ERR) {
            self.state = State::Failed;
            return Escalation::Disable;
        }
        Escalation::None
    }

    /// The service failure as an error, for callers that turn an
    /// [`Escalation::Disable`] into one.
    #[must_use]
    pub const fn service_failure() -> Error {
        Error::Device(Fault::ServiceFailure)
    }

    /// The register handle.
    pub fn regs(&self) -> &M {
        &self.regs
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> M {
        self.regs
    }
}
