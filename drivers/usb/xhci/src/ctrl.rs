//! The control path: controller bring-up, the command ring, commands, and
//! root hub ports (Linux `xhci.c`: `xhci_gen_setup`, `xhci_halt`,
//! `xhci_reset`, `xhci_init`, `xhci_run`, `xhci_setup_device`; `xhci-ring.c`:
//! `queue_command`, `handle_cmd_completion`, `xhci_abort_cmd_ring`;
//! `xhci-hub.c` for ports; `pci-quirks.c` for the BIOS handoff).
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, with deadlines measured on `Hal::now` by
//! [`hw::wait`]. Nothing here is called from an
//! interrupt handler.
//!
//! ## How completions reach the control path
//!
//! The command ring is owned by the control path alone. The interrupt
//! handler never touches it: it forwards Command Completion Events (16
//! bytes of plain data) to whoever is waiting, through whatever mailbox the
//! kernel likes. The async command functions take that mailbox as a
//! closure, `events: &mut impl FnMut() -> Option<CommandCompletionEvent>`,
//! which they poll between sleeps. A single-threaded host can make the
//! closure drain the [`Interrupter`](crate::xfer::Interrupter) directly.

mod program;
mod reset;
pub use reset::{HostReset, PortReset};

use core::time::Duration;
use hw::Hal;

use hw::dma::{BusAddr, DmaBuffer};
use hw::hal::{Barrier, Diag, Fence, Sleep};
use hw::mmio::{Access, Mmio, Reg, Window};
use hw::pci::{ConfigMmio, PciConfig};
use hw::time::{ms, s, us};
use hw::wait::{self, Bound};
use hw::{Field, PciKey, Register, log};

use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::mem::Dcbaa;
use crate::quirks::{Quirks, quirks_for};
use crate::regs::{
    CONFIG, CRCR, CRCR_LO, Capabilities, Config as ConfigReg, Crcr, CrcrLo, DCBAAP, DNCTRL,
    DNCTRL_FWAKE, DNCTRL_MASK, InterrupterRegs, LinkState, PAGESIZE, PAGESIZE_MASK, PortMap,
    PortRegs, Portsc, Speed, USBCMD, USBLEGCTLSTS_DISABLE_SMI, USBLEGCTLSTS_OFFSET,
    USBLEGCTLSTS_SMI_EVENTS, USBSTS, Usbcmd, Usblegsup, Usbsts, interrupter_regs_offset,
    port_regs_offset,
};
use crate::ring::TrbRing;
use crate::wire::TransferEvent;
use crate::wire::{Command, CommandCompletionEvent, CompletionCode, ContextSize, Trb, TrbType};
use crate::xfer::{Completion, ControlRequest, Doorbells, TdDone, TransferRing};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values. A bound is a limit and the interval it is polled at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// HCHalted after clearing Run/Stop; spec says 16 ms, Linux
    /// `XHCI_MAX_HALT_USEC` uses 32 ms "as some hosts take longer". Polled
    /// every 50 µs (Linux spins with 1 µs delays; a sleeping poll is
    /// coarser).
    pub halt: Bound,
    /// HCRST and CNR to clear (Linux `XHCI_RESET_LONG_USEC`, 10 s).
    pub reset: Bound,
    /// BIOS to release the legacy semaphore (`quirk_usb_handoff_xhci`, 1 s,
    /// `udelay(10)` steps).
    pub bios_handoff: Bound,
    /// CNR to clear during handoff before the first operational write
    /// (`quirk_usb_handoff_xhci`, 5 s).
    pub handoff_ready: Bound,
    /// A command to complete (Linux `XHCI_CMD_DEFAULT_TIMEOUT`, 5 s),
    /// looking at the event mailbox every `event_poll`.
    pub command: Bound,
    /// CRCR.CRR to clear after Command Abort (`xhci_abort_cmd_ring`, 5 s).
    pub abort: Bound,
    /// The Command Ring Stopped event after CRR cleared (`xhci_abort_cmd_ring`,
    /// 2 s).
    pub abort_event: Bound,
    /// Port reset to complete (USB core `HUB_RESET_TIMEOUT`, 800 ms, in
    /// `hub_port_wait_reset`'s 10 ms steps).
    pub port_reset: Bound,
    /// Initial wait after asserting a port reset (USB core
    /// `HUB_ROOT_RESET_TIME` 60 ms for USB 2 root ports, `HUB_BH_RESET_TIME`
    /// 50 ms for warm reset).
    pub port_reset_delay: Duration,
    /// Recovery after a port reset before the first request (USB 2.0 7.1.7.5
    /// TRSTRCY, 10 ms).
    pub port_reset_recovery: Duration,
    /// A USB 3 link to leave Polling (`XHCI_PORT_POLLING_LFPS_TIME` 36 ms,
    /// checked up to ten times).
    pub link_training: Bound,
    /// A control transfer on EP0 (USB core `USB_CTRL_GET_TIMEOUT`, 5 s).
    pub control_transfer: Bound,
    /// Polling interval for the event ring while a transfer the caller
    /// bounds itself is outstanding (an interrupt-driven host wakes the
    /// future itself).
    pub event_poll: Duration,
    /// Fixed delay after setting HCRST on Intel hosts (`xhci_reset`: "may
    /// result in a system hang very rarely" without it, `udelay(1000)`).
    pub intel_reset_delay: Duration,
    /// Fixed delay after a real Address Device (USB 2.0 9.2.6.3 SetAddress
    /// recovery `TDSETADDR`, 2 ms; Linux lets the USB core wait).
    pub set_address_recovery: Duration,
    /// The ASMedia indirect-write bit in configuration space to clear
    /// (`usb_asmedia_wait_write()`: 1000 looks 50 µs apart).
    pub asmedia_write: Bound,
    /// Delay before suspend for XHCI_SUSPEND_DELAY.
    pub suspend_delay: Duration,
    /// Halt at suspend (twice the normal bound).
    pub suspend_halt: Bound,
    /// Halt at suspend for XHCI_SLOW_SUSPEND.
    pub slow_suspend_halt: Bound,
    /// Controller Save State and Restore State.
    pub save: Bound,
    /// Maximum time to retrieve hidden state from the scratchpad array.
    pub restore: Bound,
    /// Run/Stop after restoring state.
    pub resume: Bound,
    /// Allow links to enter U3 before gating clocks.
    pub suspend_settle: Duration,
    /// USB 2 resume K signalling.
    pub resume_signal: Duration,
    /// Resume completion or exit from hardware L1.
    pub link_resume: Bound,
    /// Observe wake from a suspended SuperSpeed device on runtime resume.
    pub wake_event: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        halt: Bound::new(ms(32), us(50)),
        reset: Bound::new(s(10), us(50)),
        bios_handoff: Bound::new(s(1), us(10)),
        handoff_ready: Bound::new(s(5), us(50)),
        command: Bound::new(s(5), us(100)),
        abort: Bound::new(s(5), us(50)),
        abort_event: Bound::new(s(2), us(100)),
        port_reset: Bound::new(ms(800), ms(10)),
        port_reset_delay: ms(50),
        port_reset_recovery: ms(10),
        link_training: Bound::new(ms(360), ms(36)),
        control_transfer: Bound::new(s(5), us(100)),
        event_poll: us(100),
        intel_reset_delay: ms(1),
        set_address_recovery: ms(2),
        asmedia_write: Bound::new(ms(50), us(50)),
        suspend_delay: ms(1),
        suspend_halt: Bound::new(ms(64), us(50)),
        slow_suspend_halt: Bound::new(ms(640), us(50)),
        save: Bound::new(ms(20), us(50)),
        restore: Bound::new(ms(100), us(50)),
        resume: Bound::new(ms(250), us(50)),
        suspend_settle: ms(5),
        resume_signal: ms(20),
        link_resume: Bound::new(ms(10), us(100)),
        wake_event: Bound::new(ms(120), ms(1)),
    };
}

/// Retry counts, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Soft retries of a USB Transaction Error on a bulk TD before it is
    /// given back halted (Linux `MAX_SOFT_RETRY`, 3).
    pub soft_retry: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { soft_retry: 3 };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Quirks to apply ([`quirks_for`] for a PCI host). What the
    /// controller itself reveals at attach is kept apart
    /// ([`Controller::detected`]).
    pub quirks: Quirks,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// An Intel EHCI controller (class `0x0c0320`, vendor Intel) is on the
    /// bus, so an Intel xHC shares ports with it and
    /// [`Controller::init_pci`] routes them to xHCI
    /// (`usb_enable_intel_xhci_ports()` looks for one with
    /// `for_each_pci_dev()`). A bus-level fact: the caller sets it from
    /// its PCI scan; `false` by default.
    pub intel_ehci_companion: bool,
}

impl Config {
    /// `quirks` with Linux's timeouts and retries.
    #[must_use]
    pub const fn new(quirks: Quirks) -> Self {
        Self {
            quirks,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            intel_ehci_companion: false,
        }
    }
    /// Linux's defaults for a PCI host: `xhci_pci_quirks()` keyed on the
    /// id and revision (`PciKey::read_from(cfg)`) and the interface
    /// version (`HCIVERSION` from the BAR). Linux binds every xHCI
    /// class device, so this is always `Some`.
    #[must_use]
    pub const fn for_pci(key: PciKey, hci_version: u16) -> Option<Self> {
        Some(Self::new(quirks_for(key, hci_version)))
    }
}

/// What a BIOS handoff found (Linux `quirk_usb_handoff_xhci`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Handoff {
    /// No USB Legacy Support capability: nothing to hand off.
    NoLegacyCap,
    /// The OS already owned the controller, or the BIOS released it in time.
    Released,
    /// The BIOS did not release the semaphore within the timeout; ownership
    /// was taken by force ("Assume a buggy BIOS and take HC ownership
    /// anyway").
    Forced,
}

/// Where an Intel chipset's shared ports ended up, as read back after
/// [`switch_intel_ports`] wrote them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortRouting {
    /// `USB3_PSSEN`: SuperSpeed terminations enabled under xHCI.
    pub superspeed: u32,
    /// `XUSB2PR`: USB 2.0 ports routed to xHCI.
    pub usb2: u32,
}

/// What [`Controller::init_pci`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciSetup {
    /// The Intel port routing, when the ports were switched.
    pub routing: Option<PortRouting>,
}

/// `PCI_VENDOR_ID_SONY`.
const SONY: u16 = 0x104d;

/// `usb_enable_intel_xhci_ports()` for the function behind `pci` (whose
/// identity is `key`; the caller has established an Intel EHCI companion):
/// enable the SuperSpeed terminations the OS may enable (`USB3PRM` into
/// `USB3_PSSEN`) before routing the USB 2.0 wires (`USB2PRM` into
/// `XUSB2PR`), "so that USB 3.0 devices connect at SuperSpeed". Returns
/// the read-back routing, or `None` for the Sony VAIO T-series (subsystem
/// `104d:90a8`), which "is not capable of switching ports". No routing
/// register has bits for 32 ports, so one reading all ones is a function
/// that left the bus: [`Error::Gone`], with nothing more written (Linux
/// does not check).
pub fn switch_intel_ports<C: PciConfig + ?Sized>(
    pci: &C,
    key: PciKey,
) -> Result<Option<PortRouting>> {
    use crate::regs::intel_ports::{
        USB_INTEL_USB2PRM, USB_INTEL_USB3_PSSEN, USB_INTEL_USB3PRM, USB_INTEL_XUSB2PR,
    };
    // linux: usb_enable_intel_xhci_ports(): the Sony VAIO exception.
    if key.subsystem == hw::PciId::new(SONY, 0x90a8) {
        return Ok(None);
    }
    let read = |off| match pci.read32(off) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    };
    let ss = read(USB_INTEL_USB3PRM)?;
    pci.write32(USB_INTEL_USB3_PSSEN, ss);
    let superspeed = read(USB_INTEL_USB3_PSSEN)?;
    let hs = read(USB_INTEL_USB2PRM)?;
    pci.write32(USB_INTEL_XUSB2PR, hs);
    let usb2 = read(USB_INTEL_XUSB2PR)?;
    Ok(Some(PortRouting { superspeed, usb2 }))
}

/// `usb_asmedia_modifyflowcontrol()`: two indirect writes through
/// configuration space (command `ASMT_WRITEREG_CMD` at `ASMT_FLOWCTL_ADDR`,
/// then `ASMT_FLOWCTL_DATA`), each started by the control register's
/// write bit after waiting for the previous one to finish
/// (`usb_asmedia_wait_write()`). A wait that runs out abandons the
/// sequence and is ignored, as in Linux; a control register reading all
/// ones is [`Error::Gone`].
async fn asmedia_modify_flowcontrol<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
    hal: &H,
    pci: &C,
    bound: Bound,
) -> Result<()> {
    use crate::regs::asmedia::{
        ASMT_CONTROL_REG, ASMT_CONTROL_WRITE_BIT, ASMT_DATA_WRITE0_REG, ASMT_DATA_WRITE1_REG,
        ASMT_FLOWCTL_ADDR, ASMT_FLOWCTL_DATA, ASMT_PSEUDO_DATA, ASMT_WRITEREG_CMD,
    };
    let regs = ConfigMmio::new(pci);
    let control: Reg<u8> = Reg::new(usize::from(ASMT_CONTROL_REG));
    let write_bit = Field::<u8>::bit(ASMT_CONTROL_WRITE_BIT.trailing_zeros());
    for (w0, w1) in [
        (ASMT_WRITEREG_CMD, ASMT_FLOWCTL_ADDR),
        (ASMT_FLOWCTL_DATA, ASMT_PSEUDO_DATA),
    ] {
        match wait::bit(
            hal,
            Wait::AsmediaWrite,
            &regs,
            control,
            write_bit,
            false,
            bound,
        )
        .await
        {
            Ok(_) => {}
            Err(e) => {
                let e = Error::from(e);
                if matches!(e, Error::Gone) {
                    return Err(e);
                }
                // linux: usb_asmedia_modifyflowcontrol() returns quietly
                // after usb_asmedia_wait_write()'s "check_write_ready
                // timeout" warning.
                hw::ignore(hal, Wait::AsmediaWrite, Err::<(), _>(e));
                return Ok(());
            }
        }
        pci.write32(ASMT_DATA_WRITE0_REG, w0);
        pci.write32(ASMT_DATA_WRITE1_REG, w1);
        pci.write8(ASMT_CONTROL_REG, ASMT_CONTROL_WRITE_BIT);
    }
    Ok(())
}

/// What an interrupt was (Linux `xhci_irq`'s classification of USBSTS).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// EINT was not set: not our interrupt (shared line).
    NotOurs,
    /// Events are pending (EINT and IMAN.IP acknowledged by
    /// [`IrqHandle::take_irq`]): drain the interrupter (or hand the value
    /// to the host's `on_irq`).
    Events,
    /// HCE or HSE is set: the controller has failed and must be halted and
    /// reset (Linux halts in `xhci_irq`).
    ControllerError,
    /// USBSTS read as all ones: the controller is gone.
    Gone,
}

impl Irq {
    /// Classify a USBSTS value.
    #[inline]
    #[must_use]
    pub const fn classify(sts: Usbsts) -> Self {
        if sts.0 == u32::MAX {
            Self::Gone
        } else if !sts.is_set(Usbsts::EINT) {
            Self::NotOurs
        } else if sts.is_set(Usbsts::HCE) || sts.is_set(Usbsts::HSE) {
            Self::ControllerError
        } else {
            Self::Events
        }
    }
}

/// The interrupt handler's handle (cohesion D5.2): USBSTS and interrupter
/// 0's IMAN over the caller's BAR handle, fixed at
/// [`Controller::irq_handle`]. `Clone`, plain data, no `hal`: an
/// interrupt handler reads and acknowledges with it and formats nothing.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    op: Window<M>,
    ir: Window<M>,
    ip_autoclear: bool,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge the interrupt (Linux `xhci_irq`): classify
    /// USBSTS; with events pending write EINT back (RW1C, "so we can
    /// receive interrupts from other MSI-X interrupters") and clear
    /// IMAN.IP unless the vector does (`xhci_clear_interrupt_pending`). A
    /// controller error is left for the control path to halt and reset.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let irq = Irq::classify(self.op.read(USBSTS));
        if irq == Irq::Events {
            self.op.write(USBSTS, Usbsts(0).with(Usbsts::EINT, 1));
            if self.ip_autoclear {
                // Flush EINT even on an auto-cleared vector.
                let status = self.op.read(USBSTS);
                if status.0 == u32::MAX {
                    return Irq::Gone;
                }
                if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
                    return Irq::ControllerError;
                }
            } else if !crate::xfer::clear_pending(&self.ir) {
                return Irq::Gone;
            }
        }
        irq
    }
}

/// The controller: its registers, what the capability registers said, and
/// the root hub port map. Constructed once by [`Controller::new`].
///
/// All methods take `&self`: registers are shared by nature, and every
/// mutable piece of driver state (rings, contexts) lives in a value the
/// caller owns separately. There is no cached lifecycle state: the
/// hardware's own (USBSTS `HCH`, `CNR`, `HCE`) is read when it matters.
#[derive(Debug)]
pub struct Controller<M> {
    mmio: M,
    caps: Capabilities,
    ports: PortMap,
    cfg: Config,
    detected: Detected,
}

/// What the controller reveals about itself at attach, beyond the caller's
/// [`Config`]: the configuration stays as given, and this is the
/// observation (cohesion D8.3a).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Flags implied by the capability registers: `SPURIOUS_SUCCESS` on
    /// hosts above 0.96 (Linux `xhci_gen_setup()`: they emit a spurious
    /// Success after a short transfer).
    pub quirks: Quirks,
}

impl Detected {
    /// From the capability registers.
    #[must_use]
    pub const fn from_capabilities(caps: &Capabilities) -> Self {
        Self {
            quirks: if caps.hci_version > 0x96 {
                Quirks::SPURIOUS_SUCCESS
            } else {
                Quirks::NONE
            },
        }
    }
}

impl<M: Mmio> Controller<M> {
    /// Attach to a controller: read the capability registers and extended
    /// capabilities (Linux `xhci_gen_setup` and `xhci_setup_port_arrays`),
    /// changing nothing. Fails with `Gone` if the registers read as all
    /// ones. CAPLENGTH and HCIVERSION are read with one 32-bit access, as
    /// Linux does; some controllers (QEMU's among them) ignore narrower
    /// capability reads. What the registers reveal beyond `cfg` (the
    /// version-derived flags of `xhci_gen_setup`) is kept apart in
    /// [`Controller::detected`]; [`Controller::quirks`] is both, the set
    /// to build rings with.
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        let caps = Capabilities::read(&mmio).ok_or(Error::Gone)?;
        let detected = Detected::from_capabilities(&caps);
        let ports = PortMap::read(&mmio, &caps, cfg.quirks.contains(Quirks::ZHAOXIN_HOST));
        // The extended capability iterator is intentionally infallible.
        // Reject a partial map if the function left during its walk.
        if mmio.read(crate::regs::HC_CAPBASE).0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(Self {
            mmio,
            caps,
            ports,
            cfg,
            detected,
        })
    }

    /// What attach found beyond the configuration.
    #[inline]
    #[must_use]
    pub const fn detected(&self) -> Detected {
        self.detected
    }

    /// The configuration, as the caller gave it.
    #[inline]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The wait bounds in use.
    #[inline]
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// Parsed capability registers.
    #[inline]
    #[must_use]
    pub const fn capabilities(&self) -> &Capabilities {
        &self.caps
    }
    /// Root hub port protocols.
    #[inline]
    #[must_use]
    pub const fn port_map(&self) -> &PortMap {
        &self.ports
    }
    /// Quirks in effect: the configured ones and the detected ones (what
    /// rings are built with).
    #[inline]
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks.with(self.detected.quirks)
    }
    /// The BAR.
    #[inline]
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.mmio
    }
    /// HCIVERSION.
    #[inline]
    #[must_use]
    pub const fn hci_version(&self) -> u16 {
        self.caps.hci_version
    }
    /// Context size for this controller.
    #[inline]
    #[must_use]
    pub fn context_size(&self) -> ContextSize {
        self.caps.context_size()
    }
    /// 64-bit addressing, with `NO_64BIT_SUPPORT` applied (Linux clears
    /// `HCC_64BIT_ADDR` from the cached params).
    #[inline]
    #[must_use]
    pub fn ac64(&self) -> bool {
        self.caps.ac64() && !self.cfg.quirks.contains(Quirks::NO_64BIT_SUPPORT)
    }
    /// Page size in bytes from PAGESIZE (Linux `xhci_hcd_page_size`): 4 KiB
    /// if the register is not a single power of two.
    #[must_use]
    pub fn page_size(&self) -> u32 {
        let ps = self.op().read(PAGESIZE) & PAGESIZE_MASK;
        if ps.is_power_of_two() {
            ps << 12
        } else {
            1 << 12
        }
    }

    /// Operational register window.
    #[inline(always)]
    #[must_use]
    pub fn op(&self) -> Window<&M> {
        Window::new(&self.mmio, self.caps.op_base())
    }
    /// Runtime register window.
    #[inline(always)]
    #[must_use]
    pub fn rt(&self) -> Window<&M> {
        Window::new(&self.mmio, self.caps.rt_base())
    }
    /// Sample MFINDEX and the Isochronous Scheduling Threshold.
    /// Call with the controller running and runtime registers accessible.
    pub fn isoch_window(&self) -> Result<crate::wire::IsochWindow> {
        let mfindex = self.rt().read(crate::regs::MFINDEX);
        if mfindex == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(crate::wire::IsochWindow::new(
            mfindex as u16,
            self.caps.hcsparams2.0,
        ))
    }
    /// The doorbell array, borrowing the BAR.
    #[inline(always)]
    #[must_use]
    pub fn doorbells(&self) -> Doorbells<&M> {
        Doorbells::new(&self.mmio, self.caps.db_base())
    }
    /// The doorbell array over a separately owned BAR handle (for a data
    /// path that must not borrow the controller).
    #[inline]
    #[must_use]
    pub fn doorbells_on<M2: Mmio>(&self, mmio: M2) -> Doorbells<M2> {
        Doorbells::new(mmio, self.caps.db_base())
    }
    /// Interrupter `n`'s register set over a separately owned BAR handle.
    #[inline]
    #[must_use]
    pub fn interrupter_window<M2: Mmio>(&self, mmio: M2, n: u16) -> Window<M2> {
        Window::new(mmio, self.caps.rt_base() + interrupter_regs_offset(n))
    }
    /// Slot Type for Enable Slot on a device attached to root port `port_id`
    /// (`PortMap::slot_type`).
    #[inline]
    #[must_use]
    pub fn slot_type(&self, port_id: u8) -> u8 {
        self.ports.slot_type(port_id)
    }

    /// Root hub port `port_id` (1-based).
    #[inline]
    #[must_use]
    pub fn port(&self, port_id: u8) -> Port<'_, M> {
        Port {
            ctrl: self,
            regs: Window::new(&self.mmio, self.caps.op_base() + port_regs_offset(port_id)),
            id: port_id,
        }
    }

    /// USBSTS.
    #[inline]
    #[must_use]
    pub fn usbsts(&self) -> Usbsts {
        self.op().read(USBSTS)
    }

    pub(crate) fn checked_status(&self) -> Result<Usbsts> {
        let status = self.usbsts();
        if status.0 == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(status)
        }
    }

    // linux: xhci_handshake()'s -ENODEV marks the host dying. All ones
    // also includes HCH, so report Gone before interpreting status bits.
    pub(crate) fn check_running(&self) -> Result<()> {
        let sts = self.checked_status()?;
        if sts.is_set(Usbsts::HCH) {
            return Err(Error::Invalid(Invalid::Halted));
        }
        if sts.is_set(Usbsts::HSE) || sts.is_set(Usbsts::HCE) {
            return Err(Error::Device(Fault::ControllerError));
        }
        Ok(())
    }

    /// USBCMD.
    #[inline]
    #[must_use]
    pub fn usbcmd(&self) -> Usbcmd {
        self.op().read(USBCMD)
    }

    /// 64-bit operational register write honouring `WRITE_64_HI_LO`.
    #[inline]
    pub(crate) fn write64(&self, offset: usize, v: u64) {
        if self.cfg.quirks.contains(Quirks::WRITE_64_HI_LO) {
            self.op().write32(offset + 4, (v >> 32) as u32);
            self.op().write32(offset, v as u32);
        } else {
            self.op().write64(offset, v);
        }
    }

    /// Poll operational register `reg` until `bit` reads `want` within
    /// `bound`; an all-ones read is `Gone` (Linux `xhci_handshake`).
    pub(crate) async fn handshake<H: Sleep + Diag + ?Sized, T: Access + Register>(
        &self,
        hal: &H,
        what: Wait,
        reg: Reg<T>,
        bit: Field<T::Raw>,
        want: bool,
        bound: Bound,
    ) -> Result<T>
    where
        T::Raw: Into<u64>,
    {
        Ok(wait::bit(hal, what, &self.op(), reg, bit, want, bound).await?)
    }

    // ------------------------------------------------------------------
    // Bring-up.
    // ------------------------------------------------------------------

    /// Take the controller from the BIOS (spec 4.22.1; Linux
    /// `quirk_usb_handoff_xhci` in `pci-quirks.c`).
    ///
    /// If a USB Legacy Support capability exists and HC BIOS Owned is set,
    /// set HC OS Owned and wait up to `bios_handoff` for the BIOS to clear
    /// its bit; on timeout clear it ourselves. Then disable every SMI
    /// source in USBLEGCTLSTS and clear its RW1C event bits. `force`
    /// reproduces Linux's TI TUSB73x0 / Renesas uPD720201 path, which
    /// writes OS Owned and clears BIOS Owned first because auto handoff
    /// never worked on those parts. Finally wait for CNR to clear and halt
    /// the controller (Linux does this in the same quirk, before the driver
    /// proper runs).
    pub async fn bios_handoff<H: Hal + ?Sized>(&self, hal: &H, force: bool) -> Result<Handoff> {
        // The first register write of bring-up: order the caller's ring and
        // context preparation before it, as Linux's `writel()` does, so no
        // later write can be reordered ahead of memory prepared before
        // bring-up began.
        hal.fence(Fence::DmaWrite);
        let mut outcome = Handoff::NoLegacyCap;
        if let Some(off) = self.ports.legacy_offset {
            let mut legsup = Usblegsup(self.mmio.read32(off));
            if legsup.0 == u32::MAX {
                return Err(Error::Gone);
            }
            if force {
                legsup = legsup
                    .with(Usblegsup::HC_OS_OWNED, 1)
                    .without(Usblegsup::HC_BIOS_OWNED);
                self.mmio.write32(off, legsup.0);
            }
            outcome = Handoff::Released;
            if legsup.is_set(Usblegsup::HC_BIOS_OWNED) {
                self.mmio
                    .write32(off, legsup.with(Usblegsup::HC_OS_OWNED, 1).0);
                let released = wait::bit(
                    hal,
                    Wait::BiosHandoff,
                    &self.mmio,
                    Reg::<Usblegsup>::new(off),
                    Usblegsup::HC_BIOS_OWNED,
                    false,
                    self.cfg.timeouts.bios_handoff,
                )
                .await;
                if matches!(released, Err(wait::Waited::Gone { .. })) {
                    return Err(Error::Gone);
                }
                if released.is_err() {
                    log!(hal, Warn, "BIOS handoff failed (BIOS bug?) {:#x}", legsup.0);
                    self.mmio
                        .write32(off, legsup.without(Usblegsup::HC_BIOS_OWNED).0);
                    outcome = Handoff::Forced;
                }
            }
            let ctl = Reg::<u32>::new(off + USBLEGCTLSTS_OFFSET);
            let v = self.mmio.read(ctl);
            if v == u32::MAX {
                return Err(Error::Gone);
            }
            self.mmio.write(
                ctl,
                (v & USBLEGCTLSTS_DISABLE_SMI) | USBLEGCTLSTS_SMI_EVENTS,
            );
        }
        // Wait for CNR before any operational write; a stuck controller is
        // reported and bring-up proceeds anyway, as in Linux.
        // linux: quirk_usb_handoff_xhci() warns "xHCI HW not ready after 5 sec
        // (HC bug?)" and carries on.
        match self
            .handshake(
                hal,
                Wait::ControllerReady,
                USBSTS,
                Usbsts::CNR,
                false,
                self.cfg.timeouts.handoff_ready,
            )
            .await
        {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::ControllerReady, r),
        }
        // Halt and disable interrupts; the handoff quirk tolerates failure.
        self.quiesce()?;
        // linux: quirk_usb_handoff_xhci() warns "xHCI HW did not halt within
        // %d usec" and carries on.
        match self
            .handshake(
                hal,
                Wait::Halted,
                USBSTS,
                Usbsts::HCH,
                true,
                self.cfg.timeouts.halt,
            )
            .await
        {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hal, Wait::Halted, r),
        }
        Ok(outcome)
    }

    /// Clear Run/Stop and the interrupt enables (Linux `xhci_quiesce`).
    #[inline]
    fn quiesce(&self) -> Result<()> {
        let command = self.controls()?;
        self.op()
            .write(USBCMD, Usbcmd(command.0 & !(Usbcmd::IRQS | 1)));
        Ok(())
    }

    /// Clear Run/Stop and the interrupt enables, then wait for HCHalted
    /// (Linux `xhci_quiesce` + `xhci_halt`).
    pub async fn halt<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        // Power may just have been restored. Keep operational writes
        // out of CNR, including when recovering a cancelled HCRST.
        self.wait_ready(hal).await?;
        self.halt_ready(hal).await
    }

    async fn halt_ready<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        // linux: xhci_halt() writes USBCMD with `writel()`, which orders
        // every earlier memory write (rings prepared before a re-init).
        hal.fence(Fence::DmaWrite);
        self.quiesce()?;
        self.handshake(
            hal,
            Wait::Halted,
            USBSTS,
            Usbsts::HCH,
            true,
            self.cfg.timeouts.halt,
        )
        .await
        .map(drop)
    }

    /// Set Run/Stop and wait for HCHalted to clear (Linux `xhci_start`).
    pub async fn start<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        self.operational()?;
        self.op()
            .write(USBCMD, self.controls()?.with(Usbcmd::RS, 1));
        self.handshake(
            hal,
            Wait::Running,
            USBSTS,
            Usbsts::HCH,
            false,
            self.cfg.timeouts.halt,
        )
        .await
        .map(drop)
    }

    /// Reset a halted controller (Linux `xhci_reset`), including the
    /// required delay on Intel hosts before accessing registers. A
    /// pending start also returns [`Invalid::NotHalted`]. Use
    /// [`Self::begin_reset`] and [`HostReset::finish`] when this operation
    /// can be cancelled.
    pub async fn reset<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        self.begin_reset(hal)?.finish(hal).await
    }

    /// The chipset work Linux does in the xHC's PCI configuration space,
    /// applied to `pci` (this controller's function). Call it after every
    /// [`reset`](Self::reset), before [`run`](Self::run): at probe and again
    /// after a reset for recovery or resume.
    ///
    /// * Intel hosts with an Intel EHCI companion
    ///   ([`Config::intel_ehci_companion`]) have their shared ports routed
    ///   to xHCI ([`switch_intel_ports`]; Linux does it in
    ///   `quirk_usb_handoff_xhci()` and again in `xhci_pci_resume()`).
    /// * `ASMEDIA_MODIFY_FLOWCONTROL` hosts get the flow-control register
    ///   write (`usb_asmedia_modifyflowcontrol()`, which Linux runs from
    ///   `xhci_reset()` and `xhci_resume()`). A write bit that never clears
    ///   is ignored, as Linux does; a configuration space reading all ones
    ///   is [`Error::Gone`].
    pub async fn init_pci<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &self,
        hal: &H,
        pci: &C,
    ) -> Result<PciSetup> {
        let key = PciKey::read_from(pci);
        if key.id.vendor == u16::MAX {
            return Err(Error::Gone);
        }
        let routing =
            if key.id.vendor == crate::quirks::vendor::INTEL && self.cfg.intel_ehci_companion {
                switch_intel_ports(pci, key)?
            } else {
                None
            };
        if self.cfg.quirks.contains(Quirks::ASMEDIA_MODIFY_FLOWCONTROL) {
            asmedia_modify_flowcontrol(hal, pci, self.cfg.timeouts.asmedia_write).await?;
        }
        Ok(PciSetup { routing })
    }

    /// The `ZERO_64B_REGS` workaround (Linux `xhci_zero_64b_regs`): with the
    /// controller halted, zero DCBAAP, CRCR and every interrupter's ERSTBA
    /// and ERDP whose upper dword is non-zero, then wait for the Host System
    /// Error this provokes (cleared by the following reset). Linux applies
    /// it only when the device sits behind a translating IOMMU; the caller
    /// decides that.
    pub async fn zero_64b_regs<H: Hal + ?Sized>(&self, hal: &H) {
        let op = self.op();
        op.write(USBCMD, self.usbcmd().without(Usbcmd::HSEE));
        op.write(USBSTS, Usbsts(0).with(Usbsts::HSE, 1));
        if op.read(DCBAAP) >> 32 != 0 {
            self.write64(DCBAAP.offset, 0);
        }
        if op.read64(CRCR.offset) >> 32 != 0 {
            self.write64(CRCR.offset, 0);
        }
        let rt = self.rt();
        for n in 0..self.caps.max_interrupters() {
            let base = interrupter_regs_offset(n);
            if rt.read64(base + InterrupterRegs::ERSTBA.offset) >> 32 != 0 {
                rt.write64(base + InterrupterRegs::ERSTBA.offset, 0);
            }
            if rt.read64(base + InterrupterRegs::ERDP.offset) >> 32 != 0 {
                rt.write64(base + InterrupterRegs::ERDP.offset, 0);
            }
        }
        let seen = self
            .handshake(
                hal,
                Wait::HostSystemError,
                USBSTS,
                Usbsts::HSE,
                true,
                self.cfg.timeouts.halt,
            )
            .await;
        if seen.is_ok() {
            log!(
                hal,
                Info,
                "fault detected after zeroing 64-bit registers (expected)"
            );
        }
    }

    /// After a completed reset. For state, range and readback checks
    /// use [`Self::program_checked`].
    ///
    /// Program the operational registers from the caller's memory (Linux
    /// `xhci_init`): CONFIG.MaxSlotsEn, CRCR (dequeue | RCS), DCBAAP, and
    /// DNCTRL Function Wake. Interrupter 0 is programmed by
    /// [`Interrupter::program`](crate::xfer::Interrupter::program).
    ///
    /// This hands the DCBAA (and the scratchpad array it points at) and the
    /// command ring to the controller, so it issues [`Fence::DmaWrite`]
    /// first: their zeroed contents and Link TRBs must be visible before
    /// the pointers are (Linux gets this from `writel()`'s barrier).
    pub fn program<B: Barrier + ?Sized, D: DmaBuffer>(
        &self,
        hal: &B,
        dcbaa: &Dcbaa<D>,
        commands: &CommandRing<D>,
    ) {
        hal.fence(Fence::DmaWrite);
        let op = self.op();
        let slots = u32::from(self.caps.max_slots());
        op.modify(CONFIG, |v| v.with(ConfigReg::MAX_SLOTS_EN, slots));
        let crcr = op.read64(CRCR.offset) & !Crcr::PTR_MASK & !1;
        self.write64(CRCR.offset, crcr | commands.crcr_value());
        self.write64(DCBAAP.offset, dcbaa.bus_addr().0);
        op.modify(DNCTRL, |v| (v & !DNCTRL_MASK) | DNCTRL_FWAKE);
    }

    /// Enable interrupts and start (Linux `xhci_run` + `xhci_run_finished`):
    /// IMOD, USBCMD.INTE, interrupter 0 enable, Run/Stop, wait running,
    /// and on NEC hosts ring the command doorbell once. `imod_ns` is the
    /// moderation interval (Linux PCI uses 40 000 ns).
    pub async fn run<H: Hal + ?Sized, M2: Mmio, D: DmaBuffer>(
        &self,
        hal: &H,
        intr0: &crate::xfer::Interrupter<M2, D>,
        imod_ns: u32,
    ) -> Result<()> {
        self.operational()?;
        let command = self.controls()?;
        intr0.set_moderation(imod_ns);
        self.op().write(USBCMD, command.with(Usbcmd::INTE, 1));
        intr0.set_enabled(true)?;
        if let Err(e) = self.start(hal).await {
            // linux: xhci_run_finished() halts and returns the start error.
            let r = self.halt(hal).await;
            hw::ignore(hal, Wait::Halted, r);
            return Err(e);
        }
        if self.cfg.quirks.contains(Quirks::NEC_HOST) {
            self.doorbells().ring_command(hal);
        }
        Ok(())
    }

    /// Stop the controller (Linux `xhci_stop`/`xhci_shutdown`): halt, and
    /// reset too if the firmware expects defaults (`RESET_TO_DEFAULT`) or
    /// the caller asks (`reset`). Interrupter 0 is disabled first.
    pub async fn stop<H: Hal + ?Sized, M2: Mmio, D: DmaBuffer>(
        &self,
        hal: &H,
        intr0: &crate::xfer::Interrupter<M2, D>,
        reset: bool,
    ) -> Result<()> {
        self.wait_ready(hal).await?;
        let mask = intr0.set_enabled(false);
        if matches!(mask, Err(Error::Gone)) {
            return mask;
        }
        // Stop DMA even if the controller ignored the interrupt mask.
        self.halt_ready(hal).await?;
        if reset || self.cfg.quirks.contains(Quirks::RESET_TO_DEFAULT) {
            self.reset(hal).await?;
        }
        mask
    }

    /// Peek at the interrupt cause without acknowledging anything: what
    /// [`IrqHandle::take_irq`] would report.
    #[inline]
    pub fn irq_status(&self) -> Irq {
        Irq::classify(self.usbsts())
    }

    /// The interrupt-context handle (cohesion D5.2) over a separately owned
    /// BAR handle `mmio`, for interrupter 0. `ip_autoclear`: the vector is
    /// MSI/MSI-X, which clears IMAN.IP by itself (Linux `ir->ip_autoclear`).
    #[must_use]
    pub fn irq_handle<M2: Mmio + Clone>(&self, mmio: M2, ip_autoclear: bool) -> IrqHandle<M2> {
        IrqHandle {
            op: Window::new(mmio.clone(), self.caps.op_base()),
            ir: Window::new(mmio, self.caps.rt_base() + interrupter_regs_offset(0)),
            ip_autoclear,
        }
    }

    // ------------------------------------------------------------------
    // Commands.
    // ------------------------------------------------------------------

    /// Issue `cmd` and wait for its Command Completion Event (Linux
    /// `queue_command` + `xhci_ring_cmd_db` + `wait_for_completion`).
    ///
    /// `cx.events` is polled for forwarded completions; completions for
    /// other commands are consumed and matched in ring order. On timeout
    /// the ring is aborted ([`Controller::abort_command_ring`]) and
    /// `Error::Device(Fault::CommandAborted)` is returned. A completion with a non-success
    /// code is `Error::Device(Fault::Command(code))`. A halted controller cannot run the
    /// ring: `Error::Invalid(Invalid::Halted)` (Linux `xhci_queue_command` refuses too).
    pub async fn command<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        cmd: Command,
    ) -> Result<CommandCompletionEvent> {
        self.check_running()?;
        let hal = cx.hal;
        let token = cx.ring.submit(hal, cmd)?;
        self.doorbells().ring_command(hal);

        let outcome = wait::until(hal, Wait::Command, self.cfg.timeouts.command, || {
            while let Some(ev) = (cx.events)() {
                match cx.ring.complete(&ev) {
                    Ok(Some(t)) if t == token => return Some(Ok(ev)),
                    Ok(_) => {}
                    Err(e) => return Some(Err(e)),
                }
            }
            None
        })
        .await;
        match outcome {
            Ok(Ok(ev)) => {
                if ev.code.is_success() {
                    Ok(ev)
                } else {
                    Err(Error::Device(Fault::Command(ev.code)))
                }
            }
            Ok(Err(e)) => Err(e),
            Err(_) => {
                log!(hal, Warn, "command timeout, USBSTS={:#x}", self.usbsts().0);
                self.abort_command_ring(cx, token).await?;
                Err(Error::Device(Fault::CommandAborted))
            }
        }
    }

    /// Abort the command ring after `token` timed out (Linux
    /// `xhci_handle_command_timeout` + `xhci_abort_cmd_ring` +
    /// `xhci_handle_stopped_cmd_ring`).
    ///
    /// If CRCR.CRR is set, write CRCR with CA and the pointer of the command
    /// after the stuck one (some hosts need a valid 64-bit pointer with the
    /// abort), wait for CRR to clear, then for the Command Ring Stopped
    /// event. The stuck command, if the controller never consumed it, is
    /// turned into a No Op so the ring can be restarted by the next
    /// doorbell. If CRR never clears, the controller is halted and
    /// `CommandRingStuck` returned (Linux: "host died").
    pub async fn abort_command_ring<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        token: CommandToken,
    ) -> Result<()> {
        let hal = cx.hal;
        let crcr = self.op().read64(CRCR.offset);
        if crcr == u64::MAX {
            return Err(Error::Gone);
        }
        if Crcr(crcr).is_set(Crcr::CRR) {
            let next = cx.ring.abort_pointer();
            self.write64(CRCR.offset, next.0 | Crcr(0).with(Crcr::CA, 1).0);
            let stopped = self
                .handshake(
                    hal,
                    Wait::CommandAbort,
                    CRCR_LO,
                    CrcrLo::CRR,
                    false,
                    self.cfg.timeouts.abort,
                )
                .await;
            if stopped.is_err() {
                log!(hal, Error, "abort failed to stop command ring");
                // linux: xhci_abort_cmd_ring() calls xhci_halt() and reports
                // the host dead whatever the halt returned.
                let r = self.halt(hal).await;
                hw::ignore(hal, Wait::Halted, r);
                return Err(Error::Device(Fault::CommandRingStuck));
            }
            // Some hosts clear CRR but never send the stop event; bounded wait.
            // linux: xhci_abort_cmd_ring() waits for the stop event and only
            // warns "No stop event for abort, ring start fail?".
            let got_stop = wait::until(
                hal,
                Wait::CommandRingStopped,
                self.cfg.timeouts.abort_event,
                || {
                    while let Some(ev) = (cx.events)() {
                        if let Ok(None) = cx.ring.complete(&ev) {
                            return Some(());
                        }
                    }
                    None
                },
            )
            .await;
            hw::ignore(hal, Wait::CommandRingStopped, got_stop);
        } else {
            log!(hal, Debug, "command timeout on stopped ring");
        }
        cx.ring.cancel(hal, token);
        Ok(())
    }

    /// Enable Slot (6.4.3.2; Linux `xhci_alloc_dev`). `slot_type` is the
    /// port's protocol Slot Type, 0 for USB. Returns the Slot ID.
    pub async fn enable_slot<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_type: u8,
    ) -> Result<u8> {
        let ev = self.command(cx, Command::EnableSlot { slot_type }).await?;
        if ev.slot_id == 0 {
            return Err(Error::Device(Fault::Protocol));
        }
        Ok(ev.slot_id)
    }

    /// Disable Slot (6.4.3.3; Linux `xhci_disable_slot`).
    pub async fn disable_slot<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
    ) -> Result<()> {
        self.command(cx, Command::DisableSlot { slot_id })
            .await
            .map(drop)
    }

    /// Address Device (6.4.3.4; Linux `xhci_setup_device`). `bsr` blocks the
    /// SET_ADDRESS request (Linux `SETUP_CONTEXT_ONLY`, used before reading
    /// the first 8 descriptor bytes on the "new scheme"). The input context
    /// must have been filled with
    /// [`InputContext::prepare_address`](crate::mem::InputContext::prepare_address)
    /// for a fresh slot, or refreshed with
    /// [`InputContext::prepare_address_update`](crate::mem::InputContext::prepare_address_update)
    /// when EP0 has already carried transfers (the controller takes EP0's
    /// TR Dequeue Pointer from the input context every time; a stale one
    /// makes later Transfer Events point at TRBs the ring does not expect).
    /// After success the USB 2.0 SetAddress recovery interval (2 ms, USB
    /// 2.0 9.2.6.3) is observed when `bsr` is false.
    pub async fn address_device<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        input_context: BusAddr,
        bsr: bool,
    ) -> Result<()> {
        self.command(
            cx,
            Command::AddressDevice {
                input_context: input_context.0,
                slot_id,
                bsr,
            },
        )
        .await?;
        if !bsr {
            wait::delay(cx.hal, self.cfg.timeouts.set_address_recovery).await;
        }
        Ok(())
    }

    /// Configure Endpoint (6.4.3.5; Linux `xhci_configure_endpoint`).
    pub async fn configure_endpoint<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        input_context: BusAddr,
        deconfigure: bool,
    ) -> Result<()> {
        self.command(
            cx,
            Command::ConfigureEndpoint {
                input_context: input_context.0,
                slot_id,
                deconfigure,
            },
        )
        .await
        .map(drop)
    }

    /// Evaluate Context (6.4.3.6; Linux `xhci_configure_endpoint` with
    /// `ctx_change`), used for the EP0 max packet fix-up.
    pub async fn evaluate_context<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        input_context: BusAddr,
    ) -> Result<()> {
        self.command(
            cx,
            Command::EvaluateContext {
                input_context: input_context.0,
                slot_id,
            },
        )
        .await
        .map(drop)
    }

    /// Reset Endpoint (6.4.3.7; Linux `xhci_queue_reset_ep`). A "soft"
    /// reset (`transfer_state_preserve`) keeps the data toggle. Linux
    /// ignores this command's completion code ("will only fail if the
    /// endpoint wasn't halted, but we don't care"); so does this.
    pub async fn reset_endpoint<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        ep_id: u8,
        transfer_state_preserve: bool,
    ) -> Result<()> {
        match self
            .command(
                cx,
                Command::ResetEndpoint {
                    slot_id,
                    ep_id,
                    transfer_state_preserve,
                },
            )
            .await
        {
            Ok(_) | Err(Error::Device(Fault::Command(_))) => Ok(()),
            Err(e) => Err(e),
        }
    }

    /// Stop Endpoint (6.4.3.8; Linux `xhci_queue_stop_endpoint`). A Context
    /// State Error means the endpoint was not running (already stopped or
    /// halted); Linux retries or resets depending on the output context,
    /// here it is returned as `Error::Device(Fault::Command(ContextStateError))` for the
    /// caller to inspect the endpoint context.
    pub async fn stop_endpoint<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        ep_id: u8,
        suspend: bool,
    ) -> Result<()> {
        self.command(
            cx,
            Command::StopEndpoint {
                slot_id,
                ep_id,
                suspend,
            },
        )
        .await
        .map(drop)
    }

    /// Set TR Dequeue Pointer (6.4.3.9; Linux `xhci_move_deq_to_next_td`)
    /// on a stopped or halted-then-reset endpoint, stream 0.
    pub async fn set_tr_dequeue<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
        ep_id: u8,
        pointer: BusAddr,
        dcs: bool,
    ) -> Result<()> {
        self.command(
            cx,
            Command::SetTrDequeuePointer {
                slot_id,
                ep_id,
                stream_id: 0,
                pointer: pointer.0,
                dcs,
                sct: 0,
            },
        )
        .await
        .map(drop)
    }

    /// Reset Device (6.4.3.10; Linux `xhci_discover_or_reset_device`). On
    /// Etron hosts Linux disables and re-enables the slot instead, which
    /// changes the Slot ID; that path is the caller's to take with
    /// [`Controller::disable_slot`] and [`Controller::enable_slot`]
    /// (check [`Quirks::ETRON_HOST`]).
    pub async fn reset_device<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
        slot_id: u8,
    ) -> Result<()> {
        self.command(cx, Command::ResetDevice { slot_id })
            .await
            .map(drop)
    }

    /// No Op Command (6.4.3.1), for exercising the ring.
    pub async fn noop<
        H: Hal + ?Sized,
        D: DmaBuffer,
        F: FnMut() -> Option<CommandCompletionEvent>,
    >(
        &self,
        cx: &mut CommandContext<'_, H, D, F>,
    ) -> Result<()> {
        self.command(cx, Command::NoOp).await.map(drop)
    }

    // ------------------------------------------------------------------
    // Transfers driven from the control path.
    // ------------------------------------------------------------------

    /// Run one control transfer on `ep0` and wait for it (the enumeration
    /// helper a USB core would otherwise write itself). `events` yields the
    /// Transfer Events the interrupt handler forwarded for this endpoint.
    /// On timeout the TD is left in flight for the caller to cancel with
    /// Stop Endpoint and [`TransferRing::cancel`].
    pub async fn control_transfer<H: Hal + ?Sized, D: DmaBuffer, const N: usize>(
        &self,
        hal: &H,
        slot_id: u8,
        ep0: &mut TransferRing<D, N>,
        req: &ControlRequest,
        superspeed: bool,
        events: &mut impl FnMut() -> Option<TransferEvent>,
    ) -> Result<TdDone> {
        ep0.queue_control(hal, req, superspeed)?;
        self.doorbells().ring(hal, slot_id, 1, 0);
        let token = req.token;
        wait::until(
            hal,
            Wait::ControlTransfer,
            self.cfg.timeouts.control_transfer,
            || {
                while let Some(ev) = events() {
                    match ep0.complete(&ev) {
                        Completion::Done(d) if d.token == token => return Some(Ok(d)),
                        Completion::Unmatched => {
                            return Some(Err(Fault::UnmatchedEvent {
                                trb_pointer: ev.trb_pointer,
                            }
                            .into()));
                        }
                        _ => {}
                    }
                }
                None
            },
        )
        .await?
    }

    /// Everything a new device on root port `port_id` needs in its slot
    /// context and EP0 context (Linux `xhci_setup_addressable_virt_dev`):
    /// speed from PORTSC, route string 0, the port's number, and EP0's max
    /// packet by speed with the given ring start.
    #[must_use]
    pub fn new_device_contexts(
        &self,
        port_id: u8,
        portsc: Portsc,
        ep0_dequeue: (BusAddr, bool),
    ) -> (
        crate::wire::SlotContext,
        crate::wire::EndpointContext,
        Speed,
    ) {
        let speed = self.ports.port_speed(port_id, portsc);
        let slot = crate::wire::SlotContext::for_new_device(0, speed, port_id, None);
        let ep0 = crate::wire::EndpointContext::for_ep0(
            speed.ep0_max_packet(),
            ep0_dequeue.0.0,
            ep0_dequeue.1,
        );
        (slot, ep0, speed)
    }
}

/// What every command needs: the clock, the ring, and the mailbox of
/// forwarded Command Completion Events. Built per call site; borrows end
/// when the command returns.
///
/// ```ignore
/// let mut cx = CommandContext { hal: &hal, ring: &mut cmd_ring, events: &mut || mailbox.pop() };
/// let slot = ctrl.enable_slot(&mut cx, 0).await?;
/// ```
pub struct CommandContext<'a, H: ?Sized, D, F> {
    /// The caller's environment (clock, sleep, fences).
    pub hal: &'a H,
    /// The command ring.
    pub ring: &'a mut CommandRing<D>,
    /// Source of Command Completion Events forwarded by the interrupt
    /// handler, in the order they arrived.
    pub events: &'a mut F,
}

// ----------------------------------------------------------------------
// Command ring.
// ----------------------------------------------------------------------

/// Identifies a submitted command: the slot it occupies and its bus
/// address (what the Command Completion Event points at).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandToken {
    /// Ring slot index.
    pub index: u32,
    /// Bus address of the command TRB.
    pub addr: BusAddr,
}

/// The command ring (spec 4.6; Linux `xhci->cmd_ring`): a [`TrbRing`] plus
/// the in-order bookkeeping of outstanding commands.
///
/// Owned by the control path. The interrupt handler forwards Command
/// Completion Events as values; [`CommandRing::complete`] matches them
/// against the dequeue slot like Linux `handle_cmd_completion` does.
#[derive(Debug)]
pub struct CommandRing<D> {
    ring: TrbRing<D>,
    outstanding: u32,
    stopped: bool,
}

impl<D: DmaBuffer> CommandRing<D> {
    /// Give the ring memory back (after the controller is halted).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
    /// Build over `buf` (64-byte aligned, whole segments of
    /// `trbs_per_segment` TRBs). One 256-TRB segment is what Linux uses.
    pub fn new(buf: D, trbs_per_segment: u32, quirks: Quirks) -> Result<Self> {
        Ok(Self {
            ring: TrbRing::new(buf, trbs_per_segment, quirks.chain_links())?,
            outstanding: 0,
            stopped: false,
        })
    }

    /// The value for CRCR: dequeue pointer | RCS (Linux `xhci_set_cmd_ring_deq`).
    #[inline]
    #[must_use]
    pub fn crcr_value(&self) -> u64 {
        (self.ring.dequeue_addr().0 & Crcr::PTR_MASK) | u64::from(self.ring.cycle())
    }
    /// The underlying ring.
    #[inline]
    #[must_use]
    pub fn ring(&self) -> &TrbRing<D> {
        &self.ring
    }
    /// Commands submitted and not yet completed.
    #[inline]
    #[must_use]
    pub const fn outstanding(&self) -> u32 {
        self.outstanding
    }
    /// Has the controller reported Command Ring Stopped since the last
    /// doorbell?
    #[inline]
    #[must_use]
    pub const fn is_stopped(&self) -> bool {
        self.stopped
    }

    /// Write a command TRB at the enqueue slot (fenced, controller-owned).
    /// The caller rings doorbell 0 ([`Doorbells::ring_command`]). Linux
    /// reserves one TRB for an unfailable command (`cmd_ring_reserved_trbs`);
    /// the ring's own one-slot reserve plays that role here.
    #[inline]
    pub fn submit<H: Barrier + ?Sized>(&mut self, hal: &H, cmd: Command) -> Result<CommandToken> {
        let index = self.ring.push(hal, cmd.encode(false))?;
        self.outstanding += 1;
        self.stopped = false;
        Ok(CommandToken {
            index,
            addr: self.ring.addr_of(index),
        })
    }

    /// Consume a Command Completion Event. `Ok(None)` for a Command Ring
    /// Stopped event (the ring is now idle); `Ok(Some(token))` for the
    /// command at the dequeue slot; `CommandMismatch` if the event points
    /// elsewhere (Linux "ERROR mismatched command completion event").
    #[inline]
    pub fn complete(&mut self, ev: &CommandCompletionEvent) -> Result<Option<CommandToken>> {
        if ev.code == CompletionCode::CommandRingStopped {
            self.stopped = true;
            return Ok(None);
        }
        let index = self.ring.index().dequeue();
        let addr = self.ring.addr_of(index);
        if self.outstanding == 0 || (ev.trb_pointer & !0xf) != addr.0 {
            return Err(Error::Device(Fault::CommandMismatch));
        }
        let _ = self.ring.retire_through(index);
        self.outstanding -= 1;
        Ok(Some(CommandToken { index, addr }))
    }

    /// The pointer to write with CRCR.CA: the command after the one at the
    /// dequeue slot (Linux `xhci_abort_cmd_ring`: `next_trb(dequeue)`,
    /// skipping a link).
    #[inline]
    #[must_use]
    pub fn abort_pointer(&self) -> BusAddr {
        let idx = self.ring.index();
        self.ring.addr_of(idx.next(idx.dequeue()))
    }

    /// After an abort: if `token`'s command is still on the ring (the
    /// controller never consumed it), turn it into a No Op Command and keep
    /// it counted; the controller will complete the No Op when the ring is
    /// next rung, and `complete` will retire it then (Linux
    /// `xhci_handle_stopped_cmd_ring`). If it was consumed (completed with
    /// Command Aborted), nothing to do.
    pub fn cancel<H: Barrier + ?Sized>(&mut self, hal: &H, token: CommandToken) {
        if self.outstanding == 0 {
            return;
        }
        let idx = self.ring.index();
        // Is the token between dequeue (inclusive) and enqueue (exclusive)?
        let dist = idx.distance(idx.dequeue(), token.index);
        if dist < idx.used() {
            self.ring.to_noop(hal, token.index, TrbType::NoOpCommand);
        }
    }

    /// Read a command TRB back (diagnostics, tests).
    #[inline]
    #[must_use]
    pub fn read_trb(&self, index: u32) -> Trb {
        self.ring.read_trb(index)
    }

    /// Reset to empty after a controller reset.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.outstanding = 0;
        self.stopped = false;
    }
}

// ----------------------------------------------------------------------
// Ports.
// ----------------------------------------------------------------------

/// A root hub port's registers and the operations `xhci-hub.c` performs
/// on them. Every PORTSC write starts from [`Portsc::neutral`] so that
/// RW1S/RW1C bits are only set on purpose.
#[derive(Debug)]
pub struct Port<'a, M> {
    pub(crate) ctrl: &'a Controller<M>,
    pub(crate) regs: Window<&'a M>,
    id: u8,
}

impl<M: Mmio> Port<'_, M> {
    /// Port ID, 1-based.
    #[inline]
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.id
    }
    /// Is this a USB 3 port?
    #[inline]
    #[must_use]
    pub fn is_usb3(&self) -> bool {
        self.ctrl.ports.is_usb3(self.id)
    }
    /// PORTSC.
    #[inline]
    #[must_use]
    pub fn read(&self) -> Portsc {
        self.regs.read(PortRegs::PORTSC)
    }
    /// Raw PORTSC write.
    #[inline]
    pub fn write(&self, v: Portsc) {
        self.regs.write(PortRegs::PORTSC, v);
    }
    /// PORTPMSC raw value.
    #[inline]
    #[must_use]
    pub fn portpmsc(&self) -> u32 {
        self.regs.read(PortRegs::PORTPMSC)
    }
    /// PORTLI.
    #[inline]
    #[must_use]
    pub fn portli(&self) -> crate::regs::Portli {
        self.regs.read(PortRegs::PORTLI)
    }
    /// The device speed PORTSC reports, decoded through the port's protocol.
    #[inline]
    #[must_use]
    pub fn speed(&self) -> Speed {
        self.ctrl.ports.port_speed(self.id, self.read())
    }

    /// Clear the change bits in `mask` (any of CSC PEC WRC OCC PRC PLC CEC)
    /// by writing 1 to them (Linux `xhci_clear_port_change_bit`,
    /// `xhci_test_and_clear_bit`). Returns the PORTSC read before clearing.
    #[inline]
    pub fn clear_changes(&self, mask: u32) -> Portsc {
        let v = self.read();
        if v.0 != u32::MAX {
            self.write(Portsc(v.neutral().0 | (mask & Portsc::CHANGE_MASK)));
        }
        v
    }

    /// Set or clear Port Power (Linux `xhci_set_port_power`). Only
    /// meaningful when HCCPARAMS1.PPC is set; harmless otherwise.
    #[inline]
    pub fn set_power(&self, on: bool) {
        let Ok(v) = self.checked() else {
            return;
        };
        let v = v.neutral();
        self.write(v.with(Portsc::PP, u32::from(on)));
        let _ = self.read();
    }

    /// Write a link state with the Link State Write Strobe (Linux
    /// `xhci_set_link_state`).
    #[inline]
    pub fn set_link_state(&self, state: LinkState) {
        let Ok(v) = self.checked() else {
            return;
        };
        let v = v.neutral();
        self.write(
            v.with(Portsc::PLS, u32::from(state.bits()))
                .with(Portsc::LWS, 1),
        );
    }

    /// Disable the port by writing 1 to PED (Linux `xhci_disable_port`).
    /// Refused on USB 3 ports (the USB core never disables SuperSpeed
    /// ports) and on hosts with `BROKEN_PORT_PED`.
    #[inline]
    pub fn disable(&self) {
        if self.is_usb3() || self.ctrl.cfg.quirks.contains(Quirks::BROKEN_PORT_PED) {
            return;
        }
        let Ok(v) = self.checked() else {
            return;
        };
        let v = v.neutral();
        self.write(v.with(Portsc::PED, 1));
    }

    /// Reset the port and wait for PR to clear and TRSTRCY recovery.
    /// Returns the recovered PORTSC. Use [`Self::begin_reset`] and
    /// [`PortReset::finish`] when the wait can be cancelled.
    pub async fn reset<H: Hal + ?Sized>(&self, hal: &H) -> Result<Portsc> {
        self.begin_reset(hal)?.finish(hal).await
    }

    /// Warm (BH) reset a USB 3 port (`USB_PORT_FEAT_BH_PORT_RESET`).
    /// Use [`Self::begin_warm_reset`] and [`PortReset::finish`] when
    /// the wait can be cancelled.
    pub async fn warm_reset<H: Hal + ?Sized>(&self, hal: &H) -> Result<Portsc> {
        self.begin_warm_reset(hal)?.finish(hal).await
    }

    /// Wait for a USB 3 link to finish training: PLS leaves Polling
    /// (Linux checks ten times with `XHCI_PORT_POLLING_LFPS_TIME` sleeps).
    /// Returns the PORTSC when it did, or the timeout.
    pub async fn wait_link_trained<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<Portsc> {
        let t = self.ctrl.cfg.timeouts;
        let v = wait::until(hal, Wait::LinkTraining, t.link_training, || {
            let v = self.read();
            (v.0 == u32::MAX || v.link_state() != LinkState::Polling).then_some(v)
        })
        .await?;
        if v.0 == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }

    /// Decode what a Port Status Change Event means for this port (Linux
    /// `handle_port_status` + `xhci_get_port_status`): the raw PORTSC and
    /// the change bits that are set. The caller clears the ones it handles
    /// with [`Port::clear_changes`].
    #[inline]
    #[must_use]
    pub fn status(&self) -> PortStatus {
        let v = self.read();
        PortStatus {
            portsc: v,
            connected: v.is_set(Portsc::CCS),
            enabled: v.is_set(Portsc::PED),
            link: v.link_state(),
            speed: self.ctrl.ports.port_speed(self.id, v),
            changes: v.0 & Portsc::CHANGE_MASK,
        }
    }
}

/// A snapshot of a port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortStatus {
    /// Raw PORTSC.
    pub portsc: Portsc,
    /// Current Connect Status.
    pub connected: bool,
    /// Port Enabled.
    pub enabled: bool,
    /// Link state.
    pub link: LinkState,
    /// Decoded device speed (meaningful once enabled).
    pub speed: Speed,
    /// Set change bits (PORTSC bit positions; see `Portsc::CHANGE_MASK`).
    pub changes: u32,
}

impl PortStatus {
    /// Connect Status Change.
    #[inline]
    #[must_use]
    pub fn connect_changed(&self) -> bool {
        Portsc(self.changes).is_set(Portsc::CSC)
    }
    /// Port Reset Change.
    #[inline]
    #[must_use]
    pub fn reset_changed(&self) -> bool {
        Portsc(self.changes).is_set(Portsc::PRC)
    }
    /// Warm Reset Change.
    #[inline]
    #[must_use]
    pub fn warm_reset_changed(&self) -> bool {
        Portsc(self.changes).is_set(Portsc::WRC)
    }
    /// Port Link State Change.
    #[inline]
    #[must_use]
    pub fn link_changed(&self) -> bool {
        Portsc(self.changes).is_set(Portsc::PLC)
    }
}
