//! Device role (`gadget.c`, `ep0.c`): the device registers, every endpoint
//! command, the device events, and the control endpoint's SETUP / DATA /
//! STATUS machine.
//!
//! [`Gadget`] owns `DCFG`, `DCTL`, `DEVTEN`, `DALEPENA`, `DGCMD` and every
//! `DEPCMD`: Linux issues all of them under `dwc->lock` because a command
//! at USB 2 speeds needs `GUSB2PHYCFG.SUSPHY`/`ENBLSLPM` cleared around it
//! (DWC_usb3 3.30a programming guide 3.2.2), a global read-modify-write.
//! The non-control endpoints' rings and requests are separate values
//! ([`Endpoint`]) their owners keep; they reach the hardware through
//! `&mut Gadget` ([`kick`](Gadget::kick), [`enable`](Gadget::enable), ...).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Gadget::submit`] / [`poll`](Gadget::poll) / [`command`](Gadget::command) | `dwc3_send_gadget_ep_cmd()` split into issue and completion |
//! | [`Gadget::generic_command`] | `dwc3_send_gadget_generic_command()` |
//! | [`Gadget::connect`] | `dwc3_gadget_soft_connect()`: soft reset, event buffer, `__dwc3_gadget_start()`, `dwc3_gadget_run_stop(1)` |
//! | [`Gadget::disconnect`] | `dwc3_gadget_soft_disconnect()` |
//! | [`Gadget::handle`] | `dwc3_process_event_entry()`: device events and ep0/ep1 |
//! | [`Gadget::reply`] | `dwc3_gadget_ep0_queue()` / a gadget driver's `setup()` result |
//! | [`Gadget::enable`] / [`disable`](Gadget::disable) | `__dwc3_gadget_ep_enable()` / `__dwc3_gadget_ep_disable()` |
//! | [`Gadget::kick`] | `__dwc3_gadget_kick_transfer()` |
//! | [`Gadget::dequeue`] | `dwc3_gadget_ep_dequeue()` |
//! | [`Gadget::flush`] | `dwc3_remove_requests()` |
//! | [`Gadget::set_halt`] / [`clear_halt`](Gadget::clear_halt) | `__dwc3_gadget_ep_set_halt()` |
//! | [`Gadget::start_isoc`] | `__dwc3_gadget_start_isoc()`, `dwc3_gadget_start_isoc_quirk()` |
//! | [`Gadget::end_transfer`] | `dwc3_stop_active_transfer(dep, false, true)` |
//! | [`Gadget::restart_stream`] | `dwc3_nostream_work()` |
//! | [`Gadget::check_config`] | `dwc3_gadget_check_config()`; the resize inside [`enable`](Gadget::enable) is `dwc3_gadget_resize_tx_fifos()` |

mod offload;
mod power;
mod start;
mod stop;
pub use offload::Offload;
use start::Startup;

use hw::wait::{self, Paced};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Segment, Sleep, lifecycle, log};
use usb::wire::ch9::{self, SetupPacket, Speed, feature, request};

use crate::ctrl::{Retries, Timeouts};
use crate::ep::{Completion, Endpoint, Status};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::event::EventBuffer;
use crate::quirks::{Properties, Quirks};
use crate::regs::{
    DALEPENA, DCFG, DCFG1, DCFG1_DIS_MST_ENH, DCTL, DEPCMD, DEPCMDPAR0, DEPCMDPAR1, DEPCMDPAR2,
    DEV_IMOD, DEVTEN, DGCMD, DGCMDPAR, DSTS, Dcfg, Dctl, Depcmd, Devten, Dgcmd, Dsts, GEVNTCOUNT,
    GRXTHRCFG, GRXTHRCFG31_PKTCNTSEL, GTXFIFOSIZ, GUSB2PHYCFG, Gevntcount, Grxthrcfg, Gusb2phycfg,
};
use crate::wire::cmd::{
    CmdDone, CmdStatus, ConfigAction, DEPCMD_ENDTRANSFER, DEPCMD_STARTTRANSFER, EpCmd, EpConfig,
    EpType, SelTiming, dgcmd,
};
use crate::wire::event::{
    DEPEVT_STATUS_CONTROL_DATA, DEPEVT_STATUS_CONTROL_STATUS, DepEvt, DevEvent, DevEvt, EpEvent,
    Event, LinkState,
};
use crate::wire::hwparams::{self, HwParams, Ip, PowerOpt, SspRate, Version, rev};
use crate::wire::trb::{TRB_SIZE, Trb, TrbCtrl, TrbStatus, TrbType};
use crate::wire::{fifo, isoc};

/// Bytes of the control endpoint's memory: two TRBs (the SETUP packet is
/// written over the first, as Linux points the SETUP TRB at itself), a
/// 512-byte buffer for the replies the driver makes itself
/// (`setup_buf`), and the 1 KiB bounce buffer (`DWC3_BOUNCE_SIZE`) for
/// zero-length and alignment TRBs of every endpoint.
pub const EP0_MEM_BYTES: usize = 2048;
/// Offset of the two ep0 TRBs.
pub const EP0_TRB: usize = 0;
/// Offset of `setup_buf`.
pub const SETUP_BUF: usize = 64;
/// Size of `setup_buf` (`DWC3_EP0_SETUP_SIZE`).
pub const SETUP_BUF_SIZE: usize = 512;
/// Offset of the bounce buffer.
pub const BOUNCE: usize = 1024;
/// `DWC3_BOUNCE_SIZE`.
pub const BOUNCE_SIZE: usize = 1024;

/// What a [`Gadget`] needs from the core ([`Controller::gadget_info`](crate::Controller::gadget_info)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GadgetInfo {
    /// IP and revision.
    pub version: Version,
    /// `GHWPARAMS0..9`.
    pub hwparams: HwParams,
    /// The device properties.
    pub props: Properties,
    /// The resolved maximum speed.
    pub maximum_speed: Speed,
    /// The resolved SSP rate.
    pub max_ssp_rate: SspRate,
    /// `dwc->imod_interval`.
    pub imod_interval: u16,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// USB 2 ports.
    pub usb2_ports: u8,
    /// USB 3 ports.
    pub usb3_ports: u8,
}

/// `enum usb_device_state`, as far as the controller drives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UsbState {
    /// `USB_STATE_NOTATTACHED`.
    NotAttached,
    /// `USB_STATE_DEFAULT`: reset, address 0.
    Default,
    /// `USB_STATE_ADDRESS`.
    Address,
    /// `USB_STATE_CONFIGURED`.
    Configured,
}

/// The gadget's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GadgetState {
    /// Built; nothing touched.
    New,
    /// `DCTL.RUN_STOP` set: the pull-up is on.
    Connected,
    /// Pull-up off, controller halted.
    Disconnected,
    /// Quiesced for power loss with the previous pull-up choice saved.
    Quiesced,
    /// A step failed or the controller left the bus.
    Failed,
}

hw::staged! {
    GadgetState {
        New => Attached,
        Connected => Running,
        Disconnected => Stopped,
        Quiesced => Stopped,
        Failed => Failed,
    }
}

/// `enum dwc3_ep0_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Ep0Phase {
    /// `EP0_SETUP_PHASE`: a SETUP TRB is waiting.
    Setup,
    /// `EP0_DATA_PHASE`.
    Data,
    /// `EP0_STATUS_PHASE`.
    Status,
}

/// `enum dwc3_ep0_next`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Next {
    Unknown,
    Complete,
    NrdyData,
    NrdyStatus,
}

/// What the driver could not answer itself and hands to the caller (the
/// gadget driver's `setup()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Delegated {
    /// Any request: descriptors, class, vendor, interface status.
    Request,
    /// SET_CONFIGURATION: enable (or disable) the endpoints of
    /// configuration `n` before replying. In the Address state the
    /// non-control transfer resources were already reset (`DEPSTARTCFG` 2).
    SetConfiguration(u8),
    /// SET/CLEAR_FEATURE(ENDPOINT_HALT) on a non-control endpoint: apply
    /// it with [`Gadget::set_halt`] / [`Gadget::clear_halt`] (protocol),
    /// then reply.
    Halt {
        /// The physical endpoint.
        ep: u8,
        /// Set (`true`) or clear.
        set: bool,
    },
}

/// A SETUP the caller must answer with [`Gadget::reply`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Setup {
    /// The request.
    pub packet: SetupPacket,
    /// What the driver already knows about it.
    pub kind: Delegated,
}

/// The caller's answer to a [`Setup`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Reply {
    /// Send `data` (at most `wLength` bytes) in the IN data stage; with
    /// `zero`, end a whole number of packets with a zero-length packet.
    In {
        /// The bytes, in caller memory synced for the device.
        data: Segment,
        /// `request.zero`.
        zero: bool,
    },
    /// Receive the OUT data stage into `buf` (`wLength` bytes).
    Out {
        /// Where.
        buf: Segment,
    },
    /// A two-stage request succeeded: acknowledge in the status stage.
    Status,
    /// Refuse: stall ep0 (`-EINVAL` from `setup()`).
    Stall,
}

/// A delegated data stage finished.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Ep0Done {
    /// Bytes moved.
    pub actual: u32,
    /// [`Status::Ok`], or [`Status::ConnReset`] when a new SETUP
    /// pre-empted it or ep0 was stalled, [`Status::Shutdown`] when
    /// disconnected.
    pub status: Status,
}

/// What an event meant for the caller ([`Gadget::handle`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Handled {
    /// Nothing for the caller.
    Nothing,
    /// USB bus reset (`DWC3_DEVICE_EVENT_RESET`): the address is 0. Flush
    /// your endpoints ([`Gadget::flush`]; Linux's
    /// `dwc3_stop_active_transfers()`), as the databook requires End
    /// Transfer for every active transfer.
    Reset,
    /// Connect Done: the speed and ep0's max packet.
    Connected {
        /// The negotiated speed.
        speed: Speed,
        /// ep0 wMaxPacketSize for that speed.
        ep0_max_packet: u16,
    },
    /// Disconnected: flush your endpoints.
    Disconnected,
    /// The host suspended the link (U3/L2, or U1/U2).
    Suspended,
    /// The link resumed.
    Resumed,
    /// A SETUP the caller must [`reply`](Gadget::reply) to.
    Setup(Setup),
    /// A delegated data stage finished (or was abandoned).
    Ep0Done(Ep0Done),
    /// An event for a non-control endpoint: hand it to its owner's
    /// [`Endpoint::on_event`].
    Endpoint(DepEvt),
}

/// What [`Gadget::kick`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kick {
    /// Update Transfer (no response): the controller has the new TRBs.
    Updated,
    /// Start Transfer issued; its completion is collected by the next
    /// `kick` or [`Gadget::poll_start`].
    Starting,
    /// Nothing on the ring to start.
    Idle,
    /// Isochronous, not started, a request waiting since an XferNotReady
    /// found none: call [`Gadget::start_isoc`] now.
    IsocStart,
    /// Isochronous, not started: the controller's XferNotReady (an
    /// [`EpUpdate::start_isoc`](crate::ep::EpUpdate)) will tell the frame
    /// to start at.
    IsocWait,
}

/// What [`Gadget::start_isoc`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IsocStart {
    /// The transfer starts at this (micro)frame.
    Started {
        /// The Start Transfer parameter.
        frame: u16,
    },
    /// Nothing queued (`DWC3_EP_PENDING_REQUEST`): the next
    /// [`Gadget::kick`] answers [`Kick::IsocStart`].
    NoRequests,
    /// Not started this time (Bus Expiry on every attempt and End Transfer
    /// issued, or the STAR 9001202023 probe ended a test transfer): the
    /// next XferNotReady tries again.
    Retry,
    /// Disconnected, disabled, or a transfer already started or ending.
    Ignored,
}

/// What [`Gadget::clear_halt`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClearHalt {
    /// The stall is cleared.
    Done,
    /// End Transfer is running; the stall is cleared by
    /// [`Gadget::finish_clear_halt`] when the endpoint's
    /// [`EpUpdate::clear_stall_due`](crate::ep::EpUpdate::clear_stall_due) says so.
    Pending,
    /// The endpoint is wedged: left halted (a protocol clear is acked
    /// anyway).
    Wedged,
}

/// An endpoint command issued and not yet collected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Submitted {
    /// It needs no response (No Response Update Transfer).
    Done,
    /// `CMDACT` set: collect with [`Gadget::poll`].
    Pending,
}

/// The `GUSB2PHYCFG.SUSPHY`/`ENBLSLPM` bracket around endpoint commands
/// and Run/Stop at USB 2 speeds: the first holder clears the bits that
/// were set and remembers them; the last restores them. Pure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyGuard {
    depth: u8,
    saved: u32,
}

impl PhyGuard {
    /// The bits the bracket clears.
    pub const BITS: u32 = (1 << 6) | (1 << 8);

    /// Enter with the current register value; returns the value to write,
    /// if any.
    #[must_use]
    pub const fn enter(&mut self, reg: u32) -> Option<u32> {
        self.depth = self.depth.saturating_add(1);
        if self.depth > 1 {
            return None;
        }
        self.saved = reg & Self::BITS;
        if self.saved == 0 {
            None
        } else {
            Some(reg & !Self::BITS)
        }
    }
    /// Leave with the current register value; returns the value to write,
    /// if any.
    #[must_use]
    pub const fn exit(&mut self, reg: u32) -> Option<u32> {
        if self.depth == 0 {
            return None;
        }
        self.depth -= 1;
        if self.depth > 0 || self.saved == 0 {
            return None;
        }
        let s = self.saved;
        self.saved = 0;
        Some(reg | s)
    }
    /// Holders inside the bracket.
    #[must_use]
    pub const fn depth(&self) -> u8 {
        self.depth
    }
}

/// The control endpoint's machine (`dwc->ep0state`, `ep0_next_event`,
/// `three_stage_setup`, `ep0_expect_in`, `delayed_status`, ...).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Ep0 {
    phase: Ep0Phase,
    next: Next,
    three_stage: bool,
    expect_in: bool,
    delayed_status: bool,
    setup_pending: bool,
    started: [bool; 2],
    resource: [u8; 2],
    enq: [u8; 2],
    req: Option<Ep0Req>,
    setup: SetupPacket,
    awaiting: Option<Delegated>,
    test_mode: Option<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Caller,
    GetStatus,
    SetSel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Ep0Req {
    addr: u64,
    len: u32,
    zero: bool,
    dir_in: bool,
    actual: u32,
    owner: Owner,
}

impl Ep0 {
    const fn new() -> Self {
        Self {
            phase: Ep0Phase::Setup,
            next: Next::Unknown,
            three_stage: false,
            expect_in: false,
            delayed_status: false,
            setup_pending: false,
            started: [false; 2],
            resource: [0; 2],
            enq: [0; 2],
            req: None,
            setup: SetupPacket {
                request_type: 0,
                request: 0,
                value: 0,
                index: 0,
                length: 0,
            },
            awaiting: None,
            test_mode: None,
        }
    }
}

/// The device side of the controller. One per controller in device role,
/// owned by the context that handles its events (Linux's IRQ thread under
/// `dwc->lock`).
#[derive(Debug)]
pub struct Gadget<M, D> {
    regs: M,
    mem: D,
    info: GadgetInfo,
    state: GadgetState,
    usb: UsbState,
    speed: Option<Speed>,
    dsts_speed: u32,
    max_speed: Option<Speed>,
    ep0_mps: u16,
    connected: bool,
    softconnect: bool,
    pullups: bool,
    /// RUN_STOP value with its PM guard still held.
    transition: Option<bool>,
    startup: Startup,
    event_dma: Option<Segment>,
    /// Suspend intent across a cancelled soft disconnect.
    saved_pullup: Option<bool>,
    suspended: bool,
    link: LinkState,
    u1u2: u32,
    ep0: Ep0,
    enabled: u32,
    halted: u32,
    wedged: u32,
    allocated: u32,
    outstanding: u32,
    guarded: u32,
    kinds: [u8; 32],
    guard: PhyGuard,
    wakeup_configured: bool,
    wakeup_armed: bool,
    pending_wake: [u64; 4],
    offload: offload::Channels,
    stops: stop::Stops,
    self_powered: bool,
    isoch_delay: u16,
    sel: Option<SelTiming>,
    /// `dwc->last_fifo_depth`: TX RAM words given out.
    last_fifo_depth: u32,
    /// `dwc->num_ep_resized`.
    num_ep_resized: u32,
    /// `dwc->max_cfg_eps`: most IN endpoints of any configuration.
    max_cfg_eps: u32,
    /// `DWC3_EP_TXFIFO_RESIZED`, a bit per physical endpoint.
    fifo_resized: u32,
}

const fn bit(ep: u8) -> u32 {
    1u32 << (ep & 31)
}

impl<M: Mmio, D: DmaBuffer> Gadget<M, D> {
    /// The gadget over the device registers (`regs`) and ep0's memory
    /// (`mem`, [`EP0_MEM_BYTES`], 16-byte aligned). Touches nothing.
    pub fn new(regs: M, mem: D, info: GadgetInfo) -> Result<Self> {
        if mem.len() < EP0_MEM_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: EP0_MEM_BYTES,
                have: mem.len(),
            }
            .into());
        }
        if !mem.bus_addr().is_aligned(16) {
            return Err(Invalid::BufferMisaligned { align: 16 }.into());
        }
        if !info
            .hwparams
            .can_dma(mem.bus_addr().0, EP0_MEM_BYTES as u32)
        {
            return Err(Invalid::DmaRange.into());
        }
        Ok(Self {
            regs,
            mem,
            info,
            state: GadgetState::New,
            usb: UsbState::NotAttached,
            speed: None,
            dsts_speed: 0,
            max_speed: None,
            ep0_mps: 512,
            connected: false,
            softconnect: false,
            pullups: false,
            transition: None,
            startup: Startup::Idle,
            event_dma: None,
            saved_pullup: None,
            suspended: false,
            link: LinkState::SsDisabled,
            u1u2: 0,
            ep0: Ep0::new(),
            enabled: 0,
            halted: 0,
            wedged: 0,
            allocated: 0,
            outstanding: 0,
            guarded: 0,
            kinds: [0; 32],
            guard: PhyGuard { depth: 0, saved: 0 },
            wakeup_configured: false,
            wakeup_armed: false,
            pending_wake: [0; 4],
            offload: offload::Channels::default(),
            stops: stop::Stops::default(),
            self_powered: false,
            isoch_delay: 0,
            sel: None,
            last_fifo_depth: 0,
            num_ep_resized: 0,
            max_cfg_eps: 0,
            fifo_resized: 0,
        })
    }

    // ---- accessors -------------------------------------------------------

    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> GadgetState {
        self.state
    }
    /// The USB device state.
    #[must_use]
    pub const fn usb_state(&self) -> UsbState {
        self.usb
    }
    /// The connection speed (`None` until Connect Done).
    #[must_use]
    pub const fn speed(&self) -> Option<Speed> {
        self.speed
    }
    /// ep0's max packet for the current speed.
    #[must_use]
    pub const fn ep0_max_packet(&self) -> u16 {
        self.ep0_mps
    }
    /// The control endpoint's phase.
    #[must_use]
    pub const fn ep0_phase(&self) -> Ep0Phase {
        self.ep0.phase
    }
    /// Is a SETUP waiting for [`reply`](Self::reply)?
    #[must_use]
    pub const fn awaiting_reply(&self) -> Option<Delegated> {
        self.ep0.awaiting
    }
    /// The link state last reported.
    #[must_use]
    pub const fn link_state(&self) -> LinkState {
        self.link
    }
    /// Is the bus connected (between Reset and Disconnect)?
    #[must_use]
    pub const fn is_connected(&self) -> bool {
        self.connected
    }
    /// Is physical endpoint `ep` halted?
    #[must_use]
    pub const fn is_halted(&self, ep: u8) -> bool {
        self.halted & bit(ep) != 0
    }
    /// Is physical endpoint `ep` enabled?
    #[must_use]
    pub const fn is_enabled(&self, ep: u8) -> bool {
        self.enabled & bit(ep) != 0
    }
    /// The isochronous delay SET_ISOCH_DELAY gave.
    #[must_use]
    pub const fn isoch_delay(&self) -> u16 {
        self.isoch_delay
    }
    /// The exit latencies SET_SEL gave.
    #[must_use]
    pub const fn sel(&self) -> Option<SelTiming> {
        self.sel
    }
    /// The test mode SET_FEATURE(TEST_MODE) armed.
    #[must_use]
    pub const fn test_mode(&self) -> Option<u8> {
        self.ep0.test_mode
    }
    /// The PHY guard (tests and tracing).
    #[must_use]
    pub const fn phy_guard(&self) -> PhyGuard {
        self.guard
    }
    /// The gadget's information about the core.
    #[must_use]
    pub const fn info(&self) -> &GadgetInfo {
        &self.info
    }
    /// The bounce buffer every endpoint's alignment TRBs point at.
    #[must_use]
    pub fn bounce(&self) -> Segment {
        Segment::new(
            self.mem.bus_addr().offset(BOUNCE as u64),
            BOUNCE_SIZE as u32,
        )
    }
    /// `usb_gadget_set_selfpowered()`.
    pub fn set_self_powered(&mut self, on: bool) {
        self.self_powered = on;
    }
    /// `gadget->wakeup_capable` from the configuration's bmAttributes:
    /// whether SET_FEATURE(DEVICE_REMOTE_WAKEUP) is accepted.
    pub fn set_wakeup_configured(&mut self, on: bool) {
        self.wakeup_configured = on;
        if !on {
            self.wakeup_armed = false;
            self.pending_wake = [0; 4];
        }
    }
    /// `dwc3_gadget_set_speed()`: cap the speed for the next connect.
    pub fn set_max_speed(&mut self, speed: Option<Speed>) {
        self.max_speed = speed;
    }

    /// Read the free-running low 14 (micro)frame bits, as in
    /// `dwc3_gadget_get_frame`. Full speed advances in milliseconds,
    /// high speed and above in 125 microsecond intervals.
    pub fn frame(&self) -> Result<u16> {
        let s: Dsts = self.regs.read(DSTS);
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(s.get(Dsts::SOFFN) as u16)
    }

    fn q(&self) -> Quirks {
        self.info.props.quirks
    }
    fn has(&self, q: Quirks) -> bool {
        self.info.props.quirks.contains(q)
    }
    fn v(&self) -> &Version {
        &self.info.version
    }
    fn t(&self) -> &Timeouts {
        &self.info.timeouts
    }
    fn num_eps(&self) -> u32 {
        self.info.hwparams.num_eps().min(32)
    }
    fn usb2_speed(&self) -> bool {
        // gadget->speed <= USB_SPEED_HIGH, UNKNOWN included.
        !matches!(self.speed, Some(Speed::Super | Speed::SuperPlus))
    }
    fn ep0_trb_addr(&self) -> u64 {
        self.mem.bus_addr().0 + EP0_TRB as u64
    }
    fn dctl_write_safe(&self, d: Dctl) {
        self.regs.write(DCTL, d.without(Dctl::ULSTCHNGREQ));
    }

    /// Open the PHY bracket. A register reading all ones is `Gone` and
    /// leaves the bracket closed.
    fn guard_enter(&mut self) -> Result<()> {
        let r: Gusb2phycfg = self.regs.read(GUSB2PHYCFG);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if let Some(n) = self.guard.enter(r.0) {
            self.regs.write(GUSB2PHYCFG, Gusb2phycfg(n));
        }
        Ok(())
    }
    /// Close the PHY bracket, restoring the bits on the last exit. A
    /// register reading all ones is `Gone` (and is not written back).
    fn guard_exit(&mut self) -> Result<()> {
        let r: Gusb2phycfg = self.regs.read(GUSB2PHYCFG);
        let n = self.guard.exit(r.0);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if let Some(n) = n {
            self.regs.write(GUSB2PHYCFG, Gusb2phycfg(n));
        }
        Ok(())
    }

    // ---- commands --------------------------------------------------------

    /// Issue an endpoint command on physical endpoint `ep` without
    /// waiting: the PHY bracket at USB 2 speeds (or for End Transfer), a
    /// write fence (Start and Update Transfer publish TRBs), the parameter
    /// registers, `DEPCMD`. A command still active on `ep` is
    /// [`Invalid::CommandBusy`].
    pub fn submit<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        ep: u8,
        cmd: EpCmd,
    ) -> Result<Submitted> {
        if self.starting() || (ep < 32 && self.stops.busy() & bit(ep) != 0) {
            return Err(Invalid::CommandBusy(ep).into());
        }
        self.publish(hal, ep, cmd)
    }

    fn publish<B: Barrier + ?Sized>(&mut self, hal: &B, ep: u8, cmd: EpCmd) -> Result<Submitted> {
        if u32::from(ep) >= self.num_eps() {
            return Err(Invalid::Endpoint(ep).into());
        }
        if self.outstanding & bit(ep) != 0 {
            return Err(Invalid::CommandBusy(ep).into());
        }
        let cur: Depcmd = self.regs.read(DEPCMD.at(usize::from(ep), 0x10));
        if cur.is_all_ones() {
            return Err(Error::Gone);
        }
        if cur.is_set(Depcmd::CMDACT) {
            return Err(Invalid::CommandBusy(ep).into());
        }
        let e = cmd.encode();
        let guard = self.usb2_speed() || cmd.kind() == DEPCMD_ENDTRANSFER;
        if guard {
            self.guard_enter()?;
        }
        let i = usize::from(ep);
        if e.write_params {
            self.regs.write(DEPCMDPAR0.at(i, 0x10), e.params[0]);
            self.regs.write(DEPCMDPAR1.at(i, 0x10), e.params[1]);
            self.regs.write(DEPCMDPAR2.at(i, 0x10), e.params[2]);
        }
        hal.fence(Fence::DmaWrite);
        self.regs.write(DEPCMD.at(i, 0x10), e.cmd);
        if !e.responds() {
            if guard {
                self.guard_exit()?;
            }
            return Ok(Submitted::Done);
        }
        self.outstanding |= bit(ep);
        self.kinds[i] = cmd.kind() as u8;
        if guard {
            self.guarded |= bit(ep);
        }
        Ok(Submitted::Pending)
    }

    /// Collect the outstanding command on `ep`: `None` while `CMDACT` is
    /// set (or nothing is outstanding). Closes the PHY bracket.
    pub fn poll(&mut self, ep: u8) -> Option<Result<CmdDone>> {
        if self.startup != Startup::Idle
            || (self.stops.busy() | self.offload.starting) & bit(ep) != 0
        {
            return None;
        }
        self.collect(ep)
    }

    fn collect(&mut self, ep: u8) -> Option<Result<CmdDone>> {
        if ep >= 32 || self.outstanding & bit(ep) == 0 {
            return None;
        }
        let r: Depcmd = self.regs.read(DEPCMD.at(usize::from(ep), 0x10));
        if r.is_all_ones() {
            return Some(self.abandon(ep).and(Err(Error::Gone)));
        }
        if r.is_set(Depcmd::CMDACT) {
            return None;
        }
        let kind = u32::from(self.kinds[usize::from(ep)]);
        if let Err(e) = self.abandon(ep) {
            return Some(Err(e));
        }
        Some(Ok(CmdDone::from_reg(ep, kind, r)))
    }

    /// Forget the outstanding command on `ep` (done, or timed out),
    /// closing its PHY bracket.
    fn abandon(&mut self, ep: u8) -> Result<()> {
        self.outstanding &= !bit(ep);
        if self.guarded & bit(ep) != 0 {
            self.guarded &= !bit(ep);
            self.guard_exit()?;
        }
        Ok(())
    }

    /// An endpoint command, waited out under [`Timeouts::ep_cmd`]. A
    /// non-zero status is [`Fault::Command`] (the resource index is still
    /// returned through `Err` only as the status; Start Transfer's index is
    /// in the `Ok` value). An End Transfer without `CMDIOC` is followed by
    /// Linux's 1 ms settle.
    pub async fn command<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ep: u8,
        cmd: EpCmd,
    ) -> Result<CmdDone> {
        let done = self.command_done(hal, ep, cmd).await?;
        match done.status {
            CmdStatus::Ok => Ok(done),
            status => Err(Fault::Command { ep, status }.into()),
        }
    }

    /// [`command`](Self::command) returning whatever status the command
    /// finished with (Linux reads the transfer index after a failed Start
    /// Transfer too, and treats Bus Expiry as "try later").
    async fn command_done<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ep: u8,
        cmd: EpCmd,
    ) -> Result<CmdDone> {
        let silent_end = cmd.encode().is_silent_end();
        if self.submit(hal, ep, cmd)? == Submitted::Done {
            return Ok(CmdDone {
                ep,
                kind: cmd.kind(),
                status: CmdStatus::Ok,
                resource: 0,
            });
        }
        let bound = self.t().ep_cmd;
        let r = wait::until(hal, Wait::EpCommand(ep), bound, || self.poll(ep)).await;
        let done = match r {
            Ok(r) => r?,
            Err(w) => {
                self.abandon(ep)?;
                return Err(w.into());
            }
        };
        if silent_end {
            wait::delay(hal, self.t().end_transfer_settle).await;
        }
        Ok(done)
    }

    /// `dwc3_send_gadget_generic_command()`, waited out under
    /// [`Timeouts::generic_cmd`].
    pub async fn generic_command<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u32,
        param: u32,
    ) -> Result<()> {
        if self.starting() {
            return Err(Invalid::TransferInFlight.into());
        }
        let current = self.regs.read(DGCMD);
        if current.is_all_ones() {
            return Err(Error::Gone);
        }
        if current.is_set(Dgcmd::CMDACT) {
            return Err(Invalid::TransferInFlight.into());
        }
        self.regs.write(DGCMDPAR, param);
        self.regs
            .write(DGCMD, Dgcmd(0).with(Dgcmd::CMD, cmd).with(Dgcmd::CMDACT, 1));
        let r = wait::bit(
            hal,
            Wait::GenericCommand,
            &self.regs,
            DGCMD,
            Dgcmd::CMDACT,
            false,
            self.t().generic_cmd,
        )
        .await?;
        match r.get(Dgcmd::STATUS) {
            0 => Ok(()),
            s => Err(Fault::GenericCommand(s as u8).into()),
        }
    }

    // ---- connect / disconnect -------------------------------------------

    /// `__dwc3_gadget_set_speed()` / `__dwc3_gadget_set_ssp_rate()`.
    fn program_speed(&self) {
        let max = self.info.maximum_speed;
        let speed = match self.max_speed {
            Some(s) if s <= max => s,
            _ => max,
        };
        let mut d: Dcfg = self.regs.read(DCFG);
        let dwc32 = self.v().is_ip(Ip::Dwc32);
        if speed == Speed::SuperPlus && dwc32 {
            let max_rate = self.info.max_ssp_rate;
            let rate = max_rate;
            d = d.without(Dcfg::SPEED).without(Dcfg::NUMLANES);
            if rate == SspRate::Gen1x2 {
                d = d.with(Dcfg::SPEED, crate::regs::SPEED_SUPER);
            } else if max_rate != SspRate::Gen1x2 {
                d = d.with(Dcfg::SPEED, crate::regs::SPEED_SUPER_PLUS);
            }
            if rate != SspRate::Gen2x1 && max_rate != SspRate::Gen2x1 {
                d = d.with(Dcfg::NUMLANES, 1);
            }
            self.regs.write(DCFG, d);
            return;
        }
        d = d.with(
            Dcfg::SPEED,
            hwparams::dcfg_speed(speed, self.v(), self.has(Quirks::DIS_METASTABILITY)),
        );
        if dwc32 && speed < Speed::SuperPlus {
            d = d.without(Dcfg::NUMLANES);
        }
        self.regs.write(DCFG, d);
    }

    /// `dwc3_gadget_run_stop()`: set or clear `DCTL.RUN_STOP` inside the PHY
    /// bracket and wait for `DSTS.DEVCTRLHLT` to follow. Stopping needs the
    /// event buffer drained ("the driver needs to acknowledge them before
    /// the controller can halt"): see [`disconnect`](Self::disconnect).
    async fn run(&mut self, hal: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.guard_enter()?;
        let mut d: Dctl = self.regs.read(DCTL);
        if d.is_all_ones() {
            self.guard_exit()?;
            return Err(Error::Gone);
        }
        if self.v().is_within(Ip::Dwc3, rev::ANY, rev::DWC3_187A) {
            d = Dctl((d.0 & !crate::regs::DCTL_TRGTULST_MASK) | crate::regs::DCTL_TRGTULST_RX_DET);
        }
        if !self.v().is_prior(Ip::Dwc3, rev::DWC3_194A) {
            d = d.without(Dctl::KEEP_CONNECT);
        }
        d = d.with(Dctl::RUN_STOP, 1);
        self.program_speed();
        self.pullups = true;
        self.transition = Some(true);
        self.startup = Startup::Idle;
        self.dctl_write_safe(d);
        self.wait_run(hal).await
    }

    async fn wait_run(&mut self, hal: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let r = wait::bit(
            hal,
            Wait::RunStop,
            &self.regs,
            DSTS,
            Dsts::DEVCTRLHLT,
            false,
            self.t().run_stop,
        )
        .await;
        self.transition = None;
        let g = self.guard_exit();
        r?;
        g
    }

    /// `dwc3_gadget_enable_irq()`. Linux never reads the register back.
    /// Here the events the state machine runs on must stick. The error
    /// reports are asked for but optional: a 3.30a in a Snapdragon 480
    /// drops `CMDCMPLTEN` and `EVNTOVERFLOWEN`.
    fn enable_irq(&self) -> Result<()> {
        let reports = Devten(0)
            .with(Devten::EVNTOVERFLOWEN, 1)
            .with(Devten::CMDCMPLTEN, 1)
            .with(Devten::ERRTICERREN, 1);
        let mut d = Devten(0)
            .with(Devten::WKUPEVTEN, 1)
            .with(Devten::CONNECTDONEEN, 1)
            .with(Devten::USBRSTEN, 1)
            .with(Devten::DISCONNEVTEN, 1);
        if self.v().is_prior(Ip::Dwc3, rev::DWC3_250A) {
            d = d.with(Devten::ULSTCNGEN, 1);
        }
        if !self.v().is_prior(Ip::Dwc3, rev::DWC3_230A) {
            d = d.with(Devten::U3L2L1SUSPEN, 1);
        }
        self.regs.write(DEVTEN, Devten(d.0 | reports.0));
        let observed = self.regs.read(DEVTEN);
        if observed.is_all_ones() {
            return Err(Error::Gone);
        }
        if observed.0 & d.0 != d.0 {
            return Err(Fault::Protocol.into());
        }
        Ok(())
    }

    /// `dwc3_gadget_enable_linksts_evts()`.
    fn linksts_events(&self, on: bool) -> Result<()> {
        if !self.v().is_prior(Ip::Dwc3, rev::DWC3_250A) {
            let enable = self.regs.read(DEVTEN);
            if enable.is_all_ones() {
                return Err(Error::Gone);
            }
            self.regs
                .write(DEVTEN, enable.with(Devten::ULSTCNGEN, u32::from(on)));
        }
        Ok(())
    }

    /// `__dwc3_gadget_ep_enable()` for ep0/ep1 (control).
    async fn ep0_enable<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ep: u8,
        action: ConfigAction,
    ) -> Result<()> {
        self.command(hal, ep, self.ep0_config(ep, action)).await?;
        if self.allocated & bit(ep) == 0 {
            self.command(hal, ep, EpCmd::SetTransferResource).await?;
            self.allocated |= bit(ep);
        }
        self.enable_control(ep)
    }

    fn ep0_config(&self, ep: u8, action: ConfigAction) -> EpCmd {
        EpCmd::SetEpConfig(EpConfig {
            number: ep,
            kind: EpType::Control,
            max_packet: self.ep0_mps,
            max_burst: 1,
            interval: 0,
            superspeed: matches!(self.speed, Some(Speed::Super | Speed::SuperPlus)),
            full_speed: self.speed == Some(Speed::Full),
            streams: false,
            action,
        })
    }

    fn enable_control(&mut self, ep: u8) -> Result<()> {
        if self.enabled & bit(ep) == 0 {
            self.select_endpoints(bit(ep), true)?;
            self.enabled |= bit(ep);
        }
        Ok(())
    }

    /// `dwc3_gadget_start_config()`: `DEPSTARTCFG` with resource index 0
    /// (all endpoints) or 2 (non-control), resetting the allocation marks.
    async fn start_config<H: Hal + ?Sized>(&mut self, hal: &H, resource: u8) -> Result<()> {
        self.command(hal, 0, EpCmd::StartConfig { resource })
            .await?;
        let keep = if resource == 0 { 0 } else { 0b11 };
        self.allocated &= keep;
        Ok(())
    }

    /// `__dwc3_gadget_start()`.
    fn prepare_start(&mut self) -> Result<()> {
        if self.info.imod_interval != 0 {
            self.regs
                .write(DEV_IMOD, u32::from(self.info.imod_interval));
            self.regs
                .write(GEVNTCOUNT, Gevntcount(0).with(Gevntcount::EHB, 1));
        } else if self.v().has_imod() {
            self.regs.write(DEV_IMOD, 0);
        }
        // "use DCFG.NUMP as ACK TP's NUMP field".
        let rx: Grxthrcfg = self.regs.read(GRXTHRCFG);
        if rx.is_all_ones() {
            return Err(Error::Gone);
        }
        let rx = if self.v().is_ip(Ip::Dwc3) {
            rx.without(Grxthrcfg::PKTCNTSEL)
        } else {
            Grxthrcfg(rx.0 & !GRXTHRCFG31_PKTCNTSEL)
        };
        self.regs.write(GRXTHRCFG, rx);
        let hw = &self.info.hwparams;
        let nump = hwparams::nump(hw.ram2_depth(), hw.mdwidth(self.info.version.ip));
        self.regs.modify(DCFG, |d: Dcfg| {
            d.with(Dcfg::NUMP, nump).with(Dcfg::IGNSTRMPP, 1)
        });
        if hw.mst_capable() {
            self.regs.modify(DCFG1, |v| v & !DCFG1_DIS_MST_ENH);
        }
        // "Start with SuperSpeed Default"
        self.ep0_mps = 512;
        Ok(())
    }

    /// `dwc3_gadget_pullup(1)` → `dwc3_gadget_soft_connect()`: the core soft
    /// reset a reconnect needs (DWC_usb31 1.90a programming guide 4.1.9),
    /// the event buffer, `__dwc3_gadget_start()` (`DEPSTARTCFG`, ep0/ep1,
    /// the first SETUP TRB, the event enables) and Run/Stop.
    /// Cancellation retains any command in flight. Keep the event ring,
    /// EP0 memory, clocks and PHY powered until this call or
    /// [`Self::disconnect`] succeeds, or isolate DMA before recovery.
    pub async fn connect<H, M2, D2>(&mut self, hal: &H, ev: &mut EventBuffer<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        if self.transition == Some(false)
            || self.state == GadgetState::Failed
            || self.startup.cancelling()
        {
            return Err(Invalid::WrongRole.into());
        }
        self.same_ring(ev)?;
        if !self.pullups && self.startup == Startup::Idle {
            if self.outstanding != 0 || self.stops.busy() != 0 || self.offload.enabled != 0 {
                return Err(Invalid::TransferInFlight.into());
            }
            ev.validate(&self.info.hwparams)?;
        }
        self.saved_pullup = None;
        self.softconnect = true;
        let r = if self.transition == Some(true) {
            self.wait_run(hal).await
        } else if self.pullups {
            return Ok(());
        } else {
            self.connect_inner(hal, ev).await
        };
        let to = if r.is_ok() {
            GadgetState::Connected
        } else {
            GadgetState::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    /// `dwc3_gadget_pullup(0)` → `dwc3_gadget_soft_disconnect()`: finish or
    /// abandon a control transfer in flight (waiting up to
    /// [`Timeouts::setup_phase`] for ep0's SETUP phase, as Linux does), clear
    /// Run/Stop while acknowledging the events the controller still writes
    /// (it will not halt until they are consumed), then mask the device
    /// events and disable ep0/ep1. Every event read meanwhile is handled,
    /// and what concerns the caller goes to `deliver`. The caller flushes
    /// its own endpoints first (Linux's `dwc3_stop_active_transfers()`).
    /// If a connect was cancelled before Run/Stop, drain its EP0 command
    /// and reset without attaching. Retry an interrupted disconnect.
    pub async fn disconnect<H, M2, D2, F>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D2>,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Handled),
    {
        self.same_ring(ev)?;
        if self.startup != Startup::Idle {
            self.softconnect = false;
            return self.abort_start(hal, ev).await;
        }
        if self.stops.busy() != 0 || self.offload.enabled != 0 || self.outstanding != 0 {
            return Err(Invalid::TransferInFlight.into());
        }
        self.softconnect = false;
        if !self.pullups {
            self.saved_pullup = None;
            return Ok(());
        }
        if self.transition == Some(true) {
            self.transition = None;
            self.guard_exit()?;
        }
        if self.transition != Some(false) {
            self.halt(hal, ev, deliver).await?;
        }
        self.wait_halt(hal, ev, deliver).await
    }

    async fn halt<H, M2, D2, F>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D2>,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Handled),
    {
        self.connected = false;
        if self.ep0.delayed_status {
            self.send_delayed_status(hal).await?;
        }
        if self.ep0.phase != Ep0Phase::Setup {
            let mut w = Paced::start(hal, Wait::SetupPhase, self.t().setup_phase);
            loop {
                self.drain(hal, ev, deliver).await?;
                if self.ep0.phase == Ep0Phase::Setup {
                    w.ready(());
                    break;
                }
                if w.not_yet_unread().await.is_err() {
                    log!(hal, Warn, "wait for SETUP phase timed out");
                    self.ep0_reset_state(hal, deliver).await?;
                    break;
                }
            }
        }
        // dwc3_gadget_run_stop(dwc, false), events acknowledged meanwhile.
        self.guard_enter()?;
        let d: Dctl = self.regs.read(DCTL);
        self.transition = Some(false);
        self.dctl_write_safe(d.without(Dctl::RUN_STOP));
        Ok(())
    }

    async fn wait_halt<H, M2, D2, F>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D2>,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Handled),
    {
        let mut w = Paced::start(hal, Wait::RunStop, self.t().run_stop);
        let r = loop {
            let s: Dsts = self.regs.read(DSTS);
            if s.is_all_ones() {
                break Err(Error::Gone);
            }
            if s.is_set(Dsts::DEVCTRLHLT) {
                w.ready(());
                break Ok(());
            }
            if let Err(e) = self.drain(hal, ev, deliver).await {
                break Err(e);
            }
            if let Err(e) = w.not_yet(s.0).await {
                break Err(e.into());
            }
        };
        self.transition = None;
        let r = r.and(self.guard_exit());
        if r.is_ok() {
            self.pullups = false;
            self.saved_pullup = None;
            self.event_dma = None;
        }
        // __dwc3_gadget_stop()
        self.regs.write(DEVTEN, Devten(0));
        self.max_cfg_eps = 0;
        let r = r.and(self.ep0_disable());
        self.usb = UsbState::NotAttached;
        self.wakeup_armed = false;
        self.pending_wake = [0; 4];
        self.suspended = false;
        let to = if r.is_ok() {
            GadgetState::Disconnected
        } else {
            GadgetState::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    /// Handle what the event buffer holds now, delivering what concerns
    /// the caller.
    async fn drain<H, M2, D2, F>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D2>,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Handled),
    {
        let mut batch = ev.batch(hal)?;
        for e in batch.by_ref() {
            let h = self.handle(hal, e).await?;
            if h != Handled::Nothing {
                deliver(h);
            }
        }
        Ok(())
    }

    /// `__dwc3_gadget_ep_disable()` for ep0/ep1.
    fn ep0_disable(&mut self) -> Result<()> {
        self.select_endpoints(0b11, false)?;
        self.enabled &= !0b11;
        self.halted &= !0b11;
        self.ep0.started = [false; 2];
        self.ep0.req = None;
        self.ep0.awaiting = None;
        Ok(())
    }

    // ---- events ----------------------------------------------------------

    /// Handle one event (`dwc3_process_event_entry()`): device events and
    /// the control endpoint here (issuing the commands they need, each
    /// waited out under its bound); events for other endpoints come back
    /// as [`Handled::Endpoint`] for their owner.
    pub async fn handle<H: Hal + ?Sized>(&mut self, hal: &H, ev: Event) -> Result<Handled> {
        match ev {
            Event::Endpoint(e) => {
                let ep = e.ep;
                if u32::from(ep) >= self.num_eps() {
                    return Err(Invalid::Endpoint(ep).into());
                }
                if self.enabled & bit(ep) == 0 {
                    // "Handle only EPCMDCMPLT when EP disabled".
                    let ep0_done = ep <= 1 && e.kind == EpEvent::XferComplete;
                    if e.kind != EpEvent::CmdComplete && !ep0_done {
                        return Ok(Handled::Nothing);
                    }
                }
                if ep <= 1 {
                    self.ep0_event(hal, &e).await
                } else {
                    if e.kind == EpEvent::CmdComplete
                        && u32::from(e.command()) == DEPCMD_ENDTRANSFER
                    {
                        self.end_event(hal, ep).await?;
                    }
                    Ok(Handled::Endpoint(e))
                }
            }
            Event::Device(d) => self.device_event(hal, d).await,
            Event::Other(raw) => {
                log!(hal, Warn, "UNKNOWN IRQ type {raw:#x}");
                Ok(Handled::Nothing)
            }
        }
    }

    /// `dwc3_gadget_interrupt()`.
    async fn device_event<H: Hal + ?Sized>(&mut self, hal: &H, d: DevEvt) -> Result<Handled> {
        match d.kind {
            DevEvent::Disconnect => self.disconnect_event(hal).await,
            DevEvent::Reset => self.reset_event(hal).await,
            DevEvent::ConnectDone => self.conndone_event(hal).await,
            DevEvent::Wakeup => {
                self.suspended = false;
                self.link = d.link_state();
                if self.link == LinkState::U0 && self.pending_wake != [0; 4] {
                    self.linksts_events(false)?;
                    self.flush_function_wakes(hal).await?;
                }
                Ok(Handled::Resumed)
            }
            DevEvent::HibernationRequest => {
                log!(hal, Warn, "unexpected hibernation event");
                Ok(Handled::Nothing)
            }
            DevEvent::LinkStatusChange => {
                let notice = self.linksts_event(d)?;
                if self.link == LinkState::U0 && self.pending_wake != [0; 4] {
                    self.flush_function_wakes(hal).await?;
                }
                Ok(notice)
            }
            DevEvent::Suspend => {
                // "It changed to be suspend event for version 2.30a and above"
                if self.v().is_prior(Ip::Dwc3, rev::DWC3_230A) {
                    return Ok(Handled::Nothing);
                }
                let next = d.link_state();
                let h = if !self.suspended && next == LinkState::U3 {
                    self.suspended = true;
                    Handled::Suspended
                } else {
                    Handled::Nothing
                };
                self.link = next;
                Ok(h)
            }
            DevEvent::Sof
            | DevEvent::ErraticError
            | DevEvent::CommandComplete
            | DevEvent::Overflow => Ok(Handled::Nothing),
            DevEvent::VendorTest | DevEvent::Reserved(_) => {
                log!(hal, Warn, "UNKNOWN IRQ {}", d.kind.raw());
                Ok(Handled::Nothing)
            }
        }
    }

    /// `dwc3_gadget_set_link_state()`: wait out `DSTS.DCNRD` (1.94a and
    /// later), request `state` through `DCTL.ULSTCHNGREQ`, and on older
    /// cores wait for the link to get there.
    async fn set_link_state<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        state: LinkState,
    ) -> Result<()> {
        let newer = !self.v().is_prior(Ip::Dwc3, rev::DWC3_194A);
        let bound = self.t().link_state;
        if newer {
            wait::bit(
                hal,
                Wait::LinkState,
                &self.regs,
                DSTS,
                Dsts::DCNRD,
                false,
                bound,
            )
            .await?;
        }
        let d: Dctl = self.regs.read(DCTL);
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        let d = d.without(Dctl::ULSTCHNGREQ);
        self.regs.write(DCTL, d);
        self.regs
            .write(DCTL, d.with(Dctl::ULSTCHNGREQ, u32::from(state.raw())));
        if newer {
            return Ok(());
        }
        wait::field(
            hal,
            Wait::LinkState,
            &self.regs,
            DSTS,
            Dsts::USBLNKST,
            u32::from(state.raw()),
            bound,
        )
        .await?;
        Ok(())
    }

    /// `dwc3_gadget_disconnect_interrupt()`.
    async fn disconnect_event<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Handled> {
        self.suspended = false;
        let r = self.set_link_state(hal, LinkState::RxDetect).await;
        hw::ignore(hal, Wait::LinkState, r);
        let d: Dctl = self.regs.read(DCTL);
        self.dctl_write_safe(d.without(Dctl::INITU1ENA).without(Dctl::INITU2ENA));
        self.connected = false;
        self.speed = None;
        self.ep0.setup_pending = false;
        self.wakeup_armed = false;
        self.pending_wake = [0; 4];
        self.linksts_events(false)?;
        self.usb = UsbState::NotAttached;
        let mut lost = None;
        self.ep0_reset_state(hal, &mut |h| lost = Some(h)).await?;
        Ok(match lost {
            Some(Handled::Ep0Done(_)) | None => Handled::Disconnected,
            Some(h) => h,
        })
    }

    /// `dwc3_gadget_reset_interrupt()`.
    async fn reset_event<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Handled> {
        self.suspended = false;
        self.connected = false;
        // STAR#9000466709: <1.88a may miss Disconnect with a SETUP pending.
        if self.v().is_prior(Ip::Dwc3, rev::DWC3_188A) && self.ep0.setup_pending {
            self.disconnect_event(hal).await?;
        }
        self.usb = UsbState::Default;
        self.ep0_reset_state(hal, &mut |_| {}).await?;
        self.connected = true;
        let d: Dctl = self.regs.read(DCTL);
        self.dctl_write_safe(d.without(Dctl::TSTCTRL));
        self.ep0.test_mode = None;
        self.wakeup_armed = false;
        self.pending_wake = [0; 4];
        self.linksts_events(false)?;
        // dwc3_clear_stall_all_ep()
        let usb3 = matches!(self.speed, Some(Speed::Super | Speed::SuperPlus));
        for ep in 1..32u8 {
            if self.halted & bit(ep) == 0 {
                continue;
            }
            self.halted &= !bit(ep);
            let cpi = self.clear_pending_in(ep, usb3);
            let r = self
                .command(
                    hal,
                    ep,
                    EpCmd::ClearStall {
                        clear_pending_in: cpi,
                    },
                )
                .await;
            if let Err(e) = r {
                if e == Error::Gone {
                    return Err(e);
                }
                log!(hal, Error, "failed to clear STALL on ep {ep}: {e}");
            }
        }
        self.regs.modify(DCFG, |d: Dcfg| d.without(Dcfg::DEVADDR));
        Ok(Handled::Reset)
    }

    /// STAR 9000614252: `CLEARPENDIN` for an IN endpoint at SuperSpeed on
    /// 2.60a and later (`dwc3_send_clear_stall_ep_cmd()`).
    fn clear_pending_in(&self, ep: u8, superspeed: bool) -> bool {
        ep & 1 == 1 && !self.v().is_prior(Ip::Dwc3, rev::DWC3_260A) && superspeed
    }

    /// `dwc3_gadget_conndone_interrupt()`.
    async fn conndone_event<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Handled> {
        if !self.softconnect {
            return Ok(Handled::Nothing);
        }
        let s: Dsts = self.regs.read(DSTS);
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        let code = s.get(Dsts::CONNECTSPD);
        self.dsts_speed = code;
        let lanes = if self.v().is_ip(Ip::Dwc32) {
            s.get(Dsts::CONNLANES) + 1
        } else {
            1
        };
        let Some((speed, mps)) = hwparams::connect_speed(code, lanes) else {
            return Ok(Handled::Nothing);
        };
        // STAR#9000483510: <1.90a may miss the USB3 Reset.
        if code == crate::regs::SPEED_SUPER && self.v().is_prior(Ip::Dwc3, rev::DWC3_190A) {
            self.reset_event(hal).await?;
        }
        self.speed = Some(speed);
        self.ep0_mps = mps;
        let ss = matches!(speed, Speed::Super | Speed::SuperPlus);
        let lpm_off = self.has(Quirks::USB2_GADGET_LPM_DISABLE);
        if !self.v().is_within(Ip::Dwc3, rev::ANY, rev::DWC3_194A) && !lpm_off && !ss {
            self.regs.modify(DCFG, |d: Dcfg| d.with(Dcfg::LPM_CAP, 1));
            let p = &self.info.props;
            let mut d: Dctl = self.regs.read(DCTL);
            d = d.without(Dctl::HIRD_THRES).without(Dctl::L1_HIBER_EN);
            let hird = u32::from(p.hird_threshold)
                | (u32::from(self.has(Quirks::IS_UTMI_L1_SUSPEND)) << 4);
            d = d.with(Dctl::HIRD_THRES, hird);
            if self.has(Quirks::HAS_LPM_ERRATUM) && !self.v().is_prior(Ip::Dwc3, rev::DWC3_240A) {
                d = d.with(Dctl::NYET_THRES, u32::from(p.lpm_nyet_threshold));
            }
            self.dctl_write_safe(d);
        } else {
            if lpm_off {
                self.regs.modify(DCFG, |d: Dcfg| d.without(Dcfg::LPM_CAP));
            }
            let d: Dctl = self.regs.read(DCTL);
            self.dctl_write_safe(d.without(Dctl::HIRD_THRES));
        }
        self.ep0_enable(hal, 0, ConfigAction::Modify).await?;
        self.ep0_enable(hal, 1, ConfigAction::Modify).await?;
        Ok(Handled::Connected {
            speed,
            ep0_max_packet: mps,
        })
    }

    /// `dwc3_gadget_linksts_change_interrupt()`.
    fn linksts_event(&mut self, d: DevEvt) -> Result<Handled> {
        let next = d.link_state();
        let v = *self.v();
        // STAR#9000570034: a spurious U3 -> Resume without hibernation.
        if v.is_prior(Ip::Dwc3, rev::DWC3_250A)
            && self.info.hwparams.power_opt() != PowerOpt::Hibernation
            && self.link == LinkState::U3
            && next == LinkState::Resume
        {
            return Ok(Handled::Nothing);
        }
        // STAR#9000446952: on <1.83a disable U1/U2 while leaving them.
        if v.is_prior(Ip::Dwc3, rev::DWC3_183A)
            && next == LinkState::U0
            && matches!(self.link, LinkState::U1 | LinkState::U2)
        {
            let r: Dctl = self.regs.read(DCTL);
            let mask = Dctl(0)
                .with(Dctl::INITU2ENA, 1)
                .with(Dctl::ACCEPTU2ENA, 1)
                .with(Dctl::INITU1ENA, 1)
                .with(Dctl::ACCEPTU1ENA, 1)
                .0;
            if self.u1u2 == 0 {
                self.u1u2 = r.0 & mask;
            }
            self.dctl_write_safe(Dctl(r.0 & !mask));
        }
        let h = match next {
            LinkState::U0 if self.wakeup_armed || self.pending_wake != [0; 4] => {
                self.linksts_events(false)?;
                self.suspended = false;
                Handled::Resumed
            }
            // Linux compares the DSTS code with USB_SPEED_SUPER (5), which
            // only SuperSpeedPlus matches; kept.
            LinkState::U1 if self.dsts_speed == 5 => Handled::Suspended,
            LinkState::U2 | LinkState::U3 => Handled::Suspended,
            LinkState::Resume => Handled::Resumed,
            _ => Handled::Nothing,
        };
        self.link = next;
        Ok(h)
    }

    // ---- ep0 -------------------------------------------------------------

    fn write_ep0_trb<B: Barrier + ?Sized>(&mut self, hal: &B, idx: u8, t: &Trb) {
        let off = EP0_TRB + usize::from(idx & 1) * TRB_SIZE;
        let b = t.to_bytes();
        self.mem.write_bytes(off, &b[..12]);
        self.mem.sync_for_device(off, 12);
        hal.fence(Fence::DmaWrite);
        self.mem.write_u32_le(off + 12, t.ctrl.0);
        self.mem.sync_for_device(off + 12, 4);
    }

    fn read_ep0_trb(&self, idx: u8) -> Trb {
        let off = EP0_TRB + usize::from(idx & 1) * TRB_SIZE;
        self.mem.sync_for_cpu(off, TRB_SIZE);
        let mut b = [0u8; TRB_SIZE];
        self.mem.read_bytes(off, &mut b);
        Trb::from_bytes(&b)
    }

    /// `dwc3_ep0_prepare_one_trb()`.
    fn ep0_prepare_trb<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        ep: u8,
        addr: u64,
        len: u32,
        kind: TrbType,
        chain: bool,
    ) {
        let i = usize::from(ep & 1);
        let idx = self.ep0.enq[i];
        if chain {
            self.ep0.enq[i] = self.ep0.enq[i].wrapping_add(1) & 1;
        }
        let mut t = Trb::new(addr, len, kind);
        t.ctrl = t.ctrl.with(TrbCtrl::HWO, 1).with(TrbCtrl::ISP_IMI, 1);
        t.ctrl = if chain {
            t.ctrl.with(TrbCtrl::CHN, 1)
        } else {
            t.ctrl.with(TrbCtrl::IOC, 1).with(TrbCtrl::LST, 1)
        };
        self.write_ep0_trb(hal, idx, &t);
    }

    /// `dwc3_ep0_start_trans()`.
    async fn ep0_start_trans<H: Hal + ?Sized>(&mut self, hal: &H, ep: u8) -> Result<()> {
        let i = usize::from(ep & 1);
        if self.ep0.started[i] {
            return Ok(());
        }
        let trb = self.ep0_trb_addr();
        let d = self
            .command(hal, ep, EpCmd::StartTransfer { trb, param: 0 })
            .await?;
        self.control_started(ep, d.resource);
        Ok(())
    }

    fn control_started(&mut self, ep: u8, resource: u8) {
        let i = usize::from(ep & 1);
        self.ep0.started[i] = true;
        self.ep0.resource[i] = resource;
        self.ep0.next = Next::Complete;
    }

    /// `dwc3_ep0_out_start()`: a SETUP TRB pointing at itself, Start
    /// Transfer on ep0 OUT.
    async fn out_start<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let a = self.ep0_trb_addr();
        self.ep0_prepare_trb(hal, 0, a, 8, TrbType::ControlSetup, false);
        self.ep0_start_trans(hal, 0).await?;
        self.resume_stops(hal).await
    }

    /// `dwc3_ep0_stall_and_restart()`: stall ep0, drop the request in
    /// flight (reported to `lost` when it was the caller's), back to SETUP.
    async fn stall_and_restart<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        lost: &mut impl FnMut(Handled),
    ) -> Result<()> {
        self.ep0.started[1] = false;
        match self.command(hal, 0, EpCmd::SetStall).await {
            Ok(_) => {}
            Err(Error::Device(_)) => log!(hal, Error, "failed to set STALL on ep0"),
            Err(e) => return Err(e),
        }
        self.halted &= !0b11;
        self.ep0.delayed_status = false;
        self.ep0.awaiting = None;
        if let Some(r) = self.ep0.req.take()
            && r.owner == Owner::Caller
        {
            lost(Handled::Ep0Done(Ep0Done {
                actual: r.actual,
                status: if self.connected {
                    Status::ConnReset
                } else {
                    Status::Shutdown
                },
            }));
        }
        self.ep0.enq = [0; 2];
        self.ep0.phase = Ep0Phase::Setup;
        self.out_start(hal).await
    }

    /// `dwc3_ep0_end_control_data()`.
    async fn end_control_data<H: Hal + ?Sized>(&mut self, hal: &H, ep: u8) -> Result<()> {
        let i = usize::from(ep & 1);
        if !self.ep0.started[i] {
            return Ok(());
        }
        let cmd = EpCmd::EndTransfer {
            resource: self.ep0.resource[i],
            force: false,
            interrupt: true,
        };
        self.command(hal, ep, cmd).await?;
        self.ep0.resource[i] = 0;
        self.ep0.started[i] = false;
        Ok(())
    }

    /// `dwc3_ep0_reset_state()`.
    async fn ep0_reset_state<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        lost: &mut impl FnMut(Handled),
    ) -> Result<()> {
        if self.ep0.phase == Ep0Phase::Setup {
            if self.ep0.started[0] {
                return Ok(());
            }
            return self.stall_and_restart(hal, lost).await;
        }
        let dir = u8::from(self.ep0.expect_in);
        if self.ep0.phase == Ep0Phase::Data {
            self.end_control_data(hal, dir).await?;
        } else {
            self.end_control_data(hal, dir ^ 1).await?;
        }
        self.ep0.enq = [0; 2];
        self.stall_and_restart(hal, lost).await
    }

    /// `dwc3_ep0_interrupt()`.
    async fn ep0_event<H: Hal + ?Sized>(&mut self, hal: &H, e: &DepEvt) -> Result<Handled> {
        match e.kind {
            EpEvent::XferComplete => self.ep0_xfer_complete(hal, e).await,
            EpEvent::XferNotReady => self.ep0_xfer_not_ready(hal, e).await,
            EpEvent::CmdComplete => {
                // End Control Data settled CMDACT and retired its resource.
                // A later SETUP may already own this physical endpoint.
                Ok(Handled::Nothing)
            }
            EpEvent::XferInProgress | EpEvent::RxTxFifo | EpEvent::Stream => Ok(Handled::Nothing),
            EpEvent::Reserved(k) => {
                log!(hal, Error, "unknown endpoint event {k}");
                Ok(Handled::Nothing)
            }
        }
    }

    /// `dwc3_ep0_xfer_complete()`.
    async fn ep0_xfer_complete<H: Hal + ?Sized>(&mut self, hal: &H, e: &DepEvt) -> Result<Handled> {
        let i = usize::from(e.ep & 1);
        self.ep0.started[i] = false;
        self.ep0.resource[i] = 0;
        self.ep0.setup_pending = false;
        match self.ep0.phase {
            Ep0Phase::Setup => self.inspect_setup(hal).await,
            Ep0Phase::Data => self.complete_data(hal, e).await,
            Ep0Phase::Status => self.complete_status(hal).await,
        }
    }

    /// `dwc3_ep0_inspect_setup()`.
    async fn inspect_setup<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Handled> {
        self.mem.sync_for_cpu(EP0_TRB, 8);
        let mut b = [0u8; 8];
        self.mem.read_bytes(EP0_TRB, &mut b);
        let s = SetupPacket::from_bytes(&b);
        let mut lost = None;
        if !self.softconnect || !self.connected {
            self.stall_and_restart(hal, &mut |h| lost = Some(h)).await?;
            return Ok(lost.unwrap_or(Handled::Nothing));
        }
        self.ep0.setup = s;
        if s.length == 0 {
            self.ep0.three_stage = false;
            self.ep0.expect_in = false;
            self.ep0.next = Next::NrdyStatus;
        } else {
            self.ep0.three_stage = true;
            self.ep0.expect_in = s.is_in();
            self.ep0.next = Next::NrdyData;
        }
        let std = if s.kind() == ch9::TYPE_STANDARD {
            self.std_request(hal, s).await?
        } else {
            Std::Delegate(Delegated::Request)
        };
        match std {
            Std::Done => Ok(Handled::Nothing),
            Std::Data(req) => {
                self.ep0.phase = Ep0Phase::Data;
                self.do_control_data(hal, u8::from(self.ep0.expect_in), req)
                    .await?;
                Ok(Handled::Nothing)
            }
            Std::Delegate(kind) => {
                self.ep0.delayed_status = true;
                self.ep0.awaiting = Some(kind);
                Ok(Handled::Setup(Setup { packet: s, kind }))
            }
            Std::Stall => {
                self.stall_and_restart(hal, &mut |h| lost = Some(h)).await?;
                Ok(lost.unwrap_or(Handled::Nothing))
            }
        }
    }

    /// `dwc3_wIndex_to_dep()`: the physical endpoint `wIndex` names, if
    /// enabled.
    fn windex_to_ep(&self, windex: u16) -> Option<u8> {
        let ep = (((windex & 0x0f) as u8) << 1) | u8::from(windex & 0x80 != 0);
        (self.enabled & bit(ep) != 0).then_some(ep)
    }

    /// `dwc3_ep0_std_request()`.
    async fn std_request<H: Hal + ?Sized>(&mut self, hal: &H, s: SetupPacket) -> Result<Std> {
        Ok(match s.request {
            request::GET_STATUS => self.get_status(s),
            request::CLEAR_FEATURE => self.feature(hal, s, false).await?,
            request::SET_FEATURE => self.feature(hal, s, true).await?,
            request::SET_ADDRESS => {
                if s.value > 127 {
                    log!(hal, Error, "invalid device address {}", s.value);
                    return Ok(Std::Stall);
                }
                if self.usb == UsbState::Configured {
                    log!(hal, Error, "can't SetAddress() from Configured State");
                    return Ok(Std::Stall);
                }
                self.regs
                    .modify(DCFG, |d: Dcfg| d.with(Dcfg::DEVADDR, u32::from(s.value)));
                self.usb = if s.value != 0 {
                    UsbState::Address
                } else {
                    UsbState::Default
                };
                Std::Done
            }
            request::SET_CONFIGURATION => match self.usb {
                UsbState::Address => {
                    let r = self.start_config(hal, 2).await;
                    if r == Err(Error::Gone) {
                        return Err(Error::Gone);
                    }
                    hw::ignore(hal, Wait::EpCommand(0), r);
                    self.clear_tx_fifos()?;
                    Std::Delegate(Delegated::SetConfiguration(s.value as u8))
                }
                UsbState::Configured => Std::Delegate(Delegated::SetConfiguration(s.value as u8)),
                UsbState::Default | UsbState::NotAttached => Std::Stall,
            },
            request::SET_SEL => {
                if self.usb == UsbState::Default || s.length != 6 {
                    return Ok(Std::Stall);
                }
                // "this controller can't handle non-wMaxPacketSize aligned
                // transfers on the OUT direction, so we queue a request
                // for wMaxPacketSize instead."
                Std::Data(Ep0Req {
                    addr: self.mem.bus_addr().0 + SETUP_BUF as u64,
                    len: u32::from(self.ep0_mps).min(SETUP_BUF_SIZE as u32),
                    zero: false,
                    dir_in: false,
                    actual: 0,
                    owner: Owner::SetSel,
                })
            }
            request::SET_ISOCH_DELAY => {
                if s.index != 0 || s.length != 0 {
                    return Ok(Std::Stall);
                }
                self.isoch_delay = s.value;
                Std::Done
            }
            _ => Std::Delegate(Delegated::Request),
        })
    }

    /// `dwc3_ep0_handle_status()`.
    fn get_status(&mut self, s: SetupPacket) -> Std {
        if s.value != 0 {
            return Std::Stall;
        }
        let status: u16 = match s.recipient() {
            ch9::RECIP_DEVICE => {
                let mut st = u16::from(self.self_powered);
                if matches!(self.dsts_speed, 4 | 5) {
                    let d: Dctl = self.regs.read(DCTL);
                    if d.is_set(Dctl::INITU1ENA) {
                        st |= 1 << 2;
                    }
                    if d.is_set(Dctl::INITU2ENA) {
                        st |= 1 << 3;
                    }
                } else {
                    st |= u16::from(self.wakeup_armed) << 1;
                }
                st
            }
            ch9::RECIP_INTERFACE => return Std::Delegate(Delegated::Request),
            ch9::RECIP_ENDPOINT => {
                let Some(ep) = self.windex_to_ep(s.index) else {
                    return Std::Stall;
                };
                u16::from(self.halted & bit(ep) != 0)
            }
            _ => return Std::Stall,
        };
        self.mem.write_bytes(SETUP_BUF, &status.to_le_bytes());
        self.mem.sync_for_device(SETUP_BUF, 2);
        Std::Data(Ep0Req {
            addr: self.mem.bus_addr().0 + SETUP_BUF as u64,
            len: 2,
            zero: false,
            dir_in: true,
            actual: 0,
            owner: Owner::GetStatus,
        })
    }

    /// `dwc3_ep0_handle_feature()`.
    async fn feature<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: SetupPacket,
        set: bool,
    ) -> Result<Std> {
        Ok(match s.recipient() {
            ch9::RECIP_DEVICE => match s.value {
                feature::DEVICE_REMOTE_WAKEUP => {
                    if self.wakeup_configured {
                        self.wakeup_armed = set;
                        Std::Done
                    } else {
                        Std::Stall
                    }
                }
                feature::U1_ENABLE | feature::U2_ENABLE => {
                    let u1 = s.value == feature::U1_ENABLE;
                    let quirk = if u1 {
                        Quirks::DIS_U1_ENTRY
                    } else {
                        Quirks::DIS_U2_ENTRY
                    };
                    if self.usb != UsbState::Configured
                        || !matches!(self.dsts_speed, 4 | 5)
                        || (set && self.has(quirk))
                    {
                        Std::Stall
                    } else {
                        let f = if u1 { Dctl::INITU1ENA } else { Dctl::INITU2ENA };
                        self.regs.modify(DCTL, |d: Dctl| d.with(f, u32::from(set)));
                        Std::Done
                    }
                }
                feature::TEST_MODE => {
                    let sel = (s.index >> 8) as u8;
                    if s.index & 0xff != 0 || !set || !(1..=5).contains(&sel) {
                        Std::Stall
                    } else {
                        self.ep0.test_mode = Some(sel);
                        Std::Done
                    }
                }
                _ => Std::Stall,
            },
            ch9::RECIP_INTERFACE => {
                // USB_INTRF_FUNC_SUSPEND
                if s.value == 0 {
                    Std::Delegate(Delegated::Request)
                } else {
                    Std::Stall
                }
            }
            ch9::RECIP_ENDPOINT => {
                if s.value != feature::ENDPOINT_HALT {
                    return Ok(Std::Stall);
                }
                let Some(ep) = self.windex_to_ep(s.index) else {
                    return Ok(Std::Stall);
                };
                if !set && self.wedged & bit(ep) != 0 {
                    return Ok(Std::Done);
                }
                if ep <= 1 {
                    if set {
                        match self.command(hal, ep, EpCmd::SetStall).await {
                            Ok(_) => self.halted |= bit(ep),
                            Err(Error::Device(_)) => return Ok(Std::Stall),
                            Err(e) => return Err(e),
                        }
                    } else {
                        // "Don't issue CLEAR_STALL command to control
                        // endpoints."
                        self.halted &= !bit(ep);
                        self.wedged &= !bit(ep);
                    }
                    Std::Done
                } else {
                    Std::Delegate(Delegated::Halt { ep, set })
                }
            }
            _ => Std::Stall,
        })
    }

    /// `__dwc3_ep0_do_control_data()`.
    async fn do_control_data<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ep: u8,
        mut req: Ep0Req,
    ) -> Result<()> {
        req.dir_in = ep == 1;
        let mps = u32::from(self.ep0_mps).max(1);
        let bounce = self.mem.bus_addr().0 + BOUNCE as u64;
        if req.len == 0 {
            let l = if req.dir_in { 0 } else { mps };
            self.ep0_prepare_trb(hal, ep, bounce, l, TrbType::ControlData, false);
        } else if !req.len.is_multiple_of(mps) && ep == 0 {
            let rem = req.len % mps;
            self.ep0_prepare_trb(hal, ep, req.addr, req.len, TrbType::ControlData, true);
            self.ep0_prepare_trb(hal, ep, bounce, mps - rem, TrbType::ControlData, false);
        } else if req.len.is_multiple_of(mps) && req.zero {
            self.ep0_prepare_trb(hal, ep, req.addr, req.len, TrbType::ControlData, true);
            let l = if req.dir_in { 0 } else { mps };
            self.ep0_prepare_trb(hal, ep, bounce, l, TrbType::ControlData, false);
        } else {
            self.ep0_prepare_trb(hal, ep, req.addr, req.len, TrbType::ControlData, false);
        }
        self.ep0.req = Some(req);
        self.ep0_start_trans(hal, ep).await
    }

    /// `dwc3_ep0_start_control_status()`.
    async fn do_control_status<H: Hal + ?Sized>(&mut self, hal: &H, ep: u8) -> Result<()> {
        let kind = if self.ep0.three_stage {
            TrbType::ControlStatus3
        } else {
            TrbType::ControlStatus2
        };
        let a = self.ep0_trb_addr();
        self.ep0_prepare_trb(hal, ep, a, 0, kind, false);
        self.ep0_start_trans(hal, ep).await
    }

    /// `dwc3_ep0_send_delayed_status()`.
    async fn send_delayed_status<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let dir = u8::from(!self.ep0.expect_in);
        self.ep0.delayed_status = false;
        if self.ep0.phase != Ep0Phase::Status {
            return Ok(());
        }
        self.do_control_status(hal, dir).await
    }

    /// `dwc3_ep0_complete_data()`.
    async fn complete_data<H: Hal + ?Sized>(&mut self, hal: &H, e: &DepEvt) -> Result<Handled> {
        self.ep0.next = Next::NrdyStatus;
        let Some(mut r) = self.ep0.req else {
            return Ok(Handled::Nothing);
        };
        let trb = self.read_ep0_trb(0);
        // A preempting SETUP leaves a bounce or ZLP tail owned by the
        // device. XferComplete returned the entire data chain.
        let dir = usize::from(r.dir_in);
        if self.ep0.enq[dir] != 0 {
            let t1 = self.read_ep0_trb(1);
            let off = EP0_TRB + TRB_SIZE + 12;
            self.mem.write_u32_le(off, t1.ctrl.without(TrbCtrl::HWO).0);
            self.mem.sync_for_device(off, 4);
            self.ep0.enq[dir] = 0;
        }
        if trb.status() == TrbStatus::SetupPending {
            self.ep0.setup_pending = true;
            self.ep0.req = None;
            return Ok(if r.owner == Owner::Caller {
                Handled::Ep0Done(Ep0Done {
                    actual: r.actual,
                    status: Status::ConnReset,
                })
            } else {
                Handled::Nothing
            });
        }
        let transferred = r.len.saturating_sub(trb.length());
        r.actual = r.actual.saturating_add(transferred);
        self.ep0.req = Some(r);
        if e.ep & 1 == 1 && r.actual < r.len {
            let mut lost = None;
            self.stall_and_restart(hal, &mut |h| lost = Some(h)).await?;
            return Ok(lost.unwrap_or(Handled::Nothing));
        }
        self.ep0.req = None;
        Ok(match r.owner {
            Owner::Caller => Handled::Ep0Done(Ep0Done {
                actual: r.actual,
                status: Status::Ok,
            }),
            Owner::GetStatus => Handled::Nothing,
            Owner::SetSel => {
                self.set_sel_complete(hal).await?;
                Handled::Nothing
            }
        })
    }

    /// `dwc3_ep0_set_sel_cmpl()`.
    async fn set_sel_complete<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.mem.sync_for_cpu(SETUP_BUF, 6);
        let mut raw = [0u8; 6];
        self.mem.read_bytes(SETUP_BUF, &mut raw);
        let timing = SelTiming::from_bytes(&raw);
        self.sel = Some(timing);
        let dctl: Dctl = self.regs.read(DCTL);
        let param =
            timing.periodic_param(dctl.is_set(Dctl::INITU1ENA), dctl.is_set(Dctl::INITU2ENA));
        match self
            .generic_command(hal, dgcmd::SET_PERIODIC_PAR, param)
            .await
        {
            Ok(()) => Ok(()),
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                log!(hal, Warn, "SET_PERIODIC_PAR failed: {e}");
                Ok(())
            }
        }
    }

    /// `dwc3_ep0_complete_status()`.
    async fn complete_status<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<Handled> {
        self.ep0.req = None;
        if let Some(mode) = self.ep0.test_mode {
            // dwc3_gadget_set_test_mode()
            let d: Dctl = self.regs.read(DCTL);
            self.dctl_write_safe(d.with(Dctl::TSTCTRL, u32::from(mode)));
        }
        let trb = self.read_ep0_trb(0);
        if trb.status() == TrbStatus::SetupPending {
            self.ep0.setup_pending = true;
        }
        self.ep0.phase = Ep0Phase::Setup;
        self.out_start(hal).await?;
        Ok(Handled::Nothing)
    }

    /// `dwc3_ep0_xfernotready()`.
    async fn ep0_xfer_not_ready<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        e: &DepEvt,
    ) -> Result<Handled> {
        match e.control_phase() {
            DEPEVT_STATUS_CONTROL_DATA => {
                if !self.softconnect || !self.connected {
                    return Ok(Handled::Nothing);
                }
                // "unexpected direction for Data Phase"
                if u8::from(self.ep0.expect_in) != e.ep {
                    log!(hal, Error, "unexpected direction for Data Phase");
                    self.end_control_data(hal, u8::from(self.ep0.expect_in))
                        .await?;
                    let mut lost = None;
                    self.stall_and_restart(hal, &mut |h| lost = Some(h)).await?;
                    return Ok(lost.unwrap_or(Handled::Nothing));
                }
                Ok(Handled::Nothing)
            }
            DEPEVT_STATUS_CONTROL_STATUS => {
                if self.ep0.next != Next::NrdyStatus {
                    return Ok(Handled::Nothing);
                }
                if self.ep0.setup_pending {
                    let mut lost = None;
                    self.stall_and_restart(hal, &mut |h| lost = Some(h)).await?;
                    return Ok(lost.unwrap_or(Handled::Nothing));
                }
                self.ep0.phase = Ep0Phase::Status;
                if self.ep0.delayed_status {
                    return Ok(Handled::Nothing);
                }
                self.do_control_status(hal, e.ep).await?;
                Ok(Handled::Nothing)
            }
            _ => Ok(Handled::Nothing),
        }
    }

    /// Answer the [`Setup`] [`handle`](Self::handle) delegated (a gadget
    /// driver's `setup()` return plus the request it queues on ep0).
    pub async fn reply<H: Hal + ?Sized>(&mut self, hal: &H, reply: Reply) -> Result<()> {
        let Some(kind) = self.ep0.awaiting else {
            return Err(Invalid::Ep0Phase.into());
        };
        if reply == Reply::Stall {
            self.ep0.awaiting = None;
            return self.stall_and_restart(hal, &mut |_| {}).await;
        }
        let (seg, dir_in, zero) = match reply {
            Reply::In { data, zero } => (Some(data), true, zero),
            Reply::Out { buf } => (Some(buf), false, false),
            Reply::Status | Reply::Stall => (None, false, false),
        };
        match seg {
            Some(_) if !self.ep0.three_stage || dir_in != self.ep0.expect_in => {
                return Err(Invalid::Ep0Phase.into());
            }
            None if self.ep0.three_stage => return Err(Invalid::Ep0Phase.into()),
            _ => {}
        }
        if let Some(s) = seg
            && !dir_in
            && s.len < u32::from(self.ep0.setup.length)
        {
            return Err(Invalid::BufferTooSmall {
                need: usize::from(self.ep0.setup.length),
                have: s.len as usize,
            }
            .into());
        }
        if let Some(s) = seg
            && !self
                .info
                .hwparams
                .can_dma(s.addr.0, s.len.min(u32::from(self.ep0.setup.length)))
        {
            return Err(Invalid::DmaRange.into());
        }
        self.ep0.awaiting = None;
        self.delegated_success(kind);
        self.ep0.delayed_status = false;
        if let Some(s) = seg {
            let len = s.len.min(u32::from(self.ep0.setup.length));
            self.ep0.phase = Ep0Phase::Data;
            let req = Ep0Req {
                addr: s.addr.0,
                len,
                zero,
                dir_in,
                actual: 0,
                owner: Owner::Caller,
            };
            self.do_control_data(hal, u8::from(self.ep0.expect_in), req)
                .await
        } else if self.ep0.phase == Ep0Phase::Status {
            self.do_control_status(hal, 1).await
        } else {
            Ok(())
        }
    }

    /// What a successful delegated request changes here
    /// (`dwc3_ep0_set_config()` after the gadget driver's answer).
    fn delegated_success(&mut self, kind: Delegated) {
        if let Delegated::SetConfiguration(cfg) = kind {
            match self.usb {
                UsbState::Address if cfg != 0 => {
                    self.usb = UsbState::Configured;
                    // "Enable transition to U1/U2 state when nothing is
                    // pending from application."
                    let mut d: Dctl = self.regs.read(DCTL);
                    if !self.has(Quirks::DIS_U1_ENTRY) {
                        d = d.with(Dctl::ACCEPTU1ENA, 1);
                    }
                    if !self.has(Quirks::DIS_U2_ENTRY) {
                        d = d.with(Dctl::ACCEPTU2ENA, 1);
                    }
                    self.regs.write(DCTL, d);
                }
                UsbState::Configured if cfg == 0 => self.usb = UsbState::Address,
                _ => {}
            }
        }
    }

    // ---- non-control endpoints ------------------------------------------

    /// DALEPENA can legitimately be all ones on a 32-endpoint core.
    /// Confirm removal against the read-only core ID before failing.
    fn select_endpoints(&self, mask: u32, enabled: bool) -> Result<()> {
        let read = || {
            let v = self.regs.read(DALEPENA);
            if v == u32::MAX && self.regs.read(crate::regs::GSNPSID) == u32::MAX {
                return Err(Error::Gone);
            }
            Ok(v)
        };
        let old = read()?;
        let next = if enabled { old | mask } else { old & !mask };
        self.regs.write(DALEPENA, next);
        if (read()? ^ next) & mask != 0 {
            return Err(Fault::Protocol.into());
        }
        Ok(())
    }

    fn check_ep<D2: DmaBuffer, const N: usize>(&self, ep: &Endpoint<D2, N>) -> Result<u8> {
        let n = ep.number();
        if n <= 1
            || u32::from(n) >= self.num_eps()
            || self.info.props.reserved_endpoints & bit(n) != 0
            || self.offload.enabled & bit(n) != 0
        {
            return Err(Invalid::Endpoint(n).into());
        }
        Ok(n)
    }

    fn superspeed(&self) -> bool {
        matches!(self.speed, Some(Speed::Super | Speed::SuperPlus))
    }

    /// `__dwc3_gadget_ep_enable()` with `DWC3_DEPCFG_ACTION_INIT`: the TX
    /// FIFO resize (`tx-fifo-resize`), Set Endpoint Configuration (stream
    /// capable when the endpoint has streams), Set Transfer Resource,
    /// `DALEPENA`, the ring with its Link TRB, and for bulk and interrupt
    /// Start Transfer on a no-op TRB "so we can always rely on No Response
    /// Update Transfer". A stream endpoint's no-op transfer is ended at
    /// once (so the first real Start Transfer makes the controller send
    /// ERDY); its End Transfer completes through [`Endpoint::on_event`].
    /// An isochronous endpoint is not started: "Isochronous endpoints
    /// should NEVER be prestarted".
    pub async fn enable<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        if self.state != GadgetState::Connected || self.transition.is_some() {
            return Err(Invalid::WrongRole.into());
        }
        if self.enabled & bit(n) != 0 {
            return Err(Invalid::Endpoint(n).into());
        }
        if !self
            .info
            .hwparams
            .can_dma(ep.ring_addr().0, crate::wire::trb::RING_BYTES as u32)
        {
            return Err(Invalid::DmaRange.into());
        }
        ep.dma_limit = self.info.hwparams.dma_limit();
        self.resize_tx_fifo(n, ep.kind(), ep.max_burst(), ep.mult())?;
        let cfg = EpConfig {
            number: n,
            kind: ep.kind(),
            max_packet: ep.max_packet(),
            max_burst: ep.max_burst(),
            interval: ep.descriptor().interval,
            superspeed: self.superspeed(),
            full_speed: self.speed == Some(Speed::Full),
            streams: ep.has_streams(),
            action: ConfigAction::Init,
        };
        self.command(hal, n, EpCmd::SetEpConfig(cfg)).await?;
        if self.allocated & bit(n) == 0 {
            self.command(hal, n, EpCmd::SetTransferResource).await?;
            self.allocated |= bit(n);
        }
        self.select_endpoints(bit(n), true)?;
        self.enabled |= bit(n);
        self.halted &= !bit(n);
        self.wedged &= !bit(n);
        let bounce = self.mem.bus_addr().0 + BOUNCE as u64;
        ep.reset_ring(hal, bounce);
        ep.interval = cfg.service_interval();
        ep.high_speed = self.speed == Some(Speed::High);
        ep.stream_capable = cfg.streams && ep.kind() == EpType::Bulk;
        ep.mst = self.info.hwparams.mst_capable();
        if ep.kind() == EpType::Isochronous {
            return Ok(());
        }
        let trb = ep.trb_addr(0);
        let d = self
            .start_command(hal, ep, EpCmd::StartTransfer { trb, param: 0 })
            .await?;
        if d.status != CmdStatus::Ok {
            return Err(Fault::Command {
                ep: n,
                status: d.status,
            }
            .into());
        }
        ep.started = true;
        ep.resource = d.resource;
        if ep.stream_capable {
            // "issue a no-op TRB as normal, but end it immediately. As a
            // result, when the function driver queues the request, the
            // next START_TRANSFER command will cause the controller to
            // generate an ERDY to initiate the stream."
            self.stop_transfer(hal, ep).await?;
            // "All stream eps will reinitiate stream on NoStream
            // rejection", except IN endpoints of a core with
            // TXF_FLUSH_BYPASS, which restart by themselves.
            ep.force_restart_stream = !ep.is_in() || !self.info.hwparams.txf_flush_bypass();
        }
        Ok(())
    }

    /// `__dwc3_gadget_ep_disable()`: clear a stall, take the endpoint out
    /// of `DALEPENA`, end its transfer (`ForceRM`-less, no interrupt, then
    /// Linux's 1 ms) and give every request back [`Status::Shutdown`].
    /// The same retry rules as [`Self::flush`] apply.
    pub async fn disable<H, D2, F, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        complete: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Completion),
    {
        let n = self.check_ep(ep)?;
        self.prepare_flush(hal, ep).await?;
        if self.halted & bit(n) != 0 {
            let cpi = self.clear_pending_in(n, self.superspeed());
            let r = self
                .command(
                    hal,
                    n,
                    EpCmd::ClearStall {
                        clear_pending_in: cpi,
                    },
                )
                .await;
            r?;
            self.halted &= !bit(n);
            self.wedged &= !bit(n);
        }
        self.select_endpoints(bit(n), false)?;
        self.flush(hal, ep, complete).await?;
        self.enabled &= !bit(n);
        ep.enabled = false;
        Ok(())
    }

    /// Retain an issued Start Transfer through timeout or cancellation,
    /// so flush can recover the published ring's resource index.
    async fn start_command<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        cmd: EpCmd,
    ) -> Result<CmdDone> {
        let n = ep.number();
        self.submit(hal, n, cmd)?;
        ep.start_submitted = true;
        let bound = self.t().ep_cmd;
        let result = wait::until(hal, Wait::EpCommand(n), bound, || self.poll(n)).await?;
        ep.start_submitted = false;
        result
    }

    /// Collect a Start or Update Transfer [`kick`](Self::kick) left
    /// outstanding, waiting under [`Timeouts::ep_cmd`]. A command that
    /// finished with an error status is not an error here (the caller
    /// is about to end the transfer anyway).
    async fn settle_kick<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        if !ep.start_submitted && !ep.update_submitted {
            return Ok(());
        }
        let n = ep.number();
        let r = wait::until(hal, Wait::EpCommand(n), self.t().ep_cmd, || {
            self.poll_start(ep).transpose()
        })
        .await;
        match r {
            Ok(Ok(()) | Err(Error::Device(_))) => Ok(()),
            Ok(Err(e)) => Err(e),
            Err(w) => Err(w.into()),
        }
    }

    async fn prepare_flush<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = ep.number();
        if ep.end_pending {
            return Err(Invalid::CommandBusy(n).into());
        }
        self.settle_kick(hal, ep).await?;
        if ep.started || ep.flushing {
            self.check_silent_end(n)?;
        }
        Ok(())
    }

    /// `dwc3_remove_requests()`: end the transfer (no interrupt, 1 ms
    /// settle) and give every request back [`Status::Shutdown`]. For a bus
    /// reset or disconnect ([`Handled::Reset`], [`Handled::Disconnected`])
    /// and before [`disconnect`](Self::disconnect). On [`Invalid::Ep0Phase`]
    /// service EP0 until the next SETUP TRB is armed. On
    /// [`Invalid::CommandBusy`] dispatch pending End Transfer completions.
    /// Retry this operation after cancellation. Requests remain mapped
    /// through a command failure or timeout.
    pub async fn flush<H, D2, F, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        complete: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Completion),
    {
        let n = self.check_ep(ep)?;
        self.prepare_flush(hal, ep).await?;
        if ep.started || ep.flushing {
            ep.flushing = true;
            self.silent_end(hal, n, ep.resource, false).await?;
            ep.flushing = false;
            ep.started = false;
            ep.resource = 0;
        }
        ep.pending_request = false;
        ep.wait_transfer_complete = false;
        ep.giveback_all(Status::Shutdown, complete);
        Ok(())
    }

    /// `__dwc3_gadget_kick_transfer()` after [`Endpoint::queue`]: a No
    /// Response Update Transfer when the transfer is started (an Update
    /// Transfer that responds on an isochronous endpoint); Start Transfer
    /// at the first request's TRB when it is not, with the first
    /// request's stream id on a stream endpoint. Either is collected by
    /// the next kick or [`poll_start`](Self::poll_start). An isochronous
    /// endpoint is never started here: [`Kick::IsocStart`] asks for
    /// [`start_isoc`](Self::start_isoc), [`Kick::IsocWait`] waits for the
    /// controller's XferNotReady. Sync, no waiting.
    pub fn kick<B: Barrier + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &B,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<Kick> {
        let n = self.check_ep(ep)?;
        if !ep.enabled {
            return Err(Invalid::NotEnabled.into());
        }
        if ep.flushing {
            return Err(Invalid::CommandBusy(n).into());
        }
        if ep.end_pending {
            // Linux sets DWC3_EP_DELAY_START; the End Transfer completion
            // asks for the kick (EpUpdate::restart).
            return Ok(Kick::Idle);
        }
        if ep.start_submitted || ep.update_submitted {
            match self.poll_start(ep)? {
                Some(()) => {}
                None => return Err(Invalid::CommandBusy(n).into()),
            }
        }
        let isoc = ep.kind() == EpType::Isochronous;
        if ep.started {
            if ep.wait_transfer_complete {
                // DWC3_EP_WAIT_TRANSFER_COMPLETE: the stream's transfer
                // ends with its LST TRB; nothing is added to it.
                return Ok(Kick::Idle);
            }
            let s = self.submit(
                hal,
                n,
                EpCmd::UpdateTransfer {
                    resource: ep.resource,
                    isochronous: isoc,
                },
            )?;
            ep.update_submitted = s == Submitted::Pending;
            ep.mark_stream_wait();
            return Ok(Kick::Updated);
        }
        if isoc {
            // "Isochronous endpoints should NEVER be prestarted."
            return Ok(if ep.pending_request && ep.in_flight() > 0 {
                Kick::IsocStart
            } else {
                Kick::IsocWait
            });
        }
        if ep.in_flight() == 0 {
            return Ok(Kick::Idle);
        }
        let trb = ep.start_trb();
        let param = if ep.stream_capable {
            ep.head_stream()
        } else {
            0
        };
        self.submit(hal, n, EpCmd::StartTransfer { trb, param })?;
        ep.start_submitted = true;
        ep.mark_stream_wait();
        Ok(Kick::Starting)
    }

    /// Collect a Start (or responding Update) Transfer [`kick`](Self::kick)
    /// issued: `Some(())` once done (a started endpoint has its resource
    /// index), `None` while still active.
    pub fn poll_start<D2: DmaBuffer, const N: usize>(
        &mut self,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<Option<()>> {
        if !ep.start_submitted && !ep.update_submitted {
            return Ok(Some(()));
        }
        match self.poll(ep.number()) {
            None => Ok(None),
            Some(Err(e)) => {
                ep.start_submitted = false;
                ep.start_superseded = false;
                ep.update_submitted = false;
                Err(e)
            }
            Some(Ok(d)) => {
                let starting = ep.start_submitted && !ep.start_superseded;
                ep.start_submitted = false;
                ep.start_superseded = false;
                ep.update_submitted = false;
                if d.status != CmdStatus::Ok {
                    return Err(Fault::Command {
                        ep: d.ep,
                        status: d.status,
                    }
                    .into());
                }
                if starting && d.kind == DEPCMD_STARTTRANSFER {
                    ep.resource = d.resource;
                    ep.started = true;
                }
                Ok(Some(()))
            }
        }
    }

    /// `dwc3_gadget_ep_dequeue()` for a started request: End Transfer with
    /// an interrupt, every started request cancelled
    /// ([`Status::ConnReset`]); they come back through
    /// [`Endpoint::on_event`] when the End Transfer completes. While EP0
    /// may block the command it is parked in [`Self::delayed_stops`].
    /// After a failed or interrupted poll call [`Self::resume_stops`].
    /// For an idle ring [`Invalid::NotStarted`] leaves the request
    /// queued. Use [`Self::flush`] to release an idle ring.
    pub async fn dequeue<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        cookie: u32,
    ) -> Result<()> {
        if !ep.contains(cookie) {
            return Err(Invalid::NoSuchRequest.into());
        }
        self.begin_stop(hal, ep).await?;
        if !ep.end_pending {
            return Err(Invalid::NotStarted.into());
        }
        ep.cancel_all(Status::ConnReset);
        self.resume_stops(hal).await
    }

    /// `dwc3_stop_active_transfer(dep, false, true)`: End Transfer with an
    /// interrupt when a transfer is started and none is ending; its
    /// completion comes through [`Endpoint::on_event`]. For an isochronous
    /// endpoint whose ring ran dry ([`EpUpdate::end_transfer`](crate::ep::EpUpdate)).
    pub async fn end_transfer<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        self.stop_transfer(hal, ep).await
    }

    /// `dwc3_stop_active_transfer(dep, false, true)`.
    async fn stop_transfer<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        self.begin_stop(hal, ep).await?;
        self.resume_stops(hal).await
    }

    async fn begin_stop<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        if ep.flushing {
            return Err(Invalid::CommandBusy(n).into());
        }
        self.settle_kick(hal, ep).await?;
        if ep.started && !ep.end_pending {
            self.queue_stop(ep);
        }
        Ok(())
    }

    /// `__dwc3_stop_active_transfer(dep, false, true)`: End Transfer with
    /// `CMDIOC` on the endpoint's resource index, whether or not a
    /// transfer is started (the isochronous Bus Expiry path ends what the
    /// failed Start Transfers left).
    async fn end_with_interrupt<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        self.queue_stop(ep);
        self.resume_stops(hal).await
    }

    // ---- isochronous -----------------------------------------------------

    /// `__dwc3_gadget_start_isoc()`, after an XferNotReady
    /// ([`EpUpdate::start_isoc`](crate::ep::EpUpdate)) or a
    /// [`Kick::IsocStart`]: bring the event's frame number up to date with
    /// `DSTS.SOFFN` (high speed and up, `bInterval` ≤ 14), then Start
    /// Transfer up to [`Retries::isoc_start`] intervals further into the
    /// future while the controller answers Bus Expiry; after the last, End
    /// Transfer and wait for the next XferNotReady. On DWC_usb31 1.70a and
    /// earlier at USB 2 speeds an IN endpoint first finds the frame
    /// number's bits 15:14 by experiment (STAR 9001202023,
    /// `dwc3_gadget_start_isoc_quirk()`, unless
    /// [`Quirks::DIS_START_TRANSFER`]). A Start Transfer failing otherwise
    /// gives the requests back [`Status::ConnReset`] through `complete`
    /// and reports the failure.
    pub async fn start_isoc<H, D2, F, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        complete: &mut F,
    ) -> Result<IsocStart>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Completion),
    {
        self.check_ep(ep)?;
        if ep.kind() != EpType::Isochronous {
            return Err(Invalid::EndpointType.into());
        }
        // "During a device-initiated disconnect, a late xferNotReady event
        // can be generated ... Ignore it". A started (or ending) transfer
        // is not started again.
        if !self.connected || !ep.enabled || ep.started || ep.end_pending {
            return Ok(IsocStart::Ignored);
        }
        if ep.in_flight() == 0 {
            ep.pending_request = true;
            return Ok(IsocStart::NoRequests);
        }
        let v = self.info.version;
        if !self.has(Quirks::DIS_START_TRANSFER)
            && (v.is_prior(Ip::Dwc31, rev::DWC31_170A)
                || v.type_is_within(
                    Ip::Dwc31,
                    rev::DWC31_170A,
                    rev::VERSIONTYPE_EA01,
                    rev::VERSIONTYPE_EA06,
                ))
            && self.usb2_speed()
            && ep.is_in()
        {
            return self.start_isoc_quirk(hal, ep, complete).await;
        }
        let b_interval = ep.descriptor().interval;
        if b_interval <= 14
            && matches!(
                self.speed,
                Some(Speed::High | Speed::Super | Speed::SuperPlus)
            )
        {
            ep.frame_number = isoc::refresh_frame(ep.frame_number, u32::from(self.frame()?));
        }
        for i in 0..self.info.retries.isoc_start {
            let ahead = isoc::future_interval(i, b_interval);
            ep.frame_number = isoc::align_frame(ep.frame_number, ep.interval, ahead);
            if self.start_isoc_transfer(hal, ep, complete).await? {
                return Ok(IsocStart::Started {
                    frame: ep.frame_number as u16,
                });
            }
        }
        // "After a number of unsuccessful start attempts due to bus-expiry
        // status, issue END_TRANSFER command and retry on the next
        // XferNotReady event."
        self.end_with_interrupt(hal, ep).await?;
        Ok(IsocStart::Retry)
    }

    /// `__dwc3_gadget_kick_transfer()` starting an isochronous transfer at
    /// `ep.frame_number`: `Ok(true)` started, `Ok(false)` Bus Expiry.
    async fn start_isoc_transfer<H, D2, F, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        complete: &mut F,
    ) -> Result<bool>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Completion),
    {
        let n = ep.number();
        let cmd = EpCmd::StartTransfer {
            trb: ep.start_trb(),
            param: ep.frame_number as u16,
        };
        let d = self.start_command(hal, ep, cmd).await?;
        ep.resource = d.resource;
        match d.status {
            CmdStatus::Ok => {
                ep.started = true;
                ep.pending_request = false;
                Ok(true)
            }
            CmdStatus::BusExpiry => Ok(false),
            status => {
                // "dwc3_stop_active_transfer(); move every started request
                // to the cancelled list; give them back" (nothing started,
                // so no End Transfer is pending).
                ep.cancel_all(Status::ConnReset);
                ep.giveback_cancelled(complete);
                Err(Fault::Command { ep: n, status }.into())
            }
        }
    }

    /// `dwc3_gadget_start_isoc_quirk()` (STAR 9001202023): Start Transfer
    /// on the bounce buffer with bits 15:14 = `'b00`, then `'b01`; a test
    /// that passes is ended and the next XferNotReady continues; once both
    /// are known, the right bits start the real transfer.
    async fn start_isoc_quirk<H, D2, F, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        complete: &mut F,
    ) -> Result<IsocStart>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Completion),
    {
        let bounce = self.mem.bus_addr().0 + BOUNCE as u64;
        let mut last_ok = true;
        while ep.combo < 2 {
            let f = isoc::quirk_frame(ep.frame_number, ep.combo, ep.interval);
            let cmd = EpCmd::StartTransfer {
                trb: bounce,
                param: f as u16,
            };
            let d = self.start_command(hal, ep, cmd).await?;
            ep.resource = d.resource;
            let ok = d.status == CmdStatus::Ok;
            // "Redo if some other failure beside bus-expiry is received".
            if !ok && d.status != CmdStatus::BusExpiry {
                ep.test0_ok = false;
                ep.combo = 0;
                return Ok(IsocStart::Retry);
            }
            if ep.combo == 0 {
                ep.test0_ok = ok;
            }
            ep.combo += 1;
            last_ok = ok;
            if ok {
                // "End the transfer if the START_TRANSFER command is
                // successful to wait for the next XferNotReady to test the
                // command again".
                ep.started = true;
                self.stop_transfer(hal, ep).await?;
                return Ok(IsocStart::Retry);
            }
        }
        let combo = isoc::quirk_combo(ep.test0_ok, last_ok);
        ep.frame_number = isoc::quirk_frame(ep.frame_number, combo, ep.interval);
        ep.test0_ok = false;
        ep.combo = 0;
        if self.start_isoc_transfer(hal, ep, complete).await? {
            Ok(IsocStart::Started {
                frame: ep.frame_number as u16,
            })
        } else {
            Ok(IsocStart::Retry)
        }
    }

    // ---- streams ---------------------------------------------------------

    /// `dwc3_nostream_work()`, [`Timeouts::nostream_restart`] after an
    /// [`EpUpdate::nostream`](crate::ep::EpUpdate): unless the host primed
    /// the stream meanwhile (or the NoStream was the one End Transfer
    /// causes, or no stream transfer is waiting to complete on a core
    /// without multi-stream transfers), force the stream to restart:
    /// `DGCMD` Set Endpoint Prime on DWC_usb32 1.00a and later, otherwise
    /// End Transfer, whose completion asks for the restarting
    /// [`kick`](Self::kick) ([`EpUpdate::restart`](crate::ep::EpUpdate)).
    pub async fn restart_stream<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        if !ep.stream_capable
            || ep.stream_primed
            || ep.ignore_next_nostream
            || (!ep.mst && !ep.wait_transfer_complete)
        {
            ep.ignore_next_nostream = false;
            return Ok(());
        }
        // "force to reinitiate the stream until the host is ready instead
        // of waiting for the host to prime the endpoint."
        if self.v().is_within(Ip::Dwc32, rev::DWC32_100A, rev::ANY) {
            let r = self
                .generic_command(hal, dgcmd::SET_ENDPOINT_PRIME, u32::from(n))
                .await;
            if r == Err(Error::Gone) {
                return Err(Error::Gone);
            }
            hw::ignore(hal, Wait::GenericCommand, r);
            ep.ignore_next_nostream = false;
            return Ok(());
        }
        self.stop_transfer(hal, ep).await
    }

    // ---- TX FIFOs ----------------------------------------------------------

    fn txfifosiz0(&self) -> Result<u32> {
        let r: u32 = self.regs.read(GTXFIFOSIZ.at(0, 4));
        if r == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(r)
    }

    fn fifo_sizing(&self) -> (u32, bool) {
        let v = self.v();
        (
            self.info.hwparams.mdwidth(v.ip),
            v.is_prior(Ip::Dwc3, rev::DWC3_290A),
        )
    }

    /// `dwc3_gadget_check_config()`: with `tx-fifo-resize`, can a
    /// configuration with `in_eps` IN endpoints give each a packet's TX
    /// FIFO? Remembers the largest count (`dwc->max_cfg_eps`), which the
    /// resizing reserves room for. The caller (the composite layer) asks
    /// before it binds a configuration.
    pub fn check_config(&mut self, in_eps: u32) -> Result<()> {
        if !self.has(Quirks::TX_FIFO_RESIZE) || in_eps <= self.max_cfg_eps {
            return Ok(());
        }
        let (mdwidth, prior) = self.fifo_sizing();
        if let Some(have) = self.fixed_limit(mdwidth)? {
            let depth = self.txfifosiz0()?
                & if self.v().is_ip(Ip::Dwc3) {
                    fifo::TXFDEP_DWC3
                } else {
                    fifo::TXFDEP_DWC31
                };
            let single =
                fifo::fixed_words(mdwidth, EpType::Bulk, 1, false).ok_or(Invalid::EndpointType)?;
            let need = depth.saturating_add(in_eps.saturating_mul(single));
            if need >= have {
                return Err(Invalid::TxFifo { need, have }.into());
            }
            self.max_cfg_eps = in_eps;
            return Ok(());
        }
        self.max_cfg_eps = in_eps;
        let have = fifo::ram_depth(&self.info.hwparams, self.txfifosiz0()?);
        if fifo::fits(have, mdwidth, prior, in_eps) {
            Ok(())
        } else {
            let need = fifo::tx_fifo_size(mdwidth, in_eps, prior).saturating_add(in_eps);
            Err(Invalid::TxFifo { need, have }.into())
        }
    }

    /// `dwc3_gadget_clear_tx_fifos()` (SET_CONFIGURATION in the Address
    /// state): ep0 IN's FIFO stays, every other IN endpoint's is zeroed
    /// (keeping `TXFRAMNUM` on DWC_usb31+).
    fn clear_tx_fifos(&mut self) -> Result<()> {
        if !self.has(Quirks::TX_FIFO_RESIZE) {
            return Ok(());
        }
        let dwc3 = self.v().is_ip(Ip::Dwc3);
        let size = self.txfifosiz0()?;
        self.last_fifo_depth = size
            & if dwc3 {
                fifo::TXFDEP_DWC3
            } else {
                fifo::TXFDEP_DWC31
            };
        let top = self.num_eps().min(32) as usize;
        for num in (3..top).step_by(2) {
            let r = GTXFIFOSIZ.at(num >> 1, 4);
            // "Don't change TXFRAMNUM on usb31 version"
            let v = if dwc3 {
                0
            } else {
                let cur: u32 = self.regs.read(r);
                if cur == u32::MAX {
                    return Err(Error::Gone);
                }
                cur & fifo::TXFRAMNUM
            };
            self.regs.write(r, v);
        }
        self.fifo_resized = 0;
        self.num_ep_resized = 0;
        Ok(())
    }

    /// `dwc3_gadget_resize_tx_fifos()`: an IN endpoint other than ep0, not
    /// yet resized, gets room for its burst (SuperSpeed), its `mult`
    /// (high-speed isochronous) or two packets (bulk at USB 2 speeds), at
    /// most [`Properties::tx_fifo_max_num`], after one packet is reserved
    /// for every IN endpoint still to come.
    fn resize_tx_fifo(&mut self, n: u8, kind: EpType, max_burst: u8, mult: u8) -> Result<()> {
        if !self.has(Quirks::TX_FIFO_RESIZE)
            || n & 1 == 0
            || n <= 1
            || self.fifo_resized & bit(n) != 0
        {
            return Ok(());
        }
        let r0 = self.txfifosiz0()?;
        let ram = fifo::ram_depth(&self.info.hwparams, r0);
        let (mdwidth, prior) = self.fifo_sizing();
        if let Some(have) = self.fixed_limit(mdwidth)? {
            let words = fifo::fixed_words(mdwidth, kind, max_burst, self.v().is_ip(Ip::Dwc31))
                .ok_or(Invalid::EndpointType)?;
            let used = self.last_fifo_depth;
            let (reg, last) = fifo::place_fixed(r0, used, words, have).ok_or(Invalid::TxFifo {
                need: used.saturating_add(words),
                have,
            })?;
            self.assign_fifo(n, reg, last);
            return Ok(());
        }
        let want = fifo::num_fifos(
            self.speed,
            kind,
            max_burst,
            mult,
            self.info.props.tx_fifo_max_num,
        );
        let one = fifo::tx_fifo_size(mdwidth, 1, prior);
        let budget = fifo::FifoBudget {
            ram_depth: ram,
            fifo: one,
            unsized_eps: self.max_cfg_eps.saturating_sub(self.num_ep_resized),
            last_depth: self.last_fifo_depth,
            fifo0_start: r0 & fifo::TXFSTADDR,
            dwc3: self.v().is_ip(Ip::Dwc3),
        };
        let Some((reg, last)) = budget.resize(want) else {
            return Err(Invalid::TxFifo {
                need: self.last_fifo_depth.saturating_add(one + 1),
                have: ram,
            }
            .into());
        };
        self.assign_fifo(n, reg, last);
        Ok(())
    }

    fn fixed_limit(&self, mdwidth: u32) -> Result<Option<u32>> {
        let bytes = self.info.props.tx_fifo_bytes;
        if bytes == 0 {
            return Ok(None);
        }
        if mdwidth == 0 || !mdwidth.is_multiple_of(8) {
            return Err(Invalid::TxFifo { need: 1, have: 0 }.into());
        }
        Ok(Some(bytes.div_ceil(mdwidth >> 3)))
    }

    fn assign_fifo(&mut self, n: u8, reg: u32, last: u32) {
        self.regs.write(GTXFIFOSIZ.at(usize::from(n >> 1), 4), reg);
        self.last_fifo_depth = last;
        self.fifo_resized |= bit(n);
        self.num_ep_resized += 1;
    }

    /// `__dwc3_gadget_ep_set_halt(dep, 1, protocol)`: stall the endpoint.
    /// Without `protocol` (the function driver asking), refused while a
    /// transfer is in flight (`-EAGAIN`); never on an isochronous endpoint
    /// (`-EINVAL`).
    pub async fn set_halt<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        protocol: bool,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        if ep.kind() == EpType::Isochronous {
            return Err(Invalid::EndpointType.into());
        }
        if !protocol && ep.in_flight() > 0 {
            return Err(Invalid::TransferInFlight.into());
        }
        self.command(hal, n, EpCmd::SetStall).await?;
        self.halted |= bit(n);
        Ok(())
    }

    /// `usb_ep_set_wedge()`: halt, and ignore CLEAR_FEATURE(HALT) from the
    /// host until the function driver clears it.
    pub async fn set_wedge<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        self.set_halt(hal, ep, true).await?;
        self.wedged |= bit(n);
        Ok(())
    }

    /// `__dwc3_gadget_ep_set_halt(dep, 0, protocol)`: end the transfer
    /// (requests on the ring are cancelled with [`Status::Stalled`]); when
    /// that End Transfer is still completing the Clear Stall waits for it
    /// ([`ClearHalt::Pending`]). A protocol clear of a wedged endpoint
    /// leaves it halted.
    pub async fn clear_halt<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
        protocol: bool,
    ) -> Result<ClearHalt> {
        let n = self.check_ep(ep)?;
        if ep.kind() == EpType::Isochronous {
            return Err(Invalid::EndpointType.into());
        }
        if protocol && self.wedged & bit(n) != 0 {
            return Ok(ClearHalt::Wedged);
        }
        self.begin_stop(hal, ep).await?;
        if ep.end_pending {
            ep.cancel_all(Status::Stalled);
            ep.pending_clear_stall = true;
            self.resume_stops(hal).await?;
            return Ok(ClearHalt::Pending);
        }
        self.finish_clear_halt(hal, ep).await?;
        Ok(ClearHalt::Done)
    }

    /// The Clear Stall a [`ClearHalt::Pending`] deferred
    /// (`dwc3_gadget_endpoint_command_complete()`'s
    /// `DWC3_EP_PENDING_CLEAR_STALL`).
    pub async fn finish_clear_halt<H: Hal + ?Sized, D2: DmaBuffer, const N: usize>(
        &mut self,
        hal: &H,
        ep: &mut Endpoint<D2, N>,
    ) -> Result<()> {
        let n = self.check_ep(ep)?;
        let ss = matches!(self.speed, Some(Speed::Super | Speed::SuperPlus));
        let cpi = self.clear_pending_in(n, ss);
        self.command(
            hal,
            n,
            EpCmd::ClearStall {
                clear_pending_in: cpi,
            },
        )
        .await?;
        self.halted &= !bit(n);
        self.wedged &= !bit(n);
        Ok(())
    }

    /// Give ep0's memory back.
    pub fn into_buffer(self) -> D {
        self.mem
    }

    /// The register handle.
    pub const fn regs(&self) -> &M {
        &self.regs
    }
}

/// What `dwc3_ep0_std_request()` decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Std {
    /// Handled; the status stage follows.
    Done,
    /// A data stage the driver answers itself.
    Data(Ep0Req),
    /// The caller answers.
    Delegate(Delegated),
    /// Refused.
    Stall,
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn guard_restores() {
        let mut g = PhyGuard::default();
        assert_eq!(g.enter(0x140 | 1), Some(1));
        assert_eq!(g.enter(1), None);
        assert_eq!(g.exit(1), None);
        assert_eq!(g.exit(1), Some(0x141));
        assert_eq!(g.exit(1), None);
        let mut g = PhyGuard::default();
        assert_eq!(g.enter(0), None);
        assert_eq!(g.exit(0), None);
    }

    proptest! {
        /// Balanced brackets put back exactly the bits they took, whatever
        /// else changed meanwhile.
        #[test]
        fn guard_balanced(reg: u32, other: u32, depth in 1u8..8) {
            let mut g = PhyGuard::default();
            let first = g.enter(reg);
            let cur = first.unwrap_or(reg);
            prop_assert_eq!(cur & PhyGuard::BITS, 0);
            for _ in 1..depth { prop_assert_eq!(g.enter(cur), None); }
            let mid = (cur & PhyGuard::BITS) | (other & !PhyGuard::BITS);
            for _ in 1..depth { prop_assert_eq!(g.exit(mid), None); }
            let last = g.exit(mid);
            let fin = last.unwrap_or(mid);
            prop_assert_eq!(fin & PhyGuard::BITS, reg & PhyGuard::BITS);
            prop_assert_eq!(fin & !PhyGuard::BITS, other & !PhyGuard::BITS);
            prop_assert_eq!(g.depth(), 0);
        }
    }
}
