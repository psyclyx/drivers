//! The control path: [`Config`] (Linux's table row, timeouts and retry
//! count), the link [`State`], and [`Controller`]: the reset and ready
//! handshake (`mei_start()`, `mei_reset()`, `mei_me_hw_reset()`,
//! `mei_me_hw_start()`), the HBM handshake through enumeration, the sync
//! receive step ([`Controller::poll`], the body of
//! `mei_me_irq_thread_handler()`), the sync per-connection operations
//! (`*_start`, [`write`](Controller::write)) and their `async` wrappers,
//! D0i3, and stop.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `mei_me_dev_init()` (no I/O) |
//! | [`Controller::init_pci`] | `mei_me_hw_config()`'s `HFS_1` read, `mei_me_fw_status()` |
//! | [`Controller::start`] | `mei_start()`: `mei_hw_config()`, the `mei_reset()` loop, `mei_hbm_start_wait()`, the version check, then the enumeration the irq thread finishes |
//! | [`Controller::reset`] | `mei_reset_work()` / `mei_restart()` |
//! | [`Controller::stop`] | `mei_stop()` |
//! | [`Controller::poll`] | `__mei_me_irq_thread_handler()` + `mei_irq_read_handler()` for one message |
//! | [`Controller::open`] / [`close`](Controller::close) | `mei_cl_link()` / `mei_cl_unlink()` |
//! | [`Controller::connect_start`] / [`connect`](Controller::connect) | `mei_cl_connect()` |
//! | [`Controller::disconnect_start`] / [`disconnect`](Controller::disconnect) | `mei_cl_disconnect()` |
//! | [`Controller::disconnect_reply`] | `mei_cl_irq_disconnect_rsp()` |
//! | [`Controller::read_start`] / [`recv`](Controller::recv) | `mei_cl_read_start()` + `mei_cl_irq_read_msg()` |
//! | [`Controller::write`] / [`send`](Controller::send) | `mei_cl_write()` / `mei_cl_irq_write()` |
//! | [`Controller::notify_start`] | `mei_cl_notify_request()` |
//! | [`Controller::d0i3_enter`] / [`d0i3_exit`](Controller::d0i3_exit) | `mei_me_d0i3_enter_sync()` / `mei_me_d0i3_exit_sync()` |

use hw::pci::PciKey;
use hw::time::{ms, s};
use hw::wait::{self, Bound, Paced};
use hw::{Diag, Mmio, PciConfig, Sleep, lifecycle, log};

use crate::client::{ConnEvent, ConnState, Connection, Fragment, Rx};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::hbm::{BusEvent, ClientEvent, ClientEventKind, Event, Hbm, HbmState, MeClients};
use crate::link;
use crate::quirks::{self, Board};
use crate::regs::{D0i3c, H_CSR, H_D0I3C, Hcsr, ME_TRC, MeCsr};
use crate::wire::addr::AddrMap;
use crate::wire::ext;
use crate::wire::fw_status::{FwStatus, Hfs1};
use crate::wire::hbm::{Features, Message, Request, Version, cap};
use crate::wire::hdr::{MEI_RD_MSG_BUF_SIZE, MEI_SLOT_SIZE, MsgHdr, hbm2slots, plan_chunk};
use crate::wire::uuid::Uuid;

/// Every bounded wait, with Linux's values (`hw.h`, `mei_device_init()`).
///
/// Linux waits on interrupts; here every wait polls, and `poll` is how
/// long a sleep may last between looks (a sleep may end early on an
/// interrupt, so it is a latency bound, not a schedule).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MEI_HW_READY_TIMEOUT` (2 s): the ME ready after a link reset.
    pub hw_ready: Bound,
    /// `MEI_HBM_TIMEOUT` (1 s): the version response.
    pub hbm: Bound,
    /// The rest of the handshake: `MEI_CLIENTS_INIT_TIMEOUT` (15) ticks of
    /// `MEI_STALL_TIMER_FREQ` (2 s), 30 s.
    pub client_init: Bound,
    /// `MEI_CL_CONNECT_TIMEOUT` (15 s): a connect or disconnect answer.
    pub cl_connect: Bound,
    /// `MEI_PGI_TIMEOUT` (1 s): the PGI entry response.
    pub pgi: Bound,
    /// `MEI_D0I3_TIMEOUT` (5 s): a D0i3 change.
    pub d0i3: Bound,
    /// A whole message out (credit and host buffer), `send`:
    /// `MKHI_SEND_MAX_TIMEOUT_MSEC` (4 s; Linux's generic send has none).
    pub send: Bound,
    /// A whole message in, `recv`: `MKHI_RCV_TIMEOUT` (500 ms; Linux's
    /// generic receive has none).
    pub recv: Bound,
}

impl Timeouts {
    /// The Linux values, polled every millisecond.
    pub const LINUX: Self = Self {
        hw_ready: Bound::new(s(2), ms(1)),
        hbm: Bound::new(s(1), ms(1)),
        client_init: Bound::new(s(30), ms(1)),
        cl_connect: Bound::new(s(15), ms(1)),
        pgi: Bound::new(s(1), ms(1)),
        d0i3: Bound::new(s(5), ms(1)),
        send: Bound::new(ms(4000), ms(1)),
        recv: Bound::new(ms(500), ms(1)),
    };
}

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `MEI_MAX_CONSEC_RESET` (3): link resets in a row before the device
    /// is disabled.
    pub consec_reset: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { consec_reset: 3 };
}

/// The configuration a [`Controller`] is attached with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What the function is.
    pub key: PciKey,
    /// Its `struct mei_cfg` row.
    pub board: Board,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// Enable the device's interrupts (`H_IE`). Linux polls instead when
    /// it has no IRQ (`mei_me_hw_use_polling()`); either way this driver
    /// only reads `H_CSR` from [`Controller::poll`] and
    /// [`IrqHandle::take_irq`].
    pub interrupts: bool,
    /// The `HBM_CAP_*` bits asked for when the ME speaks HBM 2.2. Linux
    /// asks for `VT`, `CD` and `GSC` as the version allows; client DMA
    /// and GSC headers are not implemented, so the default asks for `VT`.
    pub capabilities: u8,
}

impl Config {
    /// Linux's defaults for a device in `mei_me_pci_tbl`; `None` when the
    /// table does not bind it. Callers write
    /// `Config::for_pci(PciKey::read_from(&cfg))`, then check
    /// [`Board::excluded_by`] against function 0's configuration space.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        Some(Self::with_board(key, quirks::board_for(key)?))
    }

    /// Linux's defaults for `board`.
    #[must_use]
    pub const fn with_board(key: PciKey, board: Board) -> Self {
        Self {
            key,
            board,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            interrupts: true,
            capabilities: cap::VT,
        }
    }
}

impl Board {
    /// `mei_me_quirk_probe()`: does PCI function 0 of the device's slot
    /// (`fn0`) report a firmware this board must not drive ("Device doesn't
    /// have valid ME Interface")? Linux reads function 0 because only it
    /// carries the SKU bits.
    #[must_use]
    pub fn excluded_by<C: PciConfig + ?Sized>(&self, fn0: &C) -> bool {
        use crate::regs::cfg::{PCI_CFG_HFS_1, PCI_CFG_HFS_2, PCI_CFG_HFS_3};
        self.probe.excludes(
            fn0.read32(PCI_CFG_HFS_1),
            fn0.read32(PCI_CFG_HFS_2),
            fn0.read32(PCI_CFG_HFS_3),
        )
    }
}

/// `enum mei_dev_state`, as the link goes through it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// `MEI_DEV_RESETTING`: link reset and the ready handshake.
    Resetting,
    /// `MEI_DEV_INIT_CLIENTS`: the HBM handshake.
    InitClients,
    /// `MEI_DEV_ENABLED`: clients may connect.
    Enabled,
    /// `MEI_DEV_DISABLED`: stopped, or given up on after the reset limit
    /// or an unsupported version.
    Disabled,
    /// The device left the bus or a wait failed outside a reset.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Resetting => Reset,
        InitClients => Configured,
        Enabled => Running,
        Disabled => Stopped,
        Failed => Failed,
    }
}

/// What the driver learns from the device at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `hw->hbuf_depth`: the host buffer depth in slots (`H_CSR.H_CBD`).
    pub hbuf_depth: u8,
    /// `hw->d0i3_supported` (`HFS_1` bit 31, from [`Controller::init_pci`]).
    pub d0i3: bool,
    /// `ME_CSR_HA.ME_PGIC_HRA` at start: legacy power-gating isolation.
    pub pgic: bool,
    /// The board's firmware status registers as [`Controller::init_pci`]
    /// read them.
    pub fw_status: FwStatus,
}

/// What a sync send operation did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// Sent: the control message, or the last fragment of the message.
    Done,
    /// A fragment went out; call again with the same message once the
    /// host buffer drains (`MSG_COMPLETE` clear).
    Partial,
    /// No flow-control credit: wait for a [`ClientEventKind::FlowControl`].
    NoCredit,
    /// The host buffer is not empty (the ME has not read the previous
    /// message) or the device is power gated: try again after a
    /// [`poll`](Controller::poll).
    Busy,
}

/// What [`Controller::poll`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound<'a> {
    /// News about the bus.
    Bus(BusEvent),
    /// A host bus message about one connection: apply it with
    /// [`Connection::on_event`].
    Client(ClientEvent),
    /// Client data: apply it with [`Connection::on_data`].
    Data(Fragment<'a>),
}

/// What Linux does next after an error (`mei_reset()` callers,
/// `mei_connect_timeout()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing: the error concerns the call alone (a refused connect, a
    /// full buffer, a bad argument) or the device is gone.
    None,
    /// Disconnect the connection that timed out (an ME with
    /// `hbm_f_dot_supported`), then retry.
    Disconnect,
    /// Reset the link: [`Controller::reset`].
    Reset,
    /// Give up: the device is disabled.
    Disable,
}

/// The pure decision behind Linux's error paths: what to do after `e`, on
/// an ME with `features`.
#[must_use]
pub const fn escalation(e: &Error, features: Features) -> Escalation {
    match e {
        Error::Timeout {
            waiting_for: Wait::Connect,
            ..
        } => {
            if features.contains(Features::DOT) {
                Escalation::Disconnect
            } else {
                Escalation::Reset
            }
        }
        Error::Device(Fault::ResetLimit) | Error::Unsupported(_) => Escalation::Disable,
        Error::Gone
        | Error::Timeout {
            waiting_for: Wait::Send | Wait::Receive,
            ..
        }
        | Error::Device(
            Fault::Connect(_)
            | Fault::Disconnected
            | Fault::MessageOverflow { .. }
            | Fault::HostBufferFull,
        )
        | Error::Invalid(_) => Escalation::None,
        Error::Timeout { .. } | Error::Device(_) => Escalation::Reset,
    }
}

/// The interrupt side: a register handle that reads and acknowledges
/// `H_CSR`'s interrupt status. `Clone`, no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
}

/// What [`IrqHandle::take_irq`] read: `H_CSR` with its status bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `H_CSR` as read.
    pub hcsr: Hcsr,
}

impl Irq {
    /// No interrupt of ours (`IRQ_NONE`).
    #[must_use]
    pub const fn is_none(&self) -> bool {
        link::intr_src(self.hcsr) == 0 || self.hcsr.is_all_ones()
    }
    /// A D0i3 change completed (`H_D0I3C_IS`).
    #[must_use]
    pub const fn d0i3(&self) -> bool {
        !self.hcsr.is_all_ones() && self.hcsr.is_set(Hcsr::H_D0I3C_IS)
    }
    /// The register read all ones: the device is gone.
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        self.hcsr.is_all_ones()
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// `mei_me_irq_quick_handler()` + `me_intr_clear()`: read `H_CSR` and
    /// acknowledge what it reports. The owner then calls
    /// [`Controller::on_irq`] and [`Controller::poll`].
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let h = link::hcsr(&self.regs);
        if h.is_all_ones() {
            return Irq { hcsr: h };
        }
        Irq {
            hcsr: link::ack(&self.regs, h),
        }
    }
}

/// Host client addresses: allocated, connected, and the ME addresses of
/// connected fixed-address clients (`host_clients_map`, the file list).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Hosts {
    allocated: AddrMap,
    connected: AddrMap,
    fixed: AddrMap,
}

impl Hosts {
    /// Host address 0 is the bus ("Reserving the first client ID").
    const fn new() -> Self {
        let mut allocated = AddrMap::EMPTY;
        allocated.insert(0);
        Self {
            allocated,
            connected: AddrMap::EMPTY,
            fixed: AddrMap::EMPTY,
        }
    }

    /// Keep the connected set in step with what the ME said.
    fn track(&mut self, ev: ClientEvent) {
        let h = ev.host_addr;
        match ev.kind {
            ClientEventKind::ConnectResponse(s)
                if s.is_ok() && h != 0 && self.allocated.contains(h) =>
            {
                self.connected.insert(h);
            }
            ClientEventKind::DisconnectResponse(_) | ClientEventKind::DisconnectRequest
                if h != 0 =>
            {
                self.connected.remove(h);
            }
            _ => {}
        }
    }
}

/// One message as `poll_one` left it in the receive buffer.
#[derive(Debug, Clone, Copy)]
enum Polled {
    Empty,
    Consumed,
    Bus(BusEvent),
    Client(ClientEvent),
    Data {
        me_addr: u8,
        host_addr: u8,
        vtag: Option<u8>,
        complete: bool,
        start: usize,
        end: usize,
    },
}

/// One ME interface: the register handle, configuration, link state, the
/// HBM state with up to `N` enumerated ME clients, and the receive buffer.
/// Connections are separate values the caller owns ([`Connection`]).
#[derive(Debug)]
pub struct Controller<M, const N: usize = 32> {
    regs: M,
    cfg: Config,
    state: State,
    detected: Detected,
    hbm: Hbm<N>,
    hosts: Hosts,
    /// `rd_msg_hdr[0]` kept when a message's body had not arrived yet.
    rx_hdr: Option<MsgHdr>,
    /// `rd_msg_buf`.
    rx_buf: [u8; MEI_RD_MSG_BUF_SIZE],
    /// Bumped by every link reset: connections from before are stale.
    generation: u32,
    /// `reset_count`.
    resets: u32,
    /// `hw->pg_state == MEI_PG_ON`.
    pg_on: bool,
    /// A D0i3 completion was seen (by `poll` or `on_irq`).
    d0i3_irq: bool,
}

impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Attach: keep the register handle and the configuration. Touches
    /// nothing.
    pub const fn new(regs: M, cfg: Config) -> Self {
        Self {
            regs,
            hbm: Hbm::new(cfg.capabilities),
            cfg,
            state: State::New,
            detected: Detected {
                hbuf_depth: 0,
                d0i3: false,
                pgic: false,
                fw_status: FwStatus {
                    count: 0,
                    status: [0; 6],
                },
            },
            hosts: Hosts::new(),
            rx_hdr: None,
            rx_buf: [0; MEI_RD_MSG_BUF_SIZE],
            generation: 0,
            resets: 0,
            pg_on: false,
            d0i3_irq: false,
        }
    }

    /// The register handle.
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The link state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What was learnt at run time.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The HBM state.
    pub const fn hbm_state(&self) -> HbmState {
        self.hbm.state()
    }
    /// The negotiated HBM version.
    pub const fn version(&self) -> Version {
        self.hbm.version()
    }
    /// The negotiated features.
    pub const fn features(&self) -> Features {
        self.hbm.features()
    }
    /// The enumerated ME clients.
    pub const fn clients(&self) -> &MeClients<N> {
        self.hbm.clients()
    }
    /// The link generation (bumped by every reset).
    pub const fn generation(&self) -> u32 {
        self.generation
    }
    /// Is the device power gated (D0i3)?
    pub const fn power_gated(&self) -> bool {
        self.pg_on
    }

    /// The interrupt side, for the IRQ context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    /// Apply what the IRQ context read; `true` when [`poll`](Self::poll)
    /// has work.
    pub const fn on_irq(&mut self, irq: Irq) -> bool {
        if irq.d0i3() {
            self.d0i3_irq = true;
        }
        !irq.is_none()
    }

    /// The pure escalation for `e` on this ME ([`escalation`]).
    pub const fn escalation(&self, e: &Error) -> Escalation {
        escalation(e, self.hbm.features())
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `mei_me_fw_status()`: the board's firmware status registers.
    pub fn fw_status<C: PciConfig + ?Sized>(&self, pci: &C) -> FwStatus {
        let regs = self.cfg.board.fw_status;
        let mut s = FwStatus {
            count: regs.len().min(6),
            status: [0; 6],
        };
        for (v, &off) in s.status.iter_mut().zip(regs) {
            *v = pci.read32(off);
        }
        s
    }

    /// `mei_me_hw_config()`'s configuration-space half: read the firmware
    /// status and whether the firmware supports D0i3 (`HFS_1` bit 31).
    /// Call before [`start`](Self::start) to enable D0i3.
    pub fn init_pci<C: PciConfig + ?Sized>(&mut self, pci: &C) {
        let s = self.fw_status(pci);
        let hfs1 = Hfs1(pci.read32(crate::regs::cfg::PCI_CFG_HFS_1));
        self.detected.fw_status = s;
        self.detected.d0i3 = hfs1.d0i3_supported() && !hfs1.is_all_ones();
    }

    /// `mei_me_trc_status()`: the `ME_TRC` register.
    pub fn trc(&self) -> Result<u32> {
        if !self.cfg.board.caps.contains(quirks::Caps::TRC) {
            return Err(Unsupported::Trc.into());
        }
        match self.regs.read(ME_TRC) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    fn gone_check(&self) -> Result<Hcsr> {
        let h = link::hcsr(&self.regs);
        if h.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(h)
        }
    }

    /// `mei_start()`: configure (`mei_me_hw_config()`: the host buffer
    /// depth, the D0i3 state), then reset the link until it comes up (at
    /// most `retries.consec_reset` times), then the HBM handshake through
    /// enumeration. Returns the negotiated version.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Version> {
        let h = self.gone_check()?;
        // "acknowledge interrupt and stop interrupts"
        link::ack(&self.regs, h);
        let depth = h.get(Hcsr::H_CBD) as u8;
        if depth == 0 {
            lifecycle::enter(hal, &mut self.state, State::Disabled);
            return Err(Unsupported::NoHostBuffer.into());
        }
        self.detected.hbuf_depth = depth;
        self.detected.pgic = link::mecsr(&self.regs).is_set(MeCsr::ME_PGIC_HRA);
        self.pg_on = false;
        if self.detected.d0i3 {
            let r = self.regs.read(H_D0I3C);
            self.pg_on = !r.is_all_ones() && r.is_set(D0i3c::I3);
        }
        self.resets = 0;
        self.reset(hal).await
    }

    /// `mei_reset()` in a loop (`mei_start()`'s, `mei_reset_work()`'s
    /// rescheduling), then the HBM handshake. Every connection opened
    /// before becomes stale. The recovery for [`Escalation::Reset`].
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Version> {
        let r = self.reset_inner(hal).await;
        let to = match &r {
            Ok(_) => State::Enabled,
            Err(Error::Unsupported(_) | Error::Device(Fault::ResetLimit)) => State::Disabled,
            Err(_) => State::Failed,
        };
        if r.is_ok() {
            self.resets = 0;
        }
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Version> {
        loop {
            match self.link_reset(hal).await {
                Ok(()) => break,
                Err(Error::Gone) => return Err(Error::Gone),
                Err(Error::Device(Fault::ResetLimit)) => {
                    log!(
                        hal,
                        Error,
                        "reset: reached maximal consecutive resets: disabling the device"
                    );
                    return Err(Fault::ResetLimit.into());
                }
                Err(e) => log!(hal, Warn, "reset failed: {e}"),
            }
        }
        self.handshake(hal).await
    }

    /// `mei_reset()` up to sending the version request.
    async fn link_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !matches!(self.state, State::New | State::Disabled | State::Resetting) {
            log!(
                hal,
                Warn,
                "unexpected reset: dev_state = {:?} fw status = {}",
                self.state,
                self.detected.fw_status
            );
        }
        link::intr_clear(&self.regs);
        self.hbm.idle();
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        self.resets += 1;
        if self.resets > self.cfg.retries.consec_reset {
            return Err(Fault::ResetLimit.into());
        }
        self.hw_reset(hal, true).await?;
        self.forget_clients();
        self.hw_start(hal).await?;
        lifecycle::enter(hal, &mut self.state, State::InitClients);
        // `mei_hbm_start_req()`.
        let req = self.hbm.start();
        if let Err(e) = self.send_hbm(req) {
            self.hbm.idle();
            return Err(e);
        }
        Ok(())
    }

    /// `mei_cl_all_disconnect()` + `mei_hbm_reset()`: every connection and
    /// half-read message of the old link is gone.
    fn forget_clients(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.hosts = Hosts::new();
        self.rx_hdr = None;
        self.hbm.reset();
    }

    /// `mei_me_hw_reset()`: assert `H_RST` (clearing a stale one first),
    /// acknowledge everything, read back. With `enable` the interrupts are
    /// (re-)enabled and D0i3 left first; without, the link is released
    /// at once and D0i3 entered without waiting (power down).
    async fn hw_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, enable: bool) -> Result<()> {
        if enable {
            if self.cfg.interrupts {
                link::intr_enable(&self.regs, true);
            }
            if self.detected.d0i3 {
                self.d0i3_exit_inner(hal).await?;
            } else {
                self.pg_on = false;
            }
        }
        let mut h = self.gone_check()?;
        // "H_RST may be found lit before reset is started"
        if h.is_set(Hcsr::H_RST) {
            log!(hal, Warn, "H_RST is set = {:#010x}", h.0);
            link::hcsr_set(&self.regs, h.with(Hcsr::H_RST, 0));
            h = self.gone_check()?;
        }
        self.regs
            .write(H_CSR, link::reset_value(h, enable && self.cfg.interrupts));
        // "Host reads the H_CSR once to ensure that the posted write to
        // H_CSR completes."
        let h = self.gone_check()?;
        if !h.is_set(Hcsr::H_RST) {
            log!(hal, Warn, "H_RST is not set = {:#010x}", h.0);
        }
        if h.is_set(Hcsr::H_RDY) {
            log!(hal, Warn, "H_RDY is not cleared {:#010x}", h.0);
        }
        if !enable {
            link::reset_release(&self.regs);
            if self.detected.d0i3 {
                // `mei_me_d0i3_enter()`: no handshake, no wait.
                let r = self.regs.read(H_D0I3C);
                if !r.is_set(D0i3c::I3) {
                    link::d0i3_request(&self.regs, true, false);
                }
                self.pg_on = true;
            }
        }
        Ok(())
    }

    /// `mei_me_hw_start()`: `mei_me_hw_ready_wait()` (the interrupt the ME
    /// raises once ready, with `ME_RDY_HRA` set), release the reset, host
    /// ready.
    async fn hw_start<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let regs = &self.regs;
        let mut interrupted = false;
        wait::until(hal, Wait::HwReady, self.cfg.timeouts.hw_ready, || {
            let h = link::hcsr(regs);
            if h.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if link::intr_src(link::ack(regs, h)) != 0 {
                interrupted = true;
            }
            if !interrupted {
                return None;
            }
            let m = link::mecsr(regs);
            if m.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            m.is_set(MeCsr::ME_RDY_HRA).then_some(Ok(()))
        })
        .await??;
        link::reset_release(regs);
        link::host_set_ready(regs, self.cfg.interrupts);
        Ok(())
    }

    /// `mei_hbm_start_wait()`, the version check of `mei_start()`, and the
    /// rest of the handshake the interrupt thread drives
    /// (`mei_hbm_dispatch()` under `init_clients_timer`).
    async fn handshake<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Version> {
        let mut w = Paced::start(hal, Wait::HbmStart, self.cfg.timeouts.hbm);
        loop {
            while self.poll()?.is_some() {}
            if self.hbm.state() > HbmState::Starting {
                w.ready(());
                break;
            }
            if let Err(e) = w.not_yet_unread().await {
                self.hbm.idle();
                return Err(e.into());
            }
        }
        if self.hbm.state() == HbmState::Stopped {
            log!(
                hal,
                Warn,
                "hbm: start: version mismatch - stopping the driver"
            );
            return Err(Unsupported::HbmVersion(self.hbm.version()).into());
        }
        let mut w = Paced::start(hal, Wait::Enumeration, self.cfg.timeouts.client_init);
        loop {
            while self.poll()?.is_some() {}
            if self.hbm.state() == HbmState::Started {
                w.ready(());
                break;
            }
            w.not_yet_unread().await?;
        }
        if self.hbm.clients().dropped > 0 {
            log!(
                hal,
                Warn,
                "{} ME clients did not fit the client table",
                self.hbm.clients().dropped
            );
        }
        Ok(self.hbm.version())
    }

    /// `mei_stop()`: reset the link with interrupts off and leave it in
    /// reset-released, idle, D0i3 where supported. Every connection becomes
    /// stale.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        link::intr_clear(&self.regs);
        self.hbm.idle();
        let r = self.hw_reset(hal, false).await;
        self.forget_clients();
        let to = if r.is_ok() {
            State::Disabled
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    // ------------------------------------------------------------------
    // Receive: the interrupt thread's body
    // ------------------------------------------------------------------

    /// One step of `mei_me_irq_thread_handler()`: acknowledge the
    /// interrupt status, check the link (an ME that is not ready wants a
    /// reset), and read the next message from the ME buffer. HBM messages
    /// drive the handshake (the next handshake request is sent here) and
    /// come back as [`Inbound::Bus`] or [`Inbound::Client`] when they mean
    /// something to the caller; client data comes back as
    /// [`Inbound::Data`], borrowed until the next call. `None`: nothing
    /// (complete) to read. Never waits, never logs.
    pub fn poll(&mut self) -> Result<Option<Inbound<'_>>> {
        loop {
            match self.poll_one()? {
                Polled::Empty => return Ok(None),
                Polled::Consumed => {}
                Polled::Bus(e) => return Ok(Some(Inbound::Bus(e))),
                Polled::Client(e) => return Ok(Some(Inbound::Client(e))),
                Polled::Data {
                    me_addr,
                    host_addr,
                    vtag,
                    complete,
                    start,
                    end,
                } => {
                    return Ok(Some(Inbound::Data(Fragment {
                        me_addr,
                        host_addr,
                        vtag,
                        complete,
                        bytes: &self.rx_buf[start..end],
                    })));
                }
            }
        }
    }

    fn poll_one(&mut self) -> Result<Polled> {
        if !matches!(self.state, State::InitClients | State::Enabled) {
            return Ok(Polled::Empty);
        }
        let h = self.gone_check()?;
        let h = link::ack(&self.regs, h);
        if h.is_set(Hcsr::H_D0I3C_IS) {
            self.d0i3_irq = true;
        }
        let me = link::mecsr(&self.regs);
        if me.is_all_ones() {
            return Err(Error::Gone);
        }
        // "check if ME wants a reset"
        if !me.is_set(MeCsr::ME_RDY_HRA) {
            return Err(Fault::NotReady.into());
        }
        if me.is_set(MeCsr::ME_RST_HRA) {
            link::set_hig(&self.regs);
        }
        if !h.is_set(Hcsr::H_RDY) {
            return Err(Fault::HostNotReady.into());
        }
        let mut slots = link::read_full(me).map_err(|_| Fault::Overflow)?;
        let hdr = match self.rx_hdr.take() {
            Some(hdr) => hdr,
            None if slots == 0 => return Ok(Polled::Empty),
            None => {
                let raw = link::read_slot(&self.regs);
                slots -= 1;
                let hdr = MsgHdr(raw);
                if !hdr.is_valid() {
                    self.gone_check()?;
                    return Err(Fault::BadHeader { hdr: raw }.into());
                }
                hdr
            }
        };
        let len = hdr.length();
        if usize::from(slots) * MEI_SLOT_SIZE < len {
            // "less data available than length": try again next time.
            self.rx_hdr = Some(hdr);
            return Ok(Polled::Empty);
        }
        if hdr.is_set(MsgHdr::DMA_RING) {
            // No DMA ring was set up, so no message may use it.
            return Err(Fault::BadHeader { hdr: hdr.0 }.into());
        }
        link::read_slots(&self.regs, &mut self.rx_buf[..len]);
        // `read_slots` ended with an `H_CSR` read-modify-write: a departed
        // device shows here, before any payload byte is believed.
        self.gone_check()?;
        let (start, vtag) = if hdr.extended() {
            let e = ext::parse(&self.rx_buf[..len]).map_err(|_| Fault::BadExtHeader)?;
            (e.len, e.vtag)
        } else {
            (0, None)
        };
        if hdr.is_hbm() {
            let msg = Message::decode(&self.rx_buf[start..len])?;
            let step = self.hbm.on_message(&msg)?;
            if let Some(req) = step.send {
                self.send_hbm(req)?;
            }
            return Ok(match step.event {
                None => Polled::Consumed,
                Some(Event::Bus(e)) => Polled::Bus(e),
                Some(Event::Client(e)) => {
                    self.hosts.track(e);
                    Polled::Client(e)
                }
            });
        }
        let (me_addr, host_addr) = (hdr.me_addr(), hdr.host_addr());
        if hdr.is_fixed() {
            // "A message for not connected fixed address clients should be
            // silently discarded"
            if !self.hosts.fixed.contains(me_addr) {
                return Ok(Polled::Consumed);
            }
        } else if !self.hosts.connected.contains(host_addr) {
            return Err(Fault::NoDestination { hdr: hdr.0 }.into());
        }
        Ok(Polled::Data {
            me_addr,
            host_addr,
            vtag,
            complete: hdr.complete(),
            start,
            end: len,
        })
    }

    /// Read everything available, handing it all to `deliver`.
    pub fn drain<F: FnMut(Inbound<'_>)>(&mut self, deliver: &mut F) -> Result<()> {
        while let Some(ib) = self.poll()? {
            deliver(ib);
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Send primitives
    // ------------------------------------------------------------------

    /// `mei_hbm_write_message()`: a handshake message goes out if the host
    /// buffer has room (`-EMSGSIZE` otherwise), without waiting for it to
    /// drain.
    fn send_hbm(&mut self, req: Request) -> Result<()> {
        let h = self.gone_check()?;
        let empty = link::hbuf_empty(h, self.detected.hbuf_depth).map_err(|_| Fault::Overflow)?;
        let len = req.len();
        if usize::from(empty) < hbm2slots(len) {
            return Err(Fault::HostBufferFull.into());
        }
        let b = req.encode();
        self.put(MsgHdr::hbm(len as u16), &[], &b[..len])
    }

    /// Write one message and check the ME is still ready (`-EIO`).
    fn put(&self, hdr: MsgHdr, ext: &[u8], data: &[u8]) -> Result<()> {
        let m = link::write_message(&self.regs, hdr, ext, data);
        if m.is_all_ones() {
            return Err(Error::Gone);
        }
        if !m.is_set(MeCsr::ME_RDY_HRA) {
            return Err(Fault::NotReady.into());
        }
        Ok(())
    }

    /// `mei_hbuf_acquire()`: the host buffer is empty (the ME read the last
    /// message) and the device is not power gated. Returns its free slots.
    fn hbuf_acquire(&self) -> Result<Option<u8>> {
        if self.pg_on {
            return Ok(None);
        }
        let h = self.gone_check()?;
        let depth = self.detected.hbuf_depth;
        let empty = link::hbuf_empty(h, depth).map_err(|_| Fault::Overflow)?;
        Ok((empty == depth).then_some(empty))
    }

    fn require_enabled(&self) -> Result<()> {
        if self.state == State::Enabled {
            Ok(())
        } else {
            Err(Invalid::NotEnabled.into())
        }
    }

    fn check(&self, conn: &Connection) -> Result<()> {
        self.require_enabled()?;
        if conn.generation != self.generation {
            return Err(Invalid::Stale.into());
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Connections: sync primitives
    // ------------------------------------------------------------------

    /// `mei_cl_link()` for the client with `uuid`: allocate a host address
    /// and return the connection, not yet connected.
    pub fn open(&mut self, uuid: &Uuid) -> Result<Connection> {
        self.require_enabled()?;
        let c = *self
            .hbm
            .clients()
            .by_uuid(uuid)
            .ok_or(Invalid::NoSuchClient)?;
        let id = self
            .hosts
            .allocated
            .first_free()
            .ok_or(Invalid::NoHostAddress)?;
        self.hosts.allocated.insert(id);
        Ok(Connection::new(&c, id, self.generation))
    }

    /// `mei_cl_unlink()`: release the connection's host address. A
    /// connection from before a reset releases nothing (the reset did).
    #[allow(clippy::needless_pass_by_value)] // consumed: the connection ends here
    pub fn close(&mut self, conn: Connection) {
        if conn.generation != self.generation {
            return;
        }
        self.hosts.allocated.remove(conn.host_id);
        self.hosts.connected.remove(conn.host_id);
        if conn.fixed {
            self.hosts.fixed.remove(conn.me_addr);
        }
    }

    /// `mei_cl_connect()`'s send: a fixed-address client is connected at
    /// once; otherwise `CLIENT_CONNECT_REQ_CMD` goes out when the host
    /// buffer is free and the answer arrives through [`poll`](Self::poll).
    pub fn connect_start(&mut self, conn: &mut Connection) -> Result<Tx> {
        self.check(conn)?;
        if !matches!(
            conn.state,
            ConnState::Initializing | ConnState::DisconnectReply | ConnState::Disconnected
        ) {
            return Err(Invalid::ConnectionState.into());
        }
        conn.drop_io();
        conn.tx_creds = 0;
        if conn.fixed {
            conn.state = ConnState::Connected;
            self.hosts.fixed.insert(conn.me_addr);
            return Ok(Tx::Done);
        }
        if self.hbuf_acquire()?.is_none() {
            return Ok(Tx::Busy);
        }
        self.send_hbm(Request::Connect {
            me_addr: conn.me_addr,
            host_addr: conn.host_id,
        })?;
        conn.state = ConnState::Connecting;
        Ok(Tx::Done)
    }

    /// `mei_connect_timeout()`: what to do after a connect went
    /// unanswered. An ME with `hbm_f_dot_supported` gets a disconnect (the
    /// connection is left `DisconnectRequired`); an older one a link reset.
    pub fn on_connect_timeout(&mut self, conn: &mut Connection) -> Escalation {
        if self.hbm.features().contains(Features::DOT) {
            conn.state = ConnState::DisconnectRequired;
            Escalation::Disconnect
        } else {
            Escalation::Reset
        }
    }

    /// `__mei_cl_disconnect()`'s send: a fixed-address client is
    /// disconnected at once; otherwise `CLIENT_DISCONNECT_REQ_CMD` goes out.
    pub fn disconnect_start(&mut self, conn: &mut Connection) -> Result<Tx> {
        self.check(conn)?;
        if !matches!(
            conn.state,
            ConnState::Connected | ConnState::DisconnectRequired | ConnState::Connecting
        ) {
            return Err(Invalid::ConnectionState.into());
        }
        conn.drop_io();
        if conn.fixed {
            conn.state = ConnState::Disconnected;
            self.hosts.fixed.remove(conn.me_addr);
            return Ok(Tx::Done);
        }
        if self.hbuf_acquire()?.is_none() {
            return Ok(Tx::Busy);
        }
        self.send_hbm(Request::Disconnect {
            me_addr: conn.me_addr,
            host_addr: conn.host_id,
        })?;
        conn.state = ConnState::Disconnecting;
        Ok(Tx::Done)
    }

    /// `mei_cl_irq_disconnect_rsp()`: answer the ME's disconnect request.
    pub fn disconnect_reply(&mut self, conn: &mut Connection) -> Result<Tx> {
        self.check(conn)?;
        if conn.state != ConnState::DisconnectRequested {
            return Err(Invalid::ConnectionState.into());
        }
        if self.hbuf_acquire()?.is_none() {
            return Ok(Tx::Busy);
        }
        self.send_hbm(Request::DisconnectResponse {
            me_addr: conn.me_addr,
            host_addr: conn.host_addr(),
        })?;
        conn.state = ConnState::Disconnected;
        self.hosts.connected.remove(conn.host_id);
        if conn.fixed {
            self.hosts.fixed.remove(conn.me_addr);
        }
        Ok(Tx::Done)
    }

    /// `mei_cl_read_start()`: grant the ME one message (`MEI_FLOW_CONTROL_CMD`).
    /// A fixed-address client needs no grant. One read at a time.
    pub fn read_start(&mut self, conn: &mut Connection) -> Result<Tx> {
        self.check(conn)?;
        if !conn.is_connected() {
            return Err(Invalid::ConnectionState.into());
        }
        if conn.rx_pending {
            return Err(Invalid::ReadPending.into());
        }
        if conn.fixed {
            conn.rx_pending = true;
            return Ok(Tx::Done);
        }
        if self.hbuf_acquire()?.is_none() {
            return Ok(Tx::Busy);
        }
        self.send_hbm(Request::FlowControl {
            me_addr: conn.me_addr,
            host_addr: conn.host_id,
        })?;
        conn.rx_pending = true;
        Ok(Tx::Done)
    }

    /// `mei_hbm_cl_notify_req()`: start or stop asynchronous notifications.
    pub fn notify_start(&mut self, conn: &mut Connection, start: bool) -> Result<Tx> {
        self.check(conn)?;
        if !conn.is_connected() {
            return Err(Invalid::ConnectionState.into());
        }
        if !self.hbm.features().contains(Features::EV) {
            return Err(Unsupported::Notifications.into());
        }
        if self.hbuf_acquire()?.is_none() {
            return Ok(Tx::Busy);
        }
        self.send_hbm(Request::Notify {
            me_addr: conn.me_addr,
            host_addr: conn.host_addr(),
            start,
        })?;
        Ok(Tx::Done)
    }

    /// `mei_cl_tx_flow_ctrl_creds()`.
    fn has_credit(&self, conn: &Connection) -> bool {
        conn.tx_creds > 0
            || conn.fixed
            || (conn.single_recv_buf
                && self
                    .hbm
                    .clients()
                    .by_addr(conn.me_addr)
                    .is_some_and(|c| c.tx_creds > 0))
    }

    /// `mei_cl_tx_flow_ctrl_creds_reduce()`.
    fn take_credit(&mut self, conn: &mut Connection) {
        if conn.fixed {
        } else if conn.single_recv_buf {
            if let Some(c) = self.hbm.clients_mut().by_addr_mut(conn.me_addr) {
                c.tx_creds = c.tx_creds.saturating_sub(1);
            }
        } else {
            conn.tx_creds = conn.tx_creds.saturating_sub(1);
        }
    }

    /// `mei_cl_write()` / `mei_cl_irq_write()`: send the next fragment of
    /// `msg`. The first fragment needs a flow-control credit (and takes
    /// it); every fragment needs the host buffer drained. A message that
    /// does not fit goes out as several fragments, each a call returning
    /// [`Tx::Partial`]; call again with the same `msg` until [`Tx::Done`].
    /// Never waits.
    pub fn write(&mut self, conn: &mut Connection, msg: &[u8]) -> Result<Tx> {
        self.check(conn)?;
        if !conn.is_connected() {
            return Err(Invalid::ConnectionState.into());
        }
        if msg.len() > conn.mtu as usize {
            return Err(Invalid::TooLong {
                len: msg.len(),
                mtu: conn.mtu,
            }
            .into());
        }
        let first = conn.tx_sent == 0;
        if !first && msg.len() != conn.tx_total {
            return Err(Invalid::TxInProgress.into());
        }
        if first && !self.has_credit(conn) {
            return Ok(Tx::NoCredit);
        }
        let Some(empty) = self.hbuf_acquire()? else {
            return Ok(Tx::Busy);
        };
        let vtag = ext::vtag(conn.vtag);
        let ext: &[u8] = if first && conn.vtag != 0 { &vtag } else { &[] };
        let remaining = msg.len() - conn.tx_sent;
        let Some(chunk) = plan_chunk(4 + ext.len(), remaining, empty, self.detected.hbuf_depth)
        else {
            return Ok(Tx::Busy);
        };
        let data = &msg[conn.tx_sent..conn.tx_sent + chunk.len];
        let hdr = MsgHdr::new(
            conn.me_addr,
            conn.host_addr(),
            (ext.len() + chunk.len) as u16,
            chunk.complete,
        )
        .with(MsgHdr::EXTENDED, u32::from(!ext.is_empty()));
        self.put(hdr, ext, data)?;
        if first {
            self.take_credit(conn);
        }
        if chunk.complete {
            conn.tx_sent = 0;
            conn.tx_total = 0;
            Ok(Tx::Done)
        } else {
            conn.tx_sent += chunk.len;
            conn.tx_total = msg.len();
            Ok(Tx::Partial)
        }
    }

    // ------------------------------------------------------------------
    // Connections: async wrappers
    // ------------------------------------------------------------------

    /// Read everything available; apply what concerns `conn`, hand the rest
    /// to `deliver`. Returns whether anything concerned `conn`.
    fn pump_for<F: FnMut(Inbound<'_>)>(
        &mut self,
        conn: &mut Connection,
        deliver: &mut F,
    ) -> Result<Option<ConnEvent>> {
        let mut last = None;
        while let Some(ib) = self.poll()? {
            match ib {
                Inbound::Client(ev) => match conn.on_event(&ev) {
                    Some(e) => last = Some(e),
                    None => deliver(Inbound::Client(ev)),
                },
                other => deliver(other),
            }
        }
        Ok(last)
    }

    /// `mei_cl_connect()`: [`connect_start`](Self::connect_start), then
    /// wait for the answer (`timeouts.cl_connect`). Everything else read
    /// meanwhile goes to `deliver`. A refusal is [`Fault::Connect`]; a
    /// timeout leaves the connection as [`on_connect_timeout`](Self::on_connect_timeout)
    /// says.
    pub async fn connect<H, F>(
        &mut self,
        hal: &H,
        conn: &mut Connection,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        F: FnMut(Inbound<'_>),
    {
        let mut w = Paced::start(hal, Wait::Connect, self.cfg.timeouts.cl_connect);
        let mut sent = false;
        loop {
            if !sent {
                sent = self.connect_start(conn)? == Tx::Done;
            }
            if conn.is_connected() {
                w.ready(());
                return Ok(());
            }
            match self.pump_for(conn, deliver)? {
                Some(ConnEvent::Connected) => {
                    w.ready(());
                    return Ok(());
                }
                Some(ConnEvent::Refused(s)) => return Err(Fault::Connect(s).into()),
                _ => {}
            }
            if let Err(e) = w.not_yet_unread().await {
                if sent {
                    self.on_connect_timeout(conn);
                }
                return Err(e.into());
            }
        }
    }

    /// `mei_cl_disconnect()`: [`disconnect_start`](Self::disconnect_start),
    /// then wait for the answer (`timeouts.cl_connect`). On a timeout the
    /// connection is considered disconnected anyway (Linux
    /// `mei_cl_set_disconnected()`), and the error returned.
    pub async fn disconnect<H, F>(
        &mut self,
        hal: &H,
        conn: &mut Connection,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        F: FnMut(Inbound<'_>),
    {
        let mut w = Paced::start(hal, Wait::Disconnect, self.cfg.timeouts.cl_connect);
        let mut sent = false;
        loop {
            if !sent {
                sent = self.disconnect_start(conn)? == Tx::Done;
            }
            if conn.state == ConnState::Disconnected {
                w.ready(());
                return Ok(());
            }
            if let Some(ConnEvent::Disconnected | ConnEvent::DisconnectRequested) =
                self.pump_for(conn, deliver)?
            {
                conn.state = ConnState::Disconnected;
                self.hosts.connected.remove(conn.host_id);
                w.ready(());
                return Ok(());
            }
            if let Err(e) = w.not_yet_unread().await {
                conn.state = ConnState::Disconnected;
                self.hosts.connected.remove(conn.host_id);
                return Err(e.into());
            }
        }
    }

    /// A blocking `mei_cl_write()`: [`write`](Self::write) every fragment
    /// of `msg`, waiting for credits and for the host buffer to drain,
    /// within `timeouts.send`. Everything read meanwhile that is not about
    /// `conn` goes to `deliver` (data for `conn` included: no read is
    /// pending through this call).
    pub async fn send<H, F>(
        &mut self,
        hal: &H,
        conn: &mut Connection,
        msg: &[u8],
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        F: FnMut(Inbound<'_>),
    {
        let mut w = Paced::start(hal, Wait::Send, self.cfg.timeouts.send);
        loop {
            match self.write(conn, msg)? {
                Tx::Done => {
                    w.ready(());
                    return Ok(());
                }
                Tx::Partial | Tx::NoCredit | Tx::Busy => {}
            }
            if let Some(ConnEvent::DisconnectRequested) = self.pump_for(conn, deliver)? {
                return Err(Fault::Disconnected.into());
            }
            // A credit or a drained buffer may have arrived: look again
            // before sleeping.
            match self.write(conn, msg)? {
                Tx::Done => {
                    w.ready(());
                    return Ok(());
                }
                Tx::Partial => continue,
                Tx::NoCredit | Tx::Busy => {}
            }
            w.not_yet_unread().await?;
        }
    }

    /// A blocking `mei_cl_read()`: grant a read ([`read_start`](Self::read_start))
    /// and reassemble one message into `buf`, within `timeouts.recv`.
    /// Returns its length. Everything else read meanwhile goes to
    /// `deliver`.
    pub async fn recv<H, F>(
        &mut self,
        hal: &H,
        conn: &mut Connection,
        buf: &mut [u8],
        deliver: &mut F,
    ) -> Result<usize>
    where
        H: Sleep + Diag + ?Sized,
        F: FnMut(Inbound<'_>),
    {
        let mut w = Paced::start(hal, Wait::Receive, self.cfg.timeouts.recv);
        loop {
            if !conn.rx_pending {
                self.read_start(conn)?;
            }
            while let Some(ib) = self.poll()? {
                match ib {
                    Inbound::Data(f) => match conn.on_data(&f, buf) {
                        Rx::NotMine => deliver(Inbound::Data(f)),
                        Rx::Complete(n) => return Ok(w.ready(n)),
                        Rx::Overflow { len } => {
                            return Err(Fault::MessageOverflow { len }.into());
                        }
                        Rx::Partial | Rx::Discarded => {}
                    },
                    Inbound::Client(ev) => match conn.on_event(&ev) {
                        Some(ConnEvent::DisconnectRequested) => {
                            return Err(Fault::Disconnected.into());
                        }
                        Some(_) => {}
                        None => deliver(Inbound::Client(ev)),
                    },
                    other @ Inbound::Bus(_) => deliver(other),
                }
            }
            w.not_yet_unread().await?;
        }
    }

    // ------------------------------------------------------------------
    // D0i3
    // ------------------------------------------------------------------

    /// `mei_me_d0i3_enter_sync()`: the PGI handshake
    /// (`MEI_PG_ISOLATION_ENTRY_REQ_CMD` and its response within
    /// `timeouts.pgi`), then `H_D0I3C.I3` with the completion interrupt,
    /// waited for within `timeouts.d0i3`. Data read meanwhile goes to
    /// `deliver`.
    pub async fn d0i3_enter<H, F>(&mut self, hal: &H, deliver: &mut F) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        F: FnMut(Inbound<'_>),
    {
        self.require_enabled()?;
        if !self.detected.d0i3 || !self.hbm.features().contains(Features::PG) {
            return Err(Unsupported::PowerGating.into());
        }
        let r = self.regs.read(H_D0I3C);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if r.is_set(D0i3c::I3) {
            // "we are in d0i3, nothing to do"
            self.pg_on = true;
            return Ok(());
        }
        self.send_hbm(Request::PgIsolationEntry)?;
        let mut w = Paced::start(hal, Wait::PgIsolation, self.cfg.timeouts.pgi);
        loop {
            let mut entered = false;
            while let Some(ib) = self.poll()? {
                if ib == Inbound::Bus(BusEvent::PgIsolationEntry) {
                    entered = true;
                } else {
                    deliver(ib);
                }
            }
            if entered {
                w.ready(());
                break;
            }
            w.not_yet_unread().await?;
        }
        self.d0i3_irq = false;
        let r = link::d0i3_request(&self.regs, true, true);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if r.is_set(D0i3c::CIP) {
            self.wait_d0i3(hal, true).await?;
        }
        self.pg_on = true;
        Ok(())
    }

    /// `mei_me_d0i3_exit_sync()`: clear `H_D0I3C.I3`, wait for the
    /// completion interrupt within `timeouts.d0i3`, then set host ready
    /// again ("it could be wiped off during PG").
    pub async fn d0i3_exit<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !self.detected.d0i3 {
            return Err(Unsupported::PowerGating.into());
        }
        self.d0i3_exit_inner(hal).await?;
        if self.hbm.state() != HbmState::Idle {
            link::host_set_ready(&self.regs, self.cfg.interrupts);
        }
        Ok(())
    }

    async fn d0i3_exit_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.regs.read(H_D0I3C);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if !r.is_set(D0i3c::I3) {
            // "we are not in d0i3, nothing to do"
            self.pg_on = false;
            return Ok(());
        }
        self.d0i3_irq = false;
        let r = link::d0i3_request(&self.regs, false, true);
        if r.is_all_ones() {
            return Err(Error::Gone);
        }
        if r.is_set(D0i3c::CIP) {
            self.wait_d0i3(hal, false).await?;
        }
        self.pg_on = false;
        Ok(())
    }

    /// Wait for `H_D0I3C_IS` (or a completion `on_irq`/`poll` saw); on a
    /// timeout, re-read `I3`: if it reads as requested, the change happened
    /// without its interrupt.
    async fn wait_d0i3<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, entering: bool) -> Result<()> {
        let regs = &self.regs;
        let seen = core::mem::take(&mut self.d0i3_irq);
        let r = wait::until(hal, Wait::D0i3, self.cfg.timeouts.d0i3, || {
            if seen {
                return Some(Ok(()));
            }
            let h = link::hcsr(regs);
            if h.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if h.is_set(Hcsr::H_D0I3C_IS) {
                link::ack(regs, h);
                return Some(Ok(()));
            }
            None
        })
        .await;
        match r {
            Ok(r) => r,
            Err(e) => {
                let r = self.regs.read(H_D0I3C);
                if r.is_all_ones() {
                    Err(Error::Gone)
                } else if r.is_set(D0i3c::I3) == entering {
                    Ok(())
                } else {
                    Err(e.into())
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::hbm::Status;
    use hw::Timeout;

    #[test]
    fn escalation_follows_linux() {
        let dot = Features::for_version(Version::HOST);
        let old = Features::for_version(Version::new(1, 1));
        let t = |w| Error::Timeout {
            waiting_for: w,
            timeout: Timeout::new(s(1)),
        };
        assert_eq!(escalation(&t(Wait::Connect), dot), Escalation::Disconnect);
        assert_eq!(escalation(&t(Wait::Connect), old), Escalation::Reset);
        assert_eq!(escalation(&t(Wait::HbmStart), dot), Escalation::Reset);
        assert_eq!(escalation(&t(Wait::Receive), dot), Escalation::None);
        assert_eq!(escalation(&Error::Gone, dot), Escalation::None);
        assert_eq!(escalation(&Fault::NotReady.into(), dot), Escalation::Reset);
        assert_eq!(
            escalation(&Fault::Connect(Status::REJECTED).into(), dot),
            Escalation::None
        );
        assert_eq!(
            escalation(&Fault::ResetLimit.into(), dot),
            Escalation::Disable
        );
    }

    #[test]
    fn hosts_reserve_the_bus_address() {
        let mut h = Hosts::new();
        assert_eq!(h.allocated.first_free(), Some(1));
        h.allocated.insert(1);
        h.track(ClientEvent {
            me_addr: 3,
            host_addr: 1,
            kind: ClientEventKind::ConnectResponse(Status::SUCCESS),
        });
        assert!(h.connected.contains(1));
        h.track(ClientEvent {
            me_addr: 3,
            host_addr: 1,
            kind: ClientEventKind::DisconnectRequest,
        });
        assert!(!h.connected.contains(1));
        // A host address never allocated is not connected by a stray answer.
        h.track(ClientEvent {
            me_addr: 3,
            host_addr: 9,
            kind: ClientEventKind::ConnectResponse(Status::SUCCESS),
        });
        assert!(!h.connected.contains(9));
    }
}
