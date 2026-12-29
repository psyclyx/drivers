//! # halos-xhci-model
//!
//! A software xHCI host controller for testing `halos-xhci`, implementing
//! [`sim::Device`]. It is written from the specification (xHCI 1.2)
//! with its own raw register and TRB encodings, independent of the driver's
//! `wire` module, so that the two are cross-checks on each other.
//!
//! What it models:
//!
//! * The register file: capability, operational, port, runtime, doorbell
//!   registers with RO / RW / RW1C / RW1S / RWS semantics; extended
//!   capabilities (one USB 2 and one USB 3 Supported Protocol capability,
//!   optionally a USB Legacy Support capability whose BIOS semaphore
//!   releases after a delay).
//! * The HCRST / CNR / HCH state machine with configurable delays.
//! * A command ring consumer that follows Link TRBs and cycle bits,
//!   executes every command with the specification's validation and
//!   completion codes, and honours CRCR Command Abort.
//! * An event ring producer over the ERST with cycle bit, ERDP tracking,
//!   Event Ring Full, IMAN.IP/IE, EHB and the interrupt line.
//! * Device slots with contexts read and written at 32- or 64-byte size.
//! * A root hub with configurable USB 2 and USB 3 port counts, attachable
//!   [`VirtualDevice`]s, and the port state transitions of section 4.19.
//! * Transfer ring consumers per endpoint executing Setup / Data / Status,
//!   Normal, Isoch, Event Data, No Op and Link TRBs against the device model (standard
//!   requests plus loopback pairs, or devices from `halos-usb-model` with
//!   the optional `classes` feature).
//! * Frame IDs and SIA with a microframe clock, isochronous transfers
//!   across fragmented DMA buffers, BEI and delayed completion after
//!   an injected isochronous transaction error.
//! * Fault injection: stalls, short packets, transaction errors, NAK
//!   forever, a stuck command ring, dropped command events, forced command
//!   completion codes, a dropped Command Ring Stopped event, disconnect at
//!   any time, Host Controller Error.
//!
//! Everything is `std` and allocating; nothing here is linked into a kernel.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
#![allow(clippy::struct_excessive_bools, clippy::cast_possible_truncation)]
// A register-file model is a table of named constants and match arms that
// happen to coincide; these pedantic lints fight that shape.
#![allow(
    clippy::wildcard_imports,
    clippy::match_same_arms,
    clippy::too_many_arguments,
    clippy::needless_continue,
    clippy::too_many_lines,
    clippy::cognitive_complexity
)]

pub mod audit;
mod engine;
#[cfg(feature = "classes")]
pub mod fixture;
pub mod layout;
pub mod pci;
mod routing;
pub mod usbdev;

use std::time::Duration;

use sim::Ctx;
use sim::regfile::DwordRegs;
use sim::{Bus, Device, Instant, Width};

pub use usbdev::{BulkResult, ControlResult, DeviceFaults, DeviceSpeed, VirtualDevice};

use layout::*;

/// How the modelled controller is built.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Number of device slots (HCSPARAMS1.MaxSlots).
    pub max_slots: u8,
    /// USB 2 root hub ports (ports 1..=usb2_ports).
    pub usb2_ports: u8,
    /// USB 3 root hub ports (the ports after the USB 2 ones).
    pub usb3_ports: u8,
    /// 64-byte contexts (HCCPARAMS1.CSZ).
    pub csz64: bool,
    /// HCIVERSION.
    pub hci_version: u16,
    /// Scratchpad buffers required (HCSPARAMS2).
    pub scratchpad_count: u32,
    /// Number of interrupter register sets.
    pub max_interrupters: u16,
    /// HCSPARAMS2.ERST Max exponent.
    pub erst_max_exp: u8,
    /// 64-bit addressing capability.
    pub ac64: bool,
    /// USB Legacy Support capability, with the BIOS semaphore initially
    /// owned and released this long after the OS asks (`None` = no
    /// capability; `Some(None)` = BIOS never releases).
    pub legacy: Option<Option<Duration>>,
    /// Include Protocol Speed ID entries in the USB 3 capability (USB 3.1
    /// layout with Gen1 and Gen2 PSIs).
    pub usb3_psi: bool,
    /// USB2 Supported Protocol BESL LPM Capability.
    pub usb2_besl: bool,
    /// HCSPARAMS2.IST low nibble including its frame-unit flag.
    pub isoch_threshold: u8,
    /// HCCPARAMS1.CFC. Hosts without contiguous Frame ID capability
    /// accept explicit IDs only at stream start.
    pub cfc: bool,
    /// HCSPARAMS3 U2 latency, microseconds.
    pub u2_latency: u16,
    /// Save and restore busy time.
    pub context_latency: Duration,
    /// HCH follows Run/Stop after this long.
    pub halt_delay: Duration,
    /// HCRST clears this long after being set.
    pub reset_delay: Duration,
    /// CNR clears this long after HCRST clears.
    pub cnr_delay: Duration,
    /// A rung command executes after this long.
    pub command_latency: Duration,
    /// A rung endpoint is serviced after this long.
    pub transfer_latency: Duration,
    /// PR stays set this long.
    pub port_reset_duration: Duration,
    /// USB 3 link training after attach.
    pub link_training: Duration,
    /// Generate the xHCI 1.0 "spurious" Success event for the IOC TRB of a
    /// TD already completed with a Short Packet on an earlier TRB.
    pub spurious_success: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            max_slots: 8,
            usb2_ports: 2,
            usb3_ports: 2,
            csz64: false,
            hci_version: 0x0110,
            scratchpad_count: 2,
            max_interrupters: 2,
            erst_max_exp: 4,
            ac64: true,
            legacy: Some(Some(Duration::from_millis(5))),
            usb3_psi: true,
            usb2_besl: false,
            isoch_threshold: 0,
            cfc: true,
            u2_latency: 0,
            context_latency: Duration::from_micros(200),
            halt_delay: Duration::from_millis(1),
            reset_delay: Duration::from_millis(3),
            cnr_delay: Duration::from_millis(2),
            command_latency: Duration::from_micros(50),
            transfer_latency: Duration::from_micros(50),
            port_reset_duration: Duration::from_millis(20),
            link_training: Duration::from_millis(2),
            spurious_success: true,
        }
    }
}

/// Controller-side fault switches. `*_next_*` fire once and clear.
#[derive(Debug, Clone, Default)]
pub struct Faults {
    /// Ignore command doorbells (the ring reports running but never
    /// executes) until a Command Abort or Command Stop clears this.
    pub stall_command_ring: bool,
    /// Execute the next command but do not write its completion event.
    pub drop_next_command_event: bool,
    /// Complete the next command with this code instead of executing it.
    pub force_next_command_code: Option<u8>,
    /// Do not write the Command Ring Stopped event on abort.
    pub drop_command_stop_event: bool,
    /// Ignore Command Abort entirely (CRR never clears).
    pub ignore_abort: bool,
    /// Do not write the next Transfer Event.
    pub drop_next_transfer_event: bool,
    /// Return a transaction error on the next Isoch TRB.
    pub isoch_transaction_error: bool,
    /// Report a Host Controller Error on the next tick and stop.
    pub raise_hce: bool,
    /// Save/restore handshake stalls.
    pub stall_save: bool,
    /// Restore handshake stalls.
    pub stall_restore: bool,
    /// Controller lost hidden state.
    pub fail_restore: bool,
    /// Ignore PORTSC.LWS strobes.
    pub stall_link: bool,
}

/// A fault to inject ([`XhciModel::inject`]): the controller-side
/// misbehaviours only the model can express. Device-side faults are per
/// device ([`DeviceFaults`]); bus-level ones (an all-ones read, a stuck
/// bit) come from `probe::Faulty` around the register handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Ignore command doorbells until a Command Abort or Stop.
    StallCommandRing,
    /// Execute the next command without writing its completion event.
    DropNextCommandEvent,
    /// Complete the next command with this code instead of executing it.
    ForceNextCommandCode(u8),
    /// Do not write the Command Ring Stopped event on abort.
    DropCommandStopEvent,
    /// Ignore Command Abort (CRR never clears).
    IgnoreAbort,
    /// Do not write the next Transfer Event.
    DropNextTransferEvent,
    /// Error on the first fragment. A chained TD reports its final
    /// completion after an additional transfer latency.
    IsochTransactionError,
    /// Report a Host Controller Error on the next tick and stop.
    RaiseHce,
    /// CSS never completes.
    StallSave,
    /// CRS never completes.
    StallRestore,
    /// CRS completes with USBSTS.SRE.
    LoseContext,
    /// Ignore PORTSC.LWS writes.
    StallLink,
}

/// What the model did, for assertions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Record {
    /// A command executed: TRB type, slot, completion code.
    Command {
        /// TRB type.
        trb_type: u32,
        /// Slot ID in the TRB (or assigned by Enable Slot).
        slot: u8,
        /// Completion code written.
        code: u32,
    },
    /// The command ring was stopped by Command Abort.
    CommandAbort,
    /// A doorbell was rung: slot, target.
    Doorbell(u8, u8),
    /// An event was written to the event ring: TRB type.
    Event(u32),
    /// An event was dropped because the ring was full.
    EventDropped,
    /// HCRST completed.
    Reset,
    /// Controller state saved.
    Saved,
    /// Controller state restored.
    Restored,
    /// SET_ADDRESS delivered to the device on a port.
    SetAddress(u8, u8),
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Endpoint {
    pub state: u32,
    pub ep_type: u32,
    pub max_packet: u16,
    /// Interval exponent in units of 125 microseconds.
    pub interval: u8,
    /// Earliest legal microframe for the next isochronous TD.
    pub iso_next: u64,
    /// Delay the final event after an injected transaction error.
    pub iso_failed: bool,
    /// Next interrupt or isochronous service opportunity.
    pub retry: Option<Instant>,
    pub deq: u64,
    pub ccs: bool,
    pub edtla: u32,
    pub pending: bool,
    pub setup: Option<[u8; 8]>,
    pub out_data: Vec<u8>,
    pub in_data: Option<Vec<u8>>,
    pub control_done: bool,
    /// MaxPStreams from the Endpoint Context (0: no streams).
    pub max_pstreams: u8,
    /// The primary Stream Context Array (LSA), when `max_pstreams > 0`.
    pub stream_array: u64,
    /// The stream whose ring is loaded into `deq`/`ccs` (0: none).
    pub stream: u16,
    /// Streams rung and not yet drained.
    pub pending_streams: Vec<u16>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Slot {
    pub enabled: bool,
    pub state: u32,
    pub port: u8,
    pub route: [u8; 5],
    pub address: u8,
    pub eps: Vec<Endpoint>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct PortState {
    pub portsc: u32,
    pub pmsc: u32,
    pub hlpmc: u32,
    pub device: Option<VirtualDevice>,
    pub reset_end: Option<Instant>,
    pub train_end: Option<Instant>,
    pub warm: bool,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Interrupter {
    pub iman: u32,
    pub imod: u32,
    pub erstsz: u32,
    pub erstba: u64,
    pub erdp: u64,
    pub segments: Vec<(u64, u32)>,
    pub seg: usize,
    pub idx: u32,
    pub pcs: bool,
    pub full: bool,
    pub loaded_from: (u64, u32),
}

/// The modelled controller.
#[derive(Debug)]
pub struct XhciModel {
    /// Configuration.
    pub cfg: ModelConfig,
    /// Fault switches.
    pub faults: Faults,
    /// Everything notable that happened, in order.
    pub records: Vec<Record>,
    pub(crate) usbcmd: u32,
    pub(crate) usbsts: u32,
    pub(crate) dnctrl: u32,
    pub(crate) crcr_ptr: u64,
    pub(crate) crcr_rcs: bool,
    pub(crate) crcr_running: bool,
    pub(crate) dcbaap: u64,
    pub(crate) config: u32,
    pub(crate) legsup: u32,
    pub(crate) legctl: u32,
    pub(crate) ports: Vec<PortState>,
    pub(crate) irs: Vec<Interrupter>,
    pub(crate) slots: Vec<Slot>,
    pub(crate) cmd_deq: u64,
    pub(crate) cmd_ccs: bool,
    pub(crate) now: Instant,
    pub(crate) halt_at: Option<Instant>,
    pub(crate) start_at: Option<Instant>,
    pub(crate) reset_at: Option<Instant>,
    pub(crate) context_at: Option<Instant>,
    pub(crate) saved: Option<Vec<u64>>,
    pub(crate) cnr_at: Option<Instant>,
    pub(crate) legacy_release_at: Option<Instant>,
    pub(crate) cmd_work_at: Option<Instant>,
    pub(crate) xfer_work_at: Option<Instant>,
    pub(crate) port_event_pending: Vec<u8>,
    presence: sim::Presence,
}

impl XhciModel {
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// A controller per `cfg`, halted, with no devices attached.
    pub fn new(cfg: ModelConfig) -> Self {
        let n_ports = cfg.usb2_ports as usize + cfg.usb3_ports as usize;
        let mut m = Self {
            faults: Faults::default(),
            records: Vec::new(),
            usbcmd: 0,
            usbsts: STS_HCH,
            dnctrl: 0,
            crcr_ptr: 0,
            crcr_rcs: false,
            crcr_running: false,
            dcbaap: 0,
            config: 0,
            legsup: 0,
            legctl: 0,
            ports: vec![PortState::default(); n_ports],
            irs: vec![Interrupter::default(); cfg.max_interrupters.max(1) as usize],
            slots: Vec::new(),
            cmd_deq: 0,
            cmd_ccs: true,
            now: Instant::ZERO,
            halt_at: None,
            start_at: None,
            reset_at: None,
            context_at: None,
            saved: None,
            cnr_at: None,
            legacy_release_at: None,
            cmd_work_at: None,
            xfer_work_at: None,
            port_event_pending: Vec::new(),
            presence: sim::Presence::new(MMIO_LEN),
            cfg,
        };
        m.reset_slots();
        for p in &mut m.ports {
            p.portsc = PORT_PP | (PLS_RXDETECT << PORT_PLS_SHIFT);
        }
        if m.cfg.legacy.is_some() {
            // Next pointer: the USB 2 protocol capability four dwords on.
            m.legsup = CAP_LEGACY | (4 << 8) | LEGSUP_BIOS_OWNED;
        }
        m
    }

    /// Inject a controller fault.
    pub fn inject(&mut self, fault: Fault) {
        let f = &mut self.faults;
        match fault {
            Fault::StallCommandRing => f.stall_command_ring = true,
            Fault::DropNextCommandEvent => f.drop_next_command_event = true,
            Fault::ForceNextCommandCode(c) => f.force_next_command_code = Some(c),
            Fault::DropCommandStopEvent => f.drop_command_stop_event = true,
            Fault::IgnoreAbort => f.ignore_abort = true,
            Fault::DropNextTransferEvent => f.drop_next_transfer_event = true,
            Fault::IsochTransactionError => f.isoch_transaction_error = true,
            Fault::RaiseHce => f.raise_hce = true,
            Fault::StallSave => f.stall_save = true,
            Fault::StallRestore => f.stall_restore = true,
            Fault::LoseContext => f.fail_restore = true,
            Fault::StallLink => f.stall_link = true,
        }
    }

    /// Leave the bus (surprise removal): every register reads all ones
    /// and writes go nowhere.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Number of root hub ports.
    pub fn num_ports(&self) -> u8 {
        self.ports.len() as u8
    }
    /// Is `port` (1-based) a USB 3 port?
    pub fn is_usb3_port(&self, port: u8) -> bool {
        port > self.cfg.usb2_ports && port <= self.num_ports()
    }
    /// Context element size in bytes.
    pub fn csz(&self) -> u64 {
        if self.cfg.csz64 { 64 } else { 32 }
    }

    /// Attach `dev` to `port` (1-based). USB 3 devices only on USB 3 ports.
    /// The port reports the connection on the next tick.
    pub fn attach(&mut self, port: u8, dev: VirtualDevice) {
        assert!(port >= 1 && port <= self.num_ports(), "bad port");
        let usb3 = self.is_usb3_port(port);
        assert_eq!(
            dev.speed.is_usb3(),
            usb3,
            "device speed does not match port protocol"
        );
        let p = &mut self.ports[port as usize - 1];
        p.device = Some(dev);
        let now = self.now;
        if usb3 {
            p.train_end = Some(now + self.cfg.link_training);
        } else {
            p.portsc = (p.portsc & !(PORT_PLS_MASK | PORT_SPEED_MASK | PORT_PED))
                | PORT_CCS
                | (PLS_POLLING << PORT_PLS_SHIFT);
            self.port_change(port, PORT_CSC);
        }
    }

    /// Detach whatever is on `port`. Running endpoints of the device's slot
    /// fail their current TRB with USB Transaction Error.
    pub fn detach(&mut self, port: u8, bus: &mut Bus) {
        let idx = port as usize - 1;
        let was_connected = self.ports[idx].portsc & PORT_CCS != 0;
        let was_enabled = self.ports[idx].portsc & PORT_PED != 0;
        self.ports[idx].device = None;
        self.ports[idx].train_end = None;
        self.ports[idx].reset_end = None;
        self.ports[idx].portsc &=
            !(PORT_CCS | PORT_PED | PORT_SPEED_MASK | PORT_PLS_MASK | PORT_PR);
        self.ports[idx].portsc |= PLS_RXDETECT << PORT_PLS_SHIFT;
        if self.presence.is_present() {
            self.fail_slot_transfers(port, bus);
        }
        let mut change = 0;
        if was_connected {
            change |= PORT_CSC;
        }
        if was_enabled {
            change |= PORT_PEC;
        }
        if change != 0 {
            self.port_change(port, change);
        }
    }

    /// The device on `port`, if any.
    pub fn device(&self, port: u8) -> Option<&VirtualDevice> {
        self.ports.get(port as usize - 1)?.device.as_ref()
    }
    /// The device on `port`, mutably.
    pub fn device_mut(&mut self, port: u8) -> Option<&mut VirtualDevice> {
        self.ports.get_mut(port as usize - 1)?.device.as_mut()
    }
    /// A directly attached device addressed by `slot`. With `classes`,
    /// use `slot_function_mut` to reach downstream functions.
    pub fn slot_device(&self, slot: u8) -> Option<&VirtualDevice> {
        let s = self.slots.get(slot as usize)?;
        if !s.enabled || s.port == 0 || s.route[0] != 0 {
            return None;
        }
        self.device(s.port)
    }
    /// Slot state (0 Enabled/Disabled, 1 Default, 2 Addressed, 3 Configured)
    /// or `None` if the slot is not enabled.
    pub fn slot_state(&self, slot: u8) -> Option<u32> {
        let s = self.slots.get(slot as usize)?;
        s.enabled.then_some(s.state)
    }
    /// Endpoint state of `dci` on `slot`.
    pub fn endpoint_state(&self, slot: u8, dci: u8) -> Option<u32> {
        let s = self.slots.get(slot as usize)?;
        s.enabled.then(|| s.eps[dci as usize].state)
    }
    /// Current PORTSC of `port`.
    pub fn portsc(&self, port: u8) -> u32 {
        self.ports[port as usize - 1].portsc
    }
    /// Is the controller running (RS set and HCH clear)?
    pub fn is_running(&self) -> bool {
        self.usbcmd & CMD_RS != 0 && self.usbsts & STS_HCH == 0
    }
    /// Events written so far.
    pub fn events_written(&self) -> usize {
        self.records
            .iter()
            .filter(|r| matches!(r, Record::Event(_)))
            .count()
    }
    /// Commands executed so far.
    pub fn commands(&self) -> Vec<(u32, u8, u32)> {
        self.records
            .iter()
            .filter_map(|r| match r {
                Record::Command {
                    trb_type,
                    slot,
                    code,
                } => Some((*trb_type, *slot, *code)),
                _ => None,
            })
            .collect()
    }

    pub(crate) fn reset_slots(&mut self) {
        self.slots = (0..=self.cfg.max_slots)
            .map(|_| Slot {
                eps: vec![Endpoint::default(); 32],
                ..Slot::default()
            })
            .collect();
    }

    fn cap_read(&self, off: usize) -> u32 {
        let caps = &self.cfg;
        match off {
            HC_CAPBASE => (OP_BASE as u32) | (u32::from(caps.hci_version) << 16),
            HCSPARAMS1 => {
                u32::from(caps.max_slots)
                    | (u32::from(caps.max_interrupters) << 8)
                    | (u32::from(self.num_ports()) << 24)
            }
            HCSPARAMS2 => {
                let sp = caps.scratchpad_count;
                u32::from(caps.isoch_threshold & 0xf)
                    | (u32::from(caps.erst_max_exp) << 4)
                    | ((sp >> 5) & 0x1f) << 21
                    | (sp & 0x1f) << 27
            }
            HCSPARAMS3 => u32::from(caps.u2_latency) << 16,
            HCCPARAMS1 => {
                u32::from(caps.ac64)
                    | (u32::from(caps.csz64) << 2)
                    | (1 << 3) // PPC
                    | (u32::from(caps.cfc) << 11) // CFC
                    | (7 << 12) // MaxPSASize: 2^(7+1) = 256 primary stream contexts
                    | (((XECP_BASE as u32) >> 2) << 16)
            }
            DBOFF => DB_BASE as u32,
            RTSOFF => RT_BASE as u32,
            HCCPARAMS2 => 0,
            _ => 0,
        }
    }

    fn ext_read(&self, off: usize) -> u32 {
        // Legacy support at XECP_BASE (2 dwords); USB2 protocol cap at +0x10;
        // USB3 protocol cap at +0x30 (with PSIs at +0x40, +0x44).
        let rel = off - XECP_BASE;
        let has_legacy = self.cfg.legacy.is_some();
        let usb2_off = if has_legacy { 0x10 } else { 0x00 };
        let usb3_off = usb2_off + 0x20;
        if has_legacy && rel < 0x10 {
            return match rel {
                0x0 => self.legsup,
                0x4 => self.legctl,
                _ => 0,
            };
        }
        let name = u32::from_le_bytes(*b"USB ");
        if self.cfg.usb2_ports > 0 && (usb2_off..usb2_off + 0x20).contains(&rel) {
            let next = if self.cfg.usb3_ports > 0 {
                0x20 >> 2
            } else {
                0
            };
            return match rel - usb2_off {
                0x0 => CAP_PROTOCOL | (next << 8) | (2 << 24),
                0x4 => name,
                0x8 => {
                    1 | (u32::from(self.cfg.usb2_ports) << 8)
                        | (1 << 19)
                        | (u32::from(self.cfg.usb2_besl) << 20)
                } // HLC/BLC
                _ => 0,
            };
        }
        let usb3_base = if self.cfg.usb2_ports > 0 {
            usb3_off
        } else {
            usb2_off
        };
        if self.cfg.usb3_ports > 0 && (usb3_base..usb3_base + 0x20).contains(&rel) {
            let psic = if self.cfg.usb3_psi { 2 } else { 0 };
            let minor = if self.cfg.usb3_psi { 0x10 } else { 0 };
            return match rel - usb3_base {
                0x0 => CAP_PROTOCOL | (minor << 16) | (3 << 24),
                0x4 => name,
                0x8 => {
                    u32::from(self.cfg.usb2_ports + 1)
                        | (u32::from(self.cfg.usb3_ports) << 8)
                        | (psic << 28)
                }
                // PSI: PSIV 4, PSIE 3 (Gb/s), PFD, PSIM 5 -> 5 Gb/s.
                0x10 if self.cfg.usb3_psi => 4 | (3 << 4) | (1 << 8) | (5 << 16),
                // PSI: PSIV 5, Gen2 (LP 1), 10 Gb/s.
                0x14 if self.cfg.usb3_psi => 5 | (3 << 4) | (1 << 8) | (1 << 14) | (10 << 16),
                _ => 0,
            };
        }
        0
    }

    fn read32(&mut self, bus: &mut Bus, off: usize) -> u32 {
        let _ = bus;
        if off < OP_BASE {
            return self.cap_read(off);
        }
        if (XECP_BASE..XECP_BASE + 0x100).contains(&off) {
            return self.ext_read(off);
        }
        if (PORT_BASE..PORT_BASE + PORT_STRIDE * self.ports.len()).contains(&off) {
            let rel = off - PORT_BASE;
            let port = rel / PORT_STRIDE;
            return match rel % PORT_STRIDE {
                PORTSC => self.ports[port].portsc,
                PORTPMSC => self.ports[port].pmsc,
                PORTHLPMC => self.ports[port].hlpmc,
                _ => 0,
            };
        }
        if (OP_BASE..OP_BASE + 0x400).contains(&off) {
            return match off - OP_BASE {
                USBCMD => self.usbcmd,
                USBSTS => self.usbsts,
                PAGESIZE => 1,
                DNCTRL => self.dnctrl,
                // The pointer reads as zero (5.4.5); only the flags show.
                CRCR_LO => u32::from(self.crcr_running) << 3,
                CRCR_HI => 0,
                DCBAAP_LO => self.dcbaap as u32,
                DCBAAP_HI => (self.dcbaap >> 32) as u32,
                CONFIG => self.config,
                _ => 0,
            };
        }
        if (RT_BASE..DB_BASE).contains(&off) {
            let rel = off - RT_BASE;
            if rel == 0 {
                return (self.now.as_nanos() / 125_000) as u32 & 0x3fff;
            }
            if rel >= IR_BASE {
                let n = (rel - IR_BASE) / IR_STRIDE;
                if n < self.irs.len() {
                    let ir = &self.irs[n];
                    return match (rel - IR_BASE) % IR_STRIDE {
                        IMAN => ir.iman,
                        IMOD => ir.imod,
                        ERSTSZ => ir.erstsz,
                        ERSTBA_LO => ir.erstba as u32,
                        ERSTBA_HI => (ir.erstba >> 32) as u32,
                        ERDP_LO => ir.erdp as u32,
                        ERDP_HI => (ir.erdp >> 32) as u32,
                        _ => 0,
                    };
                }
            }
            return 0;
        }
        0
    }

    fn write32(&mut self, bus: &mut Bus, off: usize, v: u32) {
        if off < OP_BASE {
            return; // capability registers are read-only
        }
        if (XECP_BASE..XECP_BASE + 0x100).contains(&off) {
            let rel = off - XECP_BASE;
            if self.cfg.legacy.is_some() {
                if rel == 0 {
                    // HC OS Owned is RW; HC BIOS Owned is RW for the BIOS
                    // (and, as a side-effect of the forced handoff, software
                    // writing 0 clears it as Linux assumes).
                    let os_owned = v & LEGSUP_OS_OWNED;
                    let bios_owned = v & LEGSUP_BIOS_OWNED;
                    self.legsup = (self.legsup & !(LEGSUP_OS_OWNED | LEGSUP_BIOS_OWNED))
                        | os_owned
                        | bios_owned;
                    if os_owned != 0
                        && bios_owned != 0
                        && let Some(Some(d)) = self.cfg.legacy
                    {
                        self.legacy_release_at = Some(self.now + d);
                    }
                } else if rel == 4 {
                    // RW enables in bits 0,4,13,14,15; RO events 16,20; RW1C 29..31.
                    let rw = 0x1 | (1 << 4) | (1 << 13) | (1 << 14) | (1 << 15);
                    self.legctl = (self.legctl & !rw) | (v & rw);
                    self.legctl &= !(v & (0x7 << 29));
                }
            }
            return;
        }
        if (PORT_BASE..PORT_BASE + PORT_STRIDE * self.ports.len()).contains(&off) {
            let rel = off - PORT_BASE;
            let port = (rel / PORT_STRIDE) as u8 + 1;
            let idx = usize::from(port) - 1;
            match rel % PORT_STRIDE {
                PORTSC => self.portsc_write(port, v, bus),
                PORTPMSC if self.is_usb3_port(port) => self.ports[idx].pmsc = v & 0x1ffff,
                PORTPMSC => self.ports[idx].pmsc = v & 0xf001_fff8,
                PORTHLPMC if !self.is_usb3_port(port) && self.cfg.usb2_besl => {
                    self.ports[idx].hlpmc = v & 0x3fff;
                }
                _ => {}
            }
            return;
        }
        if (OP_BASE..OP_BASE + 0x400).contains(&off) {
            match off - OP_BASE {
                USBCMD => self.usbcmd_write(v, bus),
                USBSTS => self.usbsts &= !(v & STS_RW1C),
                DNCTRL => self.dnctrl = v & 0xffff,
                CRCR_LO => self.crcr_write_lo(v, bus),
                CRCR_HI => {
                    // Pointer halves latch only while the ring is stopped (5.4.5).
                    if !self.crcr_running {
                        self.crcr_ptr = (self.crcr_ptr & 0xffff_ffff) | (u64::from(v) << 32);
                        self.cmd_deq = self.crcr_ptr;
                    }
                }
                DCBAAP_LO => self.dcbaap = (self.dcbaap & !0xffff_ffff) | u64::from(v & !0x3f),
                DCBAAP_HI => self.dcbaap = (self.dcbaap & 0xffff_ffff) | (u64::from(v) << 32),
                CONFIG => self.config = v & 0x3ff,
                _ => {}
            }
            return;
        }
        if (RT_BASE..DB_BASE).contains(&off) {
            let rel = off - RT_BASE;
            if rel >= IR_BASE {
                let n = (rel - IR_BASE) / IR_STRIDE;
                if n < self.irs.len() {
                    let reg = (rel - IR_BASE) % IR_STRIDE;
                    let ir = &mut self.irs[n];
                    match reg {
                        IMAN => {
                            // IP is RW1C, IE is RW.
                            if v & IMAN_IP != 0 {
                                ir.iman &= !IMAN_IP;
                            }
                            ir.iman = (ir.iman & !IMAN_IE) | (v & IMAN_IE);
                        }
                        IMOD => ir.imod = v,
                        ERSTSZ => ir.erstsz = v & 0xffff,
                        ERSTBA_LO => ir.erstba = (ir.erstba & !0xffff_ffff) | u64::from(v & !0x3f),
                        ERSTBA_HI => ir.erstba = (ir.erstba & 0xffff_ffff) | (u64::from(v) << 32),
                        ERDP_LO => {
                            let ehb_clear = v & ERDP_EHB as u32 != 0;
                            let keep_ehb = if ehb_clear { 0 } else { ir.erdp & ERDP_EHB };
                            ir.erdp = (ir.erdp & !0xffff_ffff)
                                | u64::from(v & !(ERDP_EHB as u32))
                                | keep_ehb;
                            self.erdp_moved(n, bus);
                        }
                        ERDP_HI => {
                            ir.erdp = (ir.erdp & 0xffff_ffff) | (u64::from(v) << 32);
                            self.erdp_moved(n, bus);
                        }
                        _ => {}
                    }
                }
            }
            return;
        }
        if (DB_BASE..DB_BASE + 0x400).contains(&off) {
            let slot = ((off - DB_BASE) / DB_STRIDE) as u8;
            self.doorbell(slot, v, bus);
        }
    }

    fn usbcmd_write(&mut self, v: u32, bus: &mut Bus) {
        let old = self.usbcmd;
        self.usbcmd = v & CMD_RW_MASK;
        if v & CMD_HCRST != 0 && self.usbsts & STS_HCH != 0 {
            self.usbcmd |= CMD_HCRST;
            self.usbsts |= STS_CNR;
            self.reset_at = Some(self.now + self.cfg.reset_delay);
        }
        if v & (CMD_CSS | CMD_CRS) != 0 && self.usbsts & STS_HCH != 0 {
            let saving = v & CMD_CSS != 0;
            self.usbsts |= if saving { STS_SSS } else { STS_RSS };
            let stalled = if saving {
                self.faults.stall_save
            } else {
                self.faults.stall_restore
            };
            if !stalled {
                self.context_at = Some(self.now + self.cfg.context_latency);
            }
        }
        if (old ^ v) & CMD_RS != 0 {
            if v & CMD_RS != 0 {
                self.start_at = Some(self.now + self.cfg.halt_delay);
                self.halt_at = None;
            } else {
                self.halt_at = Some(self.now + self.cfg.halt_delay);
                self.start_at = None;
            }
        }
        let _ = bus;
    }

    fn crcr_write64(&mut self, v: u64, bus: &mut Bus) {
        if self.crcr_running {
            if v & CRCR_CA != 0 && !self.faults.ignore_abort {
                self.abort_command_ring(bus);
            } else if v & CRCR_CS != 0 && !self.faults.ignore_abort {
                self.stop_command_ring(bus);
            }
            return;
        }
        self.crcr_ptr = v & !0x3f;
        self.crcr_rcs = v & CRCR_RCS != 0;
        self.cmd_deq = self.crcr_ptr;
        self.cmd_ccs = self.crcr_rcs;
    }

    fn crcr_write_lo(&mut self, v: u32, bus: &mut Bus) {
        let v64 = u64::from(v);
        if self.crcr_running {
            if v64 & CRCR_CA != 0 && !self.faults.ignore_abort {
                self.abort_command_ring(bus);
            } else if v64 & CRCR_CS != 0 && !self.faults.ignore_abort {
                self.stop_command_ring(bus);
            }
            return;
        }
        self.crcr_ptr = (self.crcr_ptr & !0xffff_ffff) | (v64 & !0x3f);
        self.crcr_rcs = v64 & CRCR_RCS != 0;
        self.cmd_deq = self.crcr_ptr;
        self.cmd_ccs = self.crcr_rcs;
    }

    fn portsc_write(&mut self, port: u8, v: u32, bus: &mut Bus) {
        let idx = port as usize - 1;
        let old = self.ports[idx].portsc;
        let mut new = old;
        // RW1C: PED and the change bits.
        new &= !(v & PORT_CHANGE_MASK);
        if v & PORT_PED != 0 && old & PORT_PED != 0 && !self.is_usb3_port(port) {
            new &= !PORT_PED;
            new = (new & !PORT_PLS_MASK) | (PLS_DISABLED << PORT_PLS_SHIFT);
            self.ports[idx].portsc = new;
            self.port_change(port, PORT_PEC);
            new = self.ports[idx].portsc;
        }
        // RWS: PP, PIC, wake enables; PLS only with LWS.
        new = (new & !(PORT_PP | PORT_PIC_MASK | PORT_WAKE_MASK))
            | (v & (PORT_PP | PORT_PIC_MASK | PORT_WAKE_MASK));
        if v & PORT_LWS != 0 && !self.faults.stall_link {
            let pls = (v & PORT_PLS_MASK) >> PORT_PLS_SHIFT;
            let cur = (new & PORT_PLS_MASK) >> PORT_PLS_SHIFT;
            if pls != cur && new & PORT_PED != 0 && (pls == PLS_U0 || pls == PLS_U3 || pls == 15) {
                let target = pls;
                new = (new & !PORT_PLS_MASK) | (target << PORT_PLS_SHIFT);
                self.ports[idx].portsc = new;
                self.port_change(port, PORT_PLC);
                new = self.ports[idx].portsc;
            }
        }
        // RW1S: PR, WPR.
        if v & PORT_PR != 0 && old & PORT_PR == 0 {
            new |= PORT_PR;
            self.ports[idx].reset_end = Some(self.now + self.cfg.port_reset_duration);
            self.ports[idx].warm = false;
        }
        if v & PORT_WPR != 0 && self.is_usb3_port(port) && old & PORT_PR == 0 {
            new |= PORT_PR;
            self.ports[idx].reset_end = Some(self.now + self.cfg.port_reset_duration);
            self.ports[idx].warm = true;
        }
        self.ports[idx].portsc = new;
        let _ = bus;
    }

    /// Set change bits on a port; a 0 -> 1 transition of the OR of all
    /// change bits raises a Port Status Change Event (4.19.2).
    pub(crate) fn port_change(&mut self, port: u8, bits: u32) {
        let idx = port as usize - 1;
        let before = self.ports[idx].portsc & PORT_CHANGE_MASK;
        self.ports[idx].portsc |= bits & PORT_CHANGE_MASK;
        if before == 0 && bits & PORT_CHANGE_MASK != 0 && !self.port_event_pending.contains(&port) {
            self.port_event_pending.push(port);
        }
    }

    // Visible settings the OS must reestablish before CRS.
    pub(crate) fn register_image(&self) -> Vec<u64> {
        let mut v = vec![
            u64::from(self.usbcmd),
            u64::from(self.dnctrl),
            self.dcbaap,
            u64::from(self.config),
            self.crcr_ptr,
            u64::from(self.crcr_rcs),
        ];
        for ir in &self.irs {
            v.extend([
                u64::from(ir.iman & IMAN_IE),
                u64::from(ir.imod),
                u64::from(ir.erstsz),
                ir.erstba,
                ir.erdp & !ERDP_EHB,
            ]);
        }
        v
    }

    /// Model a power-gated interval after CSS. Only the visible software
    /// registers are lost. CRS validates the reprogrammed image.
    pub fn gate_power(&mut self) {
        assert!(self.saved.is_some() && !self.is_running());
        self.usbcmd = 0;
        self.dnctrl = 0;
        self.config = 0;
        self.dcbaap = 0;
        self.crcr_ptr = 0;
        self.crcr_rcs = false;
        for ir in &mut self.irs {
            ir.iman &= IMAN_IP;
            ir.imod = 0;
            ir.erstsz = 0;
            ir.erstba = 0;
            ir.erdp &= ERDP_EHB;
        }
        self.usbsts |= STS_CNR;
        self.cnr_at = Some(self.now + self.cfg.cnr_delay);
    }
    /// A device initiates resume. USB 2 awaits host K signalling,
    /// SuperSpeed trains directly to U0.
    pub fn remote_wake(&mut self, port: u8) {
        let idx = usize::from(port) - 1;
        let next = if self.is_usb3_port(port) {
            PLS_U0
        } else {
            PLS_RESUME
        };
        let v = self.ports[idx].portsc;
        assert_eq!((v & PORT_PLS_MASK) >> PORT_PLS_SHIFT, PLS_U3);
        self.ports[idx].portsc = (v & !PORT_PLS_MASK) | (next << PORT_PLS_SHIFT);
        self.port_change(port, PORT_PLC);
    }
    fn next_deadline(&self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        let mut consider = |t: Option<Instant>| {
            if let Some(t) = t {
                next = Some(next.map_or(t, |n| n.min(t)));
            }
        };
        consider(self.halt_at);
        consider(self.start_at);
        consider(self.reset_at);
        consider(self.context_at);
        consider(self.cnr_at);
        consider(self.legacy_release_at);
        consider(self.cmd_work_at);
        consider(self.xfer_work_at);
        for p in &self.ports {
            consider(p.reset_end);
            consider(p.train_end);
        }
        if !self.port_event_pending.is_empty() && self.is_running() {
            consider(Some(self.now));
        }
        next
    }
}

impl DwordRegs for XhciModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.read32(cx, offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write32(cx, offset, value);
    }
}

impl Device for XhciModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.now = cx.now();
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        // The bus can be idle for a long time after the last tick. Start
        // every delay at the actual write, including PR, WPR and HCRST.
        self.now = cx.now();
        // A native 64-bit write of CRCR is atomic: the abort/stop bits are
        // processed and the pointer latches only if the ring was stopped.
        // Everything else is dwords; narrow writes only make sense on plain
        // RW registers and merge.
        if width == Width::W64 && offset == OP_BASE + CRCR_LO {
            self.crcr_write64(value, cx);
        } else {
            self.write_dwords(cx, offset, width, value);
        }
        if let Some(deadline) = self.next_deadline() {
            cx.wake_at(deadline);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        self.now = now;
        self.run_timers(cx);
        self.next_deadline()
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.usbcmd & CMD_INTE != 0
            && self
                .irs
                .iter()
                .any(|ir| ir.iman & IMAN_IE != 0 && ir.iman & IMAN_IP != 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inject_sets_faults_and_vanish_floats_the_bus() {
        let mut m = XhciModel::new(ModelConfig::default());
        let mut cx = Ctx::new(sim::DMA_BASE);
        assert_eq!(
            m.mmio_read(&mut cx, HC_CAPBASE, Width::W32) & 0xff,
            OP_BASE as u64
        );
        m.inject(Fault::ForceNextCommandCode(7));
        m.inject(Fault::RaiseHce);
        assert_eq!(m.faults.force_next_command_code, Some(7));
        assert!(m.faults.raise_hce);
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, HC_CAPBASE, Width::W32), 0xffff_ffff);
        assert_eq!(
            m.mmio_read(&mut cx, OP_BASE + USBSTS, Width::W32),
            0xffff_ffff
        );
        m.mmio_write(&mut cx, OP_BASE + USBCMD, Width::W32, 1);
        assert_eq!(m.usbcmd, 0, "writes go nowhere");
    }
}
