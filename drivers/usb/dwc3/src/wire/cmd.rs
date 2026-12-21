//! Device endpoint commands (`DEPCMD`, databook 6.3.2.5) and the device
//! generic command (`DGCMD`), as values: what to write to
//! `DEPCMDPAR0..2` and `DEPCMD`, and how a finished command's status reads
//! (`dwc3_send_gadget_ep_cmd()`, `dwc3_gadget_set_ep_config()`,
//! `dwc3_gadget_set_xfer_resource()`, `dwc3_gadget_start_config()`,
//! `__dwc3_stop_active_transfer()`, `dwc3_send_clear_stall_ep_cmd()`).

use crate::regs::Depcmd;

/// `DWC3_DEPCMD_SETEPCONFIG`.
pub const DEPCMD_SETEPCONFIG: u32 = 0x01;
/// `DWC3_DEPCMD_SETTRANSFRESOURCE`.
pub const DEPCMD_SETTRANSFRESOURCE: u32 = 0x02;
/// `DWC3_DEPCMD_GETEPSTATE` (`GETSEQNUMBER` before 1.94a).
pub const DEPCMD_GETEPSTATE: u32 = 0x03;
/// `DWC3_DEPCMD_SETSTALL`.
pub const DEPCMD_SETSTALL: u32 = 0x04;
/// `DWC3_DEPCMD_CLEARSTALL`.
pub const DEPCMD_CLEARSTALL: u32 = 0x05;
/// `DWC3_DEPCMD_STARTTRANSFER`.
pub const DEPCMD_STARTTRANSFER: u32 = 0x06;
/// `DWC3_DEPCMD_UPDATETRANSFER`.
pub const DEPCMD_UPDATETRANSFER: u32 = 0x07;
/// `DWC3_DEPCMD_ENDTRANSFER`.
pub const DEPCMD_ENDTRANSFER: u32 = 0x08;
/// `DWC3_DEPCMD_DEPSTARTCFG`.
pub const DEPCMD_DEPSTARTCFG: u32 = 0x09;

/// `DWC3_DEPCMD_TYPE_*` / `usb_endpoint_type()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum EpType {
    /// `USB_ENDPOINT_XFER_CONTROL`.
    Control = 0,
    /// `USB_ENDPOINT_XFER_ISOC`.
    Isochronous = 1,
    /// `USB_ENDPOINT_XFER_BULK`.
    Bulk = 2,
    /// `USB_ENDPOINT_XFER_INT`.
    Interrupt = 3,
}

impl EpType {
    /// From `bmAttributes` bits 1:0.
    #[must_use]
    pub const fn from_attributes(attributes: u8) -> Self {
        match attributes & 3 {
            0 => Self::Control,
            1 => Self::Isochronous,
            2 => Self::Bulk,
            _ => Self::Interrupt,
        }
    }
}

/// `DWC3_DEPCFG_ACTION_*` (1.94a and later).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ConfigAction {
    /// `DWC3_DEPCFG_ACTION_INIT`.
    Init,
    /// `DWC3_DEPCFG_ACTION_RESTORE`.
    Restore,
    /// `DWC3_DEPCFG_ACTION_MODIFY`: change max packet / burst after
    /// Connect Done.
    Modify,
}

/// DEPCFG parameter 0 and 1 bits (`gadget.h`).
pub mod depcfg {
    /// `DWC3_DEPCFG_EP_TYPE(n)`.
    pub const EP_TYPE_SHIFT: u32 = 1;
    /// `DWC3_DEPCFG_MAX_PACKET_SIZE(n)`.
    pub const MAX_PACKET_SIZE_SHIFT: u32 = 3;
    /// `DWC3_DEPCFG_FIFO_NUMBER(n)`.
    pub const FIFO_NUMBER_SHIFT: u32 = 17;
    /// `DWC3_DEPCFG_BURST_SIZE(n)`.
    pub const BURST_SIZE_SHIFT: u32 = 22;
    /// `DWC3_DEPCFG_ACTION_*` at bit 30.
    pub const ACTION_SHIFT: u32 = 30;
    /// `DWC3_DEPCFG_XFER_COMPLETE_EN`.
    pub const XFER_COMPLETE_EN: u32 = 1 << 8;
    /// `DWC3_DEPCFG_XFER_IN_PROGRESS_EN`.
    pub const XFER_IN_PROGRESS_EN: u32 = 1 << 9;
    /// `DWC3_DEPCFG_XFER_NOT_READY_EN`.
    pub const XFER_NOT_READY_EN: u32 = 1 << 10;
    /// `DWC3_DEPCFG_FIFO_ERROR_EN`.
    pub const FIFO_ERROR_EN: u32 = 1 << 11;
    /// `DWC3_DEPCFG_STREAM_EVENT_EN`.
    pub const STREAM_EVENT_EN: u32 = 1 << 13;
    /// `DWC3_DEPCFG_BINTERVAL_M1(n)`.
    pub const BINTERVAL_M1_SHIFT: u32 = 16;
    /// `DWC3_DEPCFG_STREAM_CAPABLE`.
    pub const STREAM_CAPABLE: u32 = 1 << 24;
    /// `DWC3_DEPCFG_EP_NUMBER(n)`.
    pub const EP_NUMBER_SHIFT: u32 = 25;
}

/// What `dwc3_gadget_set_ep_config()` needs to know about an endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EpConfig {
    /// The physical endpoint (`dep->number`).
    pub number: u8,
    /// `usb_endpoint_type(desc)`.
    pub kind: EpType,
    /// `usb_endpoint_maxp(desc)` (bits 10:0 of wMaxPacketSize).
    pub max_packet: u16,
    /// `dep->endpoint.maxburst` (1..=16), used at SuperSpeed only.
    pub max_burst: u8,
    /// `desc->bInterval` (0 for none).
    pub interval: u8,
    /// The connection runs at SuperSpeed or faster
    /// (`gadget->speed >= USB_SPEED_SUPER`).
    pub superspeed: bool,
    /// The connection runs at full speed (`USB_SPEED_FULL`).
    pub full_speed: bool,
    /// The endpoint has bulk streams (`usb_ss_max_streams(comp_desc)`).
    pub streams: bool,
    /// `action`.
    pub action: ConfigAction,
}

impl EpConfig {
    /// Is this an IN endpoint (`dep->direction`, bit 0 of the physical
    /// number)?
    #[must_use]
    pub const fn is_in(&self) -> bool {
        self.number & 1 == 1
    }
    /// DEPCMDPAR0..2 for Set Endpoint Configuration
    /// (`dwc3_gadget_set_ep_config()`), as `[par0, par1, par2]`.
    #[must_use]
    pub const fn params(&self) -> [u32; 3] {
        use depcfg::{
            ACTION_SHIFT, BINTERVAL_M1_SHIFT, BURST_SIZE_SHIFT, EP_NUMBER_SHIFT, EP_TYPE_SHIFT,
            FIFO_NUMBER_SHIFT, MAX_PACKET_SIZE_SHIFT, STREAM_CAPABLE, STREAM_EVENT_EN,
            XFER_COMPLETE_EN, XFER_IN_PROGRESS_EN, XFER_NOT_READY_EN,
        };
        let mut p0 = ((self.kind as u32 & 3) << EP_TYPE_SHIFT)
            | ((self.max_packet as u32 & 0x7ff) << MAX_PACKET_SIZE_SHIFT);
        if self.superspeed {
            let burst = if self.max_burst == 0 {
                0
            } else {
                self.max_burst - 1
            };
            p0 |= (burst as u32 & 0xf) << BURST_SIZE_SHIFT;
        }
        p0 |= match self.action {
            ConfigAction::Init => 0,
            ConfigAction::Restore => 1 << ACTION_SHIFT,
            ConfigAction::Modify => 2 << ACTION_SHIFT,
        };
        let control = matches!(self.kind, EpType::Control);
        let isoc = matches!(self.kind, EpType::Isochronous);
        let mut p1 = if control { XFER_COMPLETE_EN } else { 0 };
        if self.number <= 1 || isoc {
            p1 |= XFER_NOT_READY_EN;
        }
        if self.streams && matches!(self.kind, EpType::Bulk) {
            p1 |= STREAM_CAPABLE | XFER_COMPLETE_EN | STREAM_EVENT_EN;
        }
        if !control {
            p1 |= XFER_IN_PROGRESS_EN;
        }
        p1 |= (self.number as u32 & 0x1f) << EP_NUMBER_SHIFT;
        // "We must use the lower 16 TX FIFOs even though HW might have more"
        if self.is_in() {
            p0 |= ((self.number >> 1) as u32 & 0x1f) << FIFO_NUMBER_SHIFT;
        }
        if self.interval != 0 {
            // "Valid range for DEPCFG.bInterval_m1 is from 0 to 13."
            let m1 = if self.interval - 1 > 13 {
                13
            } else {
                self.interval - 1
            };
            p1 |= (m1 as u32) << BINTERVAL_M1_SHIFT;
        }
        [p0, p1, 0]
    }

    /// `dep->interval`: the service interval in (micro)frames
    /// (`1 << (bInterval - 1)`, or `bInterval` frames for a full-speed
    /// interrupt endpoint). 0 when `bInterval` is 0; exponents are clamped
    /// at 16 like the hardware field.
    #[must_use]
    pub const fn service_interval(&self) -> u32 {
        if self.interval == 0 {
            0
        } else if matches!(self.kind, EpType::Interrupt) && self.full_speed {
            self.interval as u32
        } else {
            let e = if self.interval - 1 > 15 {
                15
            } else {
                self.interval - 1
            };
            1 << e
        }
    }
}

/// One endpoint command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EpCmd {
    /// `DWC3_DEPCMD_DEPSTARTCFG` with `XferRscIdx` 0 (all endpoints, at
    /// power-on) or 2 (non-control, at SET_CONFIGURATION)
    /// (`dwc3_gadget_start_config()`).
    StartConfig {
        /// 0 or 2.
        resource: u8,
    },
    /// `DWC3_DEPCMD_SETEPCONFIG`.
    SetEpConfig(EpConfig),
    /// Endpoint routed to a hardware offload consumer with transfer
    /// complete, progress and FIFO error events.
    SetOffloadConfig {
        /// Endpoint parameters.
        config: EpConfig,
        /// Event interrupter number, bits 4 through 0.
        interrupt: u8,
    },
    /// `DWC3_DEPCMD_SETTRANSFRESOURCE` with one resource
    /// (`DWC3_DEPXFERCFG_NUM_XFER_RES(1)`).
    SetTransferResource,
    /// `DWC3_DEPCMD_STARTTRANSFER` at the TRB at `trb`; `param` is the
    /// stream id or the isochronous frame.
    StartTransfer {
        /// Bus address of the first TRB.
        trb: u64,
        /// `DWC3_DEPCMD_PARAM(..)`.
        param: u16,
    },
    /// Start a chain that needs a separate command completion event.
    StartTransferIoc {
        /// Descriptor address.
        trb: u64,
    },
    /// `DWC3_DEPCMD_UPDATETRANSFER` on transfer resource `resource`. For a
    /// non-isochronous endpoint it is issued as Linux does, as a "No
    /// Response Update Transfer" (no `CMDACT`, no `CMDIOC`): nothing to
    /// wait for.
    UpdateTransfer {
        /// The transfer resource index Start Transfer returned.
        resource: u8,
        /// The endpoint is isochronous (the command then waits).
        isochronous: bool,
    },
    /// `DWC3_DEPCMD_ENDTRANSFER` on `resource`.
    EndTransfer {
        /// The transfer resource index.
        resource: u8,
        /// `DWC3_DEPCMD_HIPRI_FORCERM`.
        force: bool,
        /// `DWC3_DEPCMD_CMDIOC`: report completion with an endpoint
        /// Command Complete event.
        interrupt: bool,
    },
    /// `DWC3_DEPCMD_SETSTALL`.
    SetStall,
    /// `DWC3_DEPCMD_CLEARSTALL`, with `DWC3_DEPCMD_CLEARPENDIN` for an IN
    /// endpoint at SuperSpeed on 2.60a and later (STAR 9000614252).
    ClearStall {
        /// Set `CLEARPENDIN`.
        clear_pending_in: bool,
    },
    /// `DWC3_DEPCMD_GETEPSTATE`.
    GetEpState,
}

/// An [`EpCmd`] as register writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Encoded {
    /// `DEPCMDPAR0`, `DEPCMDPAR1`, `DEPCMDPAR2`.
    pub params: [u32; 3],
    /// Whether the parameter registers are written at all (Linux skips
    /// them for Update Transfer, where they are reserved).
    pub write_params: bool,
    /// The `DEPCMD` value, with `CMDACT` set when the command responds.
    pub cmd: Depcmd,
}

impl Encoded {
    /// Does the controller answer (clear `CMDACT`)? A No Response Update
    /// Transfer does not.
    #[must_use]
    pub const fn responds(&self) -> bool {
        self.cmd.is_set(Depcmd::CMDACT)
    }
    /// Is this an End Transfer without `CMDIOC` (Linux waits 1 ms after
    /// it instead of for an event)?
    #[must_use]
    pub const fn is_silent_end(&self) -> bool {
        self.cmd.get(Depcmd::CMD) == DEPCMD_ENDTRANSFER && !self.cmd.is_set(Depcmd::CMDIOC)
    }
}

impl EpCmd {
    /// The command type (`DWC3_DEPCMD_CMD(x)`).
    #[must_use]
    pub const fn kind(&self) -> u32 {
        match self {
            Self::StartConfig { .. } => DEPCMD_DEPSTARTCFG,
            Self::SetEpConfig(_) | Self::SetOffloadConfig { .. } => DEPCMD_SETEPCONFIG,
            Self::SetTransferResource => DEPCMD_SETTRANSFRESOURCE,
            Self::StartTransfer { .. } | Self::StartTransferIoc { .. } => DEPCMD_STARTTRANSFER,
            Self::UpdateTransfer { .. } => DEPCMD_UPDATETRANSFER,
            Self::EndTransfer { .. } => DEPCMD_ENDTRANSFER,
            Self::SetStall => DEPCMD_SETSTALL,
            Self::ClearStall { .. } => DEPCMD_CLEARSTALL,
            Self::GetEpState => DEPCMD_GETEPSTATE,
        }
    }

    /// The register writes (`dwc3_send_gadget_ep_cmd()`).
    #[must_use]
    pub const fn encode(&self) -> Encoded {
        let mut params = [0u32; 3];
        let mut cmd = Depcmd(0).with(Depcmd::CMD, self.kind());
        let mut responds = true;
        match *self {
            Self::StartConfig { resource } => {
                cmd = cmd.with(Depcmd::PARAM, resource as u32);
            }
            Self::SetEpConfig(c) => params = c.params(),
            Self::SetOffloadConfig { config, interrupt } => {
                params = config.params();
                params[1] |= depcfg::XFER_COMPLETE_EN
                    | depcfg::XFER_IN_PROGRESS_EN
                    | depcfg::FIFO_ERROR_EN
                    | (interrupt as u32 & 31);
            }
            Self::StartTransferIoc { trb } => {
                params[0] = (trb >> 32) as u32;
                params[1] = trb as u32;
                cmd = cmd.with(Depcmd::CMDIOC, 1);
            }
            Self::SetTransferResource => params[0] = 1,
            Self::StartTransfer { trb, param } => {
                params[0] = (trb >> 32) as u32;
                params[1] = trb as u32;
                cmd = cmd.with(Depcmd::PARAM, param as u32);
            }
            Self::UpdateTransfer {
                resource,
                isochronous,
            } => {
                cmd = cmd.with(Depcmd::PARAM, resource as u32);
                responds = isochronous;
                if !isochronous {
                    cmd = cmd.without(Depcmd::CMDIOC);
                }
            }
            Self::EndTransfer {
                resource,
                force,
                interrupt,
            } => {
                cmd = cmd.with(Depcmd::PARAM, resource as u32);
                if force {
                    cmd = cmd.with(Depcmd::HIPRI_FORCERM, 1);
                }
                if interrupt {
                    cmd = cmd.with(Depcmd::CMDIOC, 1);
                }
            }
            Self::ClearStall { clear_pending_in } => {
                if clear_pending_in {
                    cmd = cmd.with(Depcmd::HIPRI_FORCERM, 1);
                }
            }
            Self::SetStall | Self::GetEpState => {}
        }
        if responds {
            cmd = cmd.with(Depcmd::CMDACT, 1);
        }
        Encoded {
            params,
            write_params: !matches!(self, Self::UpdateTransfer { .. }),
            cmd,
        }
    }
}

/// `DWC3_DEPCMD_STATUS(x)` of a finished command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CmdStatus {
    /// 0: success.
    Ok,
    /// `DEPEVT_TRANSFER_NO_RESOURCE` (1): "No resource".
    NoResource,
    /// `DEPEVT_TRANSFER_BUS_EXPIRY` (2): an isochronous start in the past
    /// (Linux returns `-EAGAIN`).
    BusExpiry,
    /// Anything else ("UNKNOWN cmd status").
    Unknown(u8),
}

impl CmdStatus {
    /// Decode the status field.
    #[must_use]
    pub const fn from_raw(v: u32) -> Self {
        match v & 0xf {
            0 => Self::Ok,
            1 => Self::NoResource,
            2 => Self::BusExpiry,
            r => Self::Unknown(r as u8),
        }
    }
}

/// A finished endpoint command, read back from `DEPCMD`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CmdDone {
    /// The physical endpoint.
    pub ep: u8,
    /// The command type that finished.
    pub kind: u32,
    /// Its status.
    pub status: CmdStatus,
    /// `DWC3_DEPCMD_GET_RSC_IDX(x)`: the transfer resource index (after
    /// Start Transfer).
    pub resource: u8,
}

impl CmdDone {
    /// Decode a `DEPCMD` read with `CMDACT` clear after issuing `kind`.
    #[must_use]
    pub const fn from_reg(ep: u8, kind: u32, reg: Depcmd) -> Self {
        Self {
            ep,
            kind,
            status: CmdStatus::from_raw(reg.get(Depcmd::STATUS)),
            resource: (reg.get(Depcmd::PARAM) & 0x7f) as u8,
        }
    }
}

/// Device generic commands (`DWC3_DGCMD_*`).
pub mod dgcmd {
    /// `DWC3_DGCMD_SET_LMP`.
    pub const SET_LMP: u32 = 0x01;
    /// `DWC3_DGCMD_SET_PERIODIC_PAR`: the SET_SEL result.
    pub const SET_PERIODIC_PAR: u32 = 0x02;
    /// `DWC3_DGCMD_XMIT_FUNCTION`.
    pub const XMIT_FUNCTION: u32 = 0x03;
    /// `DWC3_DGCMD_SET_SCRATCHPAD_ADDR_LO`.
    pub const SET_SCRATCHPAD_ADDR_LO: u32 = 0x04;
    /// `DWC3_DGCMD_SET_SCRATCHPAD_ADDR_HI`.
    pub const SET_SCRATCHPAD_ADDR_HI: u32 = 0x05;
    /// `DWC3_DGCMD_DEV_NOTIFICATION`.
    pub const DEV_NOTIFICATION: u32 = 0x07;
    /// `DWC3_DGCMDPAR_DN_FUNC_WAKE | DWC3_DGCMDPAR_INTF_SEL`.
    #[must_use]
    pub const fn function_wake(interface: u8) -> u32 {
        1 | ((interface as u32) << 4)
    }
    /// `DWC3_DGCMD_SELECTED_FIFO_FLUSH`.
    pub const SELECTED_FIFO_FLUSH: u32 = 0x09;
    /// `DWC3_DGCMD_ALL_FIFO_FLUSH`.
    pub const ALL_FIFO_FLUSH: u32 = 0x0a;
    /// `DWC3_DGCMD_SET_ENDPOINT_NRDY`.
    pub const SET_ENDPOINT_NRDY: u32 = 0x0c;
    /// `DWC3_DGCMD_SET_ENDPOINT_PRIME`.
    pub const SET_ENDPOINT_PRIME: u32 = 0x0d;
}

/// The SET_SEL payload (`dwc3_ep0_set_sel_cmpl()`'s `struct timing`) and
/// the periodic parameter it programs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SelTiming {
    /// U1 system exit latency.
    pub u1sel: u8,
    /// U1 device-to-host exit latency.
    pub u1pel: u8,
    /// U2 system exit latency.
    pub u2sel: u16,
    /// U2 device-to-host exit latency.
    pub u2pel: u16,
}

impl SelTiming {
    /// Decode the six-byte SET_SEL data stage.
    #[must_use]
    pub const fn from_bytes(b: &[u8; 6]) -> Self {
        Self {
            u1sel: b[0],
            u1pel: b[1],
            u2sel: u16::from_le_bytes([b[2], b[3]]),
            u2pel: u16::from_le_bytes([b[4], b[5]]),
        }
    }
    /// The `DWC3_DGCMD_SET_PERIODIC_PAR` parameter: the PEL of the deepest
    /// enabled U state (U1 wins as Linux checks it last), 0 above 125
    /// ("if parameter is greater than 125, a value of zero should be
    /// programmed").
    #[must_use]
    pub const fn periodic_param(&self, u1_enabled: bool, u2_enabled: bool) -> u32 {
        let mut p = 0u32;
        if u2_enabled {
            p = self.u2pel as u32;
        }
        if u1_enabled {
            p = self.u1pel as u32;
        }
        if p > 125 { 0 } else { p }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn bulk_in(number: u8, mps: u16, ss: bool) -> EpConfig {
        EpConfig {
            number,
            kind: EpType::Bulk,
            max_packet: mps,
            max_burst: if ss { 4 } else { 0 },
            interval: 0,
            superspeed: ss,
            full_speed: false,
            streams: false,
            action: ConfigAction::Init,
        }
    }

    #[test]
    fn ep0_config_matches_linux() {
        // ep0 OUT at init: control, 512, XferComplete + XferNotReady.
        let c = EpConfig {
            number: 0,
            kind: EpType::Control,
            max_packet: 512,
            max_burst: 1,
            interval: 0,
            superspeed: false,
            full_speed: false,
            streams: false,
            action: ConfigAction::Init,
        };
        assert_eq!(c.params(), [512 << 3, (1 << 8) | (1 << 10), 0]);
        // ep0 IN (number 1) uses TX FIFO 0 and EP number 1.
        let c1 = EpConfig { number: 1, ..c };
        assert_eq!(c1.params()[1], (1 << 8) | (1 << 10) | (1 << 25));
    }

    #[test]
    fn bulk_config() {
        // ep1 IN (physical 3), SuperSpeed 1024 burst 4.
        let p = bulk_in(3, 1024, true).params();
        assert_eq!(p[0], (2 << 1) | (1024 << 3) | (1 << 17) | (3 << 22));
        assert_eq!(p[1], (1 << 9) | (3 << 25));
    }

    #[test]
    fn no_response_update() {
        let e = EpCmd::UpdateTransfer {
            resource: 5,
            isochronous: false,
        }
        .encode();
        assert!(!e.responds());
        assert!(!e.write_params);
        assert_eq!(e.cmd.0, 0x0005_0007);
        let s = EpCmd::StartTransfer {
            trb: 0x1_0000_2000,
            param: 0,
        }
        .encode();
        assert_eq!(s.params, [1, 0x2000, 0]);
        assert_eq!(s.cmd.0, 0x406);
        let end = EpCmd::EndTransfer {
            resource: 3,
            force: false,
            interrupt: true,
        }
        .encode();
        assert_eq!(end.cmd.0, 0x0003_0508);
        assert!(!end.is_silent_end());
    }

    #[test]
    fn sel_param() {
        let t = SelTiming::from_bytes(&[10, 20, 0x10, 0, 200, 0]);
        assert_eq!(t.periodic_param(true, true), 20);
        assert_eq!(t.periodic_param(false, true), 0); // 200 > 125
        assert_eq!(t.periodic_param(false, false), 0);
    }

    proptest! {
        /// The fields Linux packs come back out where the databook puts
        /// them, and nothing spills into another field.
        #[test]
        fn ep_config_fields(number in 0u8..32, kind in 0u8..4, mps in 0u16..2048,
                            burst in 1u8..=16, interval: u8, ss: bool, fs: bool, streams: bool) {
            let c = EpConfig {
                number, kind: EpType::from_attributes(kind), max_packet: mps, max_burst: burst,
                interval, superspeed: ss, full_speed: fs, streams, action: ConfigAction::Modify,
            };
            let [p0, p1, p2] = c.params();
            prop_assert_eq!(p2, 0);
            prop_assert_eq!((p0 >> 1) & 3, u32::from(kind));
            prop_assert_eq!((p0 >> 3) & 0x7ff, u32::from(mps));
            prop_assert_eq!(p0 >> 30, 2);
            prop_assert_eq!((p1 >> 25) & 0x1f, u32::from(number));
            let fifo = (p0 >> 17) & 0x1f;
            prop_assert_eq!(fifo, if number & 1 == 1 { u32::from(number >> 1) } else { 0 });
            let burst_field = (p0 >> 22) & 0xf;
            prop_assert_eq!(burst_field, if ss { u32::from(burst - 1) } else { 0 });
            let m1 = (p1 >> 16) & 0xff;
            prop_assert!(m1 <= 13);
            if interval != 0 { prop_assert_eq!(m1, u32::from((interval - 1).min(13))); }
        }

        #[test]
        fn encode_sets_cmd(resource in 0u8..128, force: bool, interrupt: bool) {
            let e = EpCmd::EndTransfer { resource, force, interrupt }.encode();
            prop_assert!(e.responds());
            prop_assert_eq!(e.cmd.get(Depcmd::CMD), DEPCMD_ENDTRANSFER);
            prop_assert_eq!(e.cmd.get(Depcmd::PARAM), u32::from(resource));
            prop_assert_eq!(e.is_silent_end(), !interrupt);
            let d = CmdDone::from_reg(2, DEPCMD_STARTTRANSFER, Depcmd(0).with(Depcmd::PARAM, u32::from(resource)));
            prop_assert_eq!(d.resource, resource);
            prop_assert_eq!(d.status, CmdStatus::Ok);
        }
    }
}
