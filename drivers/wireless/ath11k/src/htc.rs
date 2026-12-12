//! HTC endpoint state (`htc.c`) as a pure value: the endpoint table,
//! credits, the ready / connect / setup-complete handshake, and the
//! receive demultiplexer. It frames and accounts; the Copy Engine pipes
//! move the bytes. The handshake is sync submit/poll:
//!
//! ```text
//! ready  = htc.on_frame(frame)?                      // HtcRx::Ready       (ath11k_htc_wait_target)
//! n      = htc.connect_request(svc::WMI_CONTROL, &mut msg)?; send msg on pipe 0
//! ep     = htc.on_frame(frame)? -> HtcRx::Connected // (ath11k_htc_connect_service)
//! n      = htc.setup_complete(&mut msg)?; send      // (ath11k_htc_start)
//! hdr    = htc.tx_header(ep, len)?                   // credits, sequence (ath11k_htc_send)
//! ```

use crate::error::{Fault, Invalid, Result};
use crate::quirks::Chip;
use crate::wire::htc::{
    self, ConnectResponse, ConnectService, EP_COUNT, FLAG_NEED_CREDIT_UPDATE, Frame, HDR_LEN,
    Header, Ready, SetupComplete, msg, status, svc,
};

/// `ATH11K_HTC_MAX_SERVICE_ALLOC_ENTRIES` is 8; only the WMI control
/// services get credits.
const WMI_SERVICES: [u16; 3] = [
    svc::WMI_CONTROL,
    svc::WMI_CONTROL_MAC1,
    svc::WMI_CONTROL_MAC2,
];

/// One connected endpoint (`struct ath11k_htc_ep`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoint {
    /// `service_id`.
    pub service: u16,
    /// `ul_pipe_id`: the CE pipe it sends on.
    pub ul_pipe: u8,
    /// `dl_pipe_id`: the CE pipe it receives on.
    pub dl_pipe: u8,
    /// `max_ep_message_len`.
    pub max_msg_len: u16,
    /// `tx_credits`.
    pub credits: u32,
    /// `tx_credit_flow_enabled`.
    pub credit_flow: bool,
    /// `seq_no`.
    pub seq: u8,
}

/// Where the handshake is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Waiting for the target's READY.
    WaitReady,
    /// READY seen; services may connect.
    Ready,
    /// A connect request for this service is out (after SETUP_COMPLETE
    /// when `started`).
    Connecting {
        /// The service.
        service: u16,
        /// SETUP_COMPLETE was already sent.
        started: bool,
    },
    /// SETUP_COMPLETE sent.
    Started,
}

/// What a received frame was.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HtcRx {
    /// The target's READY (credit count and size taken).
    Ready(Ready),
    /// A service connected on endpoint `eid`.
    Connected {
        /// The endpoint.
        eid: u8,
        /// Its service.
        service: u16,
    },
    /// Suspend acknowledged (`true`) or refused.
    Suspend(bool),
    /// Payload for a connected endpoint: bytes `start..end` of the frame.
    Data {
        /// Endpoint.
        eid: u8,
        /// Payload start.
        start: usize,
        /// Payload end.
        end: usize,
    },
    /// Only credits (a zero-length frame with a trailer) or an
    /// endpoint-0 message HTC ignores.
    Nothing,
}

/// The HTC state of one device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Htc {
    eps: [Option<Endpoint>; EP_COUNT],
    phase: Phase,
    total_credits: u32,
    credit_size: u32,
    /// `service_alloc_table`: credits per WMI control service.
    alloc: [u32; 3],
    wmi_ep_count: u8,
    credit_flow: bool,
    shadow: bool,
    svc_map: &'static [crate::wire::ce::ServiceToPipe],
}

impl Htc {
    /// `ath11k_htc_init()`: endpoint 0 carries the pseudo control service
    /// (no message is exchanged for it). `wmi_ep_count` is how many WMI
    /// control services will connect (`max_radios` without a preferred
    /// hardware mode).
    pub fn new(chip: &'static Chip, wmi_ep_count: u8) -> Result<Self> {
        let (ul, dl) = chip
            .service_pipes(svc::RSVD_CTRL)
            .ok_or(Invalid::NoService(svc::RSVD_CTRL))?;
        let mut eps = [None; EP_COUNT];
        eps[0] = Some(Endpoint {
            service: svc::RSVD_CTRL,
            ul_pipe: ul,
            dl_pipe: dl,
            max_msg_len: htc::MAX_CTRL_MSG_LEN as u16,
            credits: 0,
            credit_flow: false,
            seq: 0,
        });
        Ok(Self {
            eps,
            phase: Phase::WaitReady,
            total_credits: 0,
            credit_size: 0,
            alloc: [0; 3],
            wmi_ep_count: wmi_ep_count.clamp(1, 3),
            credit_flow: chip.credit_flow,
            shadow: chip.supports_shadow_regs,
            svc_map: chip.svc_map,
        })
    }

    /// The handshake phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Endpoint `eid`.
    pub fn endpoint(&self, eid: u8) -> Option<&Endpoint> {
        self.eps.get(eid as usize)?.as_ref()
    }
    /// The endpoint serving `service`.
    pub fn endpoint_of(&self, service: u16) -> Option<u8> {
        self.eps
            .iter()
            .position(|e| e.is_some_and(|e| e.service == service))
            .map(|i| i as u8)
    }
    /// `target_credit_size`.
    pub const fn credit_size(&self) -> u32 {
        self.credit_size
    }

    fn pipes(&self, service: u16) -> Option<(u8, u8)> {
        let (mut ul, mut dl) = (None, None);
        for e in self.svc_map.iter().filter(|e| e.service == service) {
            use crate::wire::ce::PipeDir;
            match e.dir {
                PipeDir::In => dl = Some(e.pipe),
                PipeDir::Out => ul = Some(e.pipe),
                PipeDir::InOut => (ul, dl) = (Some(e.pipe), Some(e.pipe)),
                _ => {}
            }
        }
        Some((ul?, dl?))
    }

    /// `ath11k_htc_wait_target()` with the message in hand: take the
    /// credits, divide them among the WMI control services.
    fn on_ready(&mut self, r: Ready) -> Result<HtcRx> {
        if r.credit_count == 0 || r.credit_size == 0 {
            return Err(Fault::HtcCredits.into());
        }
        self.total_credits = u32::from(r.credit_count);
        self.credit_size = u32::from(r.credit_size);
        // "For QCA6390, wmi endpoint uses 1 credit to avoid back-to-back write."
        if self.shadow {
            self.total_credits = 1;
        }
        let each = self.total_credits / u32::from(self.wmi_ep_count);
        for i in 0..self.wmi_ep_count as usize {
            self.alloc[i] = each;
        }
        self.phase = Phase::Ready;
        Ok(HtcRx::Ready(r))
    }

    fn credit_allocation(&self, service: u16) -> u32 {
        WMI_SERVICES
            .iter()
            .position(|&s| s == service)
            .filter(|&i| i < self.wmi_ep_count as usize)
            .map_or(0, |i| self.alloc[i])
    }

    /// `ath11k_htc_connect_service()`, first half: lay the connect request
    /// frame (header + `ConnectService`) into `out` (endpoint 0). Send it
    /// on endpoint 0's pipe; the answer comes through
    /// [`on_frame`](Self::on_frame).
    pub fn connect_request(&mut self, service: u16, out: &mut [u8]) -> Result<usize> {
        let started = match self.phase {
            Phase::Ready => false,
            Phase::Started => true,
            _ => return Err(Invalid::State.into()),
        };
        let alloc = self.credit_allocation(service);
        let mut flags = (alloc as u16) << htc::CONN_FLAGS_RECV_ALLOC_SHIFT;
        if !svc::is_wmi_control(service) || !self.credit_flow {
            flags |= htc::CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL;
        }
        let body = ConnectService { service, flags }.encode();
        let n = self.frame(0, &body, out)?;
        self.phase = Phase::Connecting { service, started };
        Ok(n)
    }

    /// `ath11k_htc_start()`: the SETUP_COMPLETE_EX frame.
    pub fn setup_complete(&mut self, out: &mut [u8]) -> Result<usize> {
        if !matches!(self.phase, Phase::Ready) {
            return Err(Invalid::State.into());
        }
        let flags = if self.credit_flow {
            0
        } else {
            htc::GLOBAL_DISABLE_CREDIT_FLOW
        };
        let n = self.frame(0, &SetupComplete { flags }.encode(), out)?;
        self.phase = Phase::Started;
        Ok(n)
    }

    /// Lay a whole frame (header + `payload`) for endpoint `eid` into
    /// `out`, taking credits as [`tx_header`](Self::tx_header) does.
    pub fn frame(&mut self, eid: u8, payload: &[u8], out: &mut [u8]) -> Result<usize> {
        let need = HDR_LEN + payload.len();
        if out.len() < need {
            return Err(Invalid::NoRoom {
                need,
                have: out.len(),
            }
            .into());
        }
        let h = self.tx_header(eid, payload.len())?;
        out[..HDR_LEN].copy_from_slice(&h);
        out[HDR_LEN..need].copy_from_slice(payload);
        Ok(need)
    }

    /// `ath11k_htc_send()` + `ath11k_htc_prepare_tx_skb()`: the header for
    /// a `len`-byte payload on `eid`, taking `DIV_ROUND_UP(len + 8,
    /// credit_size)` credits when the endpoint is flow controlled.
    pub fn tx_header(&mut self, eid: u8, len: usize) -> Result<[u8; HDR_LEN]> {
        let credit_size = self.credit_size;
        let flow = self.credit_flow;
        let ep = self
            .eps
            .get_mut(eid as usize)
            .and_then(Option::as_mut)
            .ok_or(Invalid::Endpoint(eid))?;
        if len > usize::from(ep.max_msg_len.max(htc::MAX_CTRL_MSG_LEN as u16))
            || len + HDR_LEN > htc::MAX_LEN
        {
            return Err(Invalid::TooLong(len).into());
        }
        let mut flags = 0;
        if flow && ep.credit_flow {
            let need = ((len + HDR_LEN) as u32).div_ceil(credit_size.max(1));
            if ep.credits < need {
                return Err(Invalid::NoCredit.into());
            }
            ep.credits -= need;
        }
        if ep.credit_flow {
            flags = FLAG_NEED_CREDIT_UPDATE;
        }
        let seq = ep.seq;
        ep.seq = ep.seq.wrapping_add(1);
        Ok(Header {
            eid,
            flags,
            payload_len: len as u16,
            ctrl0: 0,
            ctrl1: seq,
        }
        .encode())
    }

    /// Give back the credits a send took that the transport then failed to
    /// queue (`err_credits` in `ath11k_htc_send()`).
    pub fn refund(&mut self, eid: u8, len: usize) {
        if let Some(ep) = self.eps.get_mut(eid as usize).and_then(Option::as_mut)
            && self.credit_flow
            && ep.credit_flow
        {
            ep.credits += ((len + HDR_LEN) as u32).div_ceil(self.credit_size.max(1));
        }
    }

    /// `ath11k_htc_rx_completion_handler()`: parse a received frame,
    /// apply its credit trailer, and say what it was.
    pub fn on_frame(&mut self, frame: &[u8]) -> Result<HtcRx> {
        let f = Frame::parse(frame)?;
        let eid = f.hdr.eid;
        if f.trailer.0 != f.trailer.1 && self.credit_flow {
            let eps = &mut self.eps;
            htc::for_each_credit(&frame[f.trailer.0..f.trailer.1], |c| {
                if let Some(Some(ep)) = eps.get_mut(c.eid as usize) {
                    ep.credits += u32::from(c.credits);
                }
            })?;
        }
        // "zero length packet with trailer data, just drop these"
        if f.payload.0 >= f.payload.1 {
            return Ok(HtcRx::Nothing);
        }
        if self.eps[eid as usize].is_none() {
            return Err(htc::HtcError::BadEndpoint(eid).into());
        }
        if eid != 0 {
            return Ok(HtcRx::Data {
                eid,
                start: f.payload.0,
                end: f.payload.1,
            });
        }
        let p = &frame[f.payload.0..f.payload.1];
        match htc::message_id(p)? {
            msg::READY => {
                if self.phase != Phase::WaitReady {
                    return Err(htc::HtcError::UnexpectedMessage(msg::READY).into());
                }
                self.on_ready(Ready::decode(p)?)
            }
            msg::CONNECT_SERVICE_RESP => self.on_connect_response(ConnectResponse::decode(p)?),
            msg::SEND_SUSPEND_COMPLETE => Ok(HtcRx::Suspend(true)),
            msg::NACK_SUSPEND => Ok(HtcRx::Suspend(false)),
            // WAKEUP_FROM_SUSPEND and anything unsolicited are ignored.
            _ => Ok(HtcRx::Nothing),
        }
    }

    fn on_connect_response(&mut self, r: ConnectResponse) -> Result<HtcRx> {
        let Phase::Connecting { service, started } = self.phase else {
            return Err(htc::HtcError::UnexpectedMessage(msg::CONNECT_SERVICE_RESP).into());
        };
        self.phase = if started {
            Phase::Started
        } else {
            Phase::Ready
        };
        if r.status != status::SUCCESS {
            return Err(Fault::HtcConnect {
                service,
                status: r.status,
            }
            .into());
        }
        let eid = r.eid;
        if eid as usize >= EP_COUNT || r.max_msg_size == 0 || self.eps[eid as usize].is_some() {
            return Err(htc::HtcError::BadEndpoint(eid).into());
        }
        let (ul, dl) = self.pipes(service).ok_or(Invalid::NoService(service))?;
        let flow = svc::is_wmi_control(service) && self.credit_flow;
        self.eps[eid as usize] = Some(Endpoint {
            service,
            ul_pipe: ul,
            dl_pipe: dl,
            max_msg_len: r.max_msg_size,
            credits: self.credit_allocation(service),
            credit_flow: flow,
            seq: 0,
        });
        Ok(HtcRx::Connected { eid, service })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{HwRev, chip};
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    fn ready(credits: u16) -> Vec<u8> {
        let mut f = Header {
            eid: 0,
            flags: 0,
            payload_len: 8,
            ctrl0: 0,
            ctrl1: 0,
        }
        .encode()
        .to_vec();
        f.extend_from_slice(
            &Ready {
                credit_count: credits,
                credit_size: 2048,
                max_endpoints: 8,
            }
            .encode(),
        );
        f
    }

    fn connected(service: u16, eid: u8) -> Vec<u8> {
        let mut f = Header {
            eid: 0,
            flags: 0,
            payload_len: 12,
            ctrl0: 0,
            ctrl1: 0,
        }
        .encode()
        .to_vec();
        f.extend_from_slice(
            &ConnectResponse {
                service,
                status: 0,
                eid,
                max_msg_size: 2048,
            }
            .encode(),
        );
        f
    }

    #[test]
    fn handshake_and_credits() {
        let c = chip(HwRev::Qca6390Hw20);
        let mut h = Htc::new(c, 1).unwrap();
        assert_eq!(h.endpoint(0).unwrap().ul_pipe, 0);
        assert!(matches!(h.on_frame(&ready(32)).unwrap(), HtcRx::Ready(_)));
        let mut out = [0u8; 64];
        let n = h.connect_request(svc::WMI_CONTROL, &mut out).unwrap();
        let req = ConnectService::decode(&out[8..n]).unwrap();
        // Shadow chips get one credit.
        assert_eq!(req.recv_alloc(), 1);
        assert_eq!(
            h.on_frame(&connected(svc::WMI_CONTROL, 1)).unwrap(),
            HtcRx::Connected {
                eid: 1,
                service: svc::WMI_CONTROL
            }
        );
        let ep = *h.endpoint(1).unwrap();
        assert_eq!(
            (ep.ul_pipe, ep.dl_pipe, ep.credits, ep.credit_flow),
            (3, 2, 1, true)
        );
        assert!(h.tx_header(1, 100).is_ok());
        assert_eq!(h.tx_header(1, 100), Err(Invalid::NoCredit.into()));
        // A credit report on endpoint 1 restores it.
        let mut f = Header {
            eid: 1,
            flags: htc::FLAG_TRAILER_PRESENT,
            payload_len: 8,
            ctrl0: 8,
            ctrl1: 0,
        }
        .encode()
        .to_vec();
        f.extend_from_slice(&[htc::RECORD_CREDITS, 4, 0, 0, 1, 1, 0, 0]);
        assert_eq!(h.on_frame(&f).unwrap(), HtcRx::Nothing);
        assert!(h.tx_header(1, 100).is_ok());
        assert_eq!(h.setup_complete(&mut out).unwrap(), 20);
    }

    #[test]
    fn refused_connect_is_a_fault() {
        let mut h = Htc::new(chip(HwRev::Qcn9074Hw10), 1).unwrap();
        h.on_frame(&ready(4)).unwrap();
        let mut out = [0u8; 32];
        h.connect_request(svc::HTT_DATA_MSG, &mut out).unwrap();
        let mut f = Header {
            eid: 0,
            flags: 0,
            payload_len: 12,
            ctrl0: 0,
            ctrl1: 0,
        }
        .encode()
        .to_vec();
        f.extend_from_slice(
            &ConnectResponse {
                service: svc::HTT_DATA_MSG,
                status: status::NOT_FOUND,
                eid: 2,
                max_msg_size: 1,
            }
            .encode(),
        );
        assert_eq!(
            h.on_frame(&f),
            Err(Fault::HtcConnect {
                service: svc::HTT_DATA_MSG,
                status: 1
            }
            .into())
        );
        assert_eq!(h.phase(), Phase::Ready);
    }
}
