//! Host Target Communications endpoint state and flow control.
//!
//! linux: ath10k/htc.c `ath10k_htc_wait_target`, `ath10k_htc_connect_service`,
//! `ath10k_htc_start`, `ath10k_htc_consume_credit`, `ath10k_htc_process_trailer`.
//! WCN3990 advertises a single usable WMI credit to avoid consecutive
//! writes to the same shadow register. HTT has independent flow control.
use crate::{
    Engine, Error, Fault, Invalid, Result, Unsupported,
    ce::Transfer,
    error::{self, BUSY, FRAME, PROTOCOL, STATE},
};
use hw::Segment;
use qca_fw::htc::{
    self, ConnectResponse, ConnectService, EP_COUNT, Header, Ready, SetupComplete, msg, svc,
};

/// Endpoint assignments used by the mission profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Service {
    /// Reserved connection and target power messages.
    Control = svc::RSVD_CTRL,
    /// WMI commands and events.
    Wmi = svc::WMI_CONTROL,
    /// HTT control and packet data.
    Htt = svc::HTT_DATA_MSG,
    /// ICNSS2 receive-only HTT endpoint on CE9.
    Htt2 = crate::target::HTT_DATA2_MSG,
    /// ICNSS2 receive-only HTT endpoint on CE10.
    Htt3 = crate::target::HTT_DATA3_MSG,
    /// Optional packet logging service.
    Log = svc::PKT_LOG,
}
impl Service {
    /// Uplink CE, absent on receive-only endpoints.
    #[must_use]
    pub const fn uplink(self) -> Option<Engine> {
        match self {
            Self::Control => Some(Engine::Control),
            Self::Wmi => Some(Engine::Command),
            Self::Htt => Some(Engine::Transmit),
            Self::Log | Self::Htt2 | Self::Htt3 => None,
        }
    }
    /// Acceptable downlink engines.
    #[must_use]
    pub const fn accepts(self, id: Engine) -> bool {
        match self {
            Self::Control | Self::Wmi => matches!(id, Engine::Event),
            Self::Htt => matches!(id, Engine::Data | Engine::Data2 | Engine::Data3),
            Self::Htt2 => matches!(id, Engine::Data2),
            Self::Htt3 => matches!(id, Engine::Data3),
            Self::Log => matches!(id, Engine::Log),
        }
    }
}

/// HTC handshake progress. A continuation after cancellation reuses
/// the outstanding command, with its original expected service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Initial handshake.
    ReadyPending,
    /// Target is ready for another connection.
    Ready,
    /// CONNECT_SERVICE sent on endpoint zero.
    Connecting(Service),
    /// SETUP_COMPLETE_EX sent.
    Started,
}

/// Negotiated metadata for one endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoint {
    /// Attached service.
    pub service: Service,
    /// Maximum payload, apart from HTC framing.
    pub max_len: u16,
    /// Credits available to WMI, zero when flow control is disabled.
    pub credits: u16,
    /// Next sequence number.
    pub sequence: u8,
}

/// One received CE message. Trailers have already returned credits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx<'a> {
    /// The target's original credit report.
    Ready(Ready),
    /// An endpoint was assigned.
    Connected(Service, u8),
    /// Target suspended.
    Suspended,
    /// Only the HTC trailer was present.
    Credits,
    /// The target refused suspend, with a firmware reason code.
    SuspendRejected(u8),
    /// Firmware initiated wake before a detailed WMI report.
    InitialWake,
    /// WMI command header and event.
    Wmi(&'a [u8]),
    /// HTT T2H payload.
    Htt(&'a [u8]),
    /// Packet logging payload.
    Log(&'a [u8]),
    /// Other endpoint-zero indication.
    Notice(u16, &'a [u8]),
}

/// Endpoint and credit owner. Mutations on transmit occur only after
/// the caller accepts a complete transfer.
#[derive(Debug, Clone)]
pub struct Htc {
    endpoints: [Option<Endpoint>; EP_COUNT],
    ready: Option<Ready>,
    phase: Phase,
    uniform_htt_length: bool,
}
impl Default for Htc {
    fn default() -> Self {
        Self::new()
    }
}

// The CE limit covers the entire download even when the header's
// length field counts only the payload.
pub(crate) const fn wire_length(id: Engine, bytes: usize, count_header: bool) -> Result<u16> {
    if bytes == 0 || bytes > id.capacity() - htc::HDR_LEN {
        return Err(FRAME);
    }
    Ok(if count_header {
        bytes + htc::HDR_LEN
    } else {
        bytes
    } as u16)
}

impl Htc {
    /// The reserved pseudo-service is always endpoint zero.
    #[must_use]
    pub const fn new() -> Self {
        let mut endpoints = [None; EP_COUNT];
        endpoints[0] = Some(Endpoint {
            service: Service::Control,
            max_len: htc::MAX_CTRL_MSG_LEN as u16,
            credits: 0,
            sequence: 0,
        });
        Self {
            endpoints,
            ready: None,
            phase: Phase::ReadyPending,
            uniform_htt_length: false,
        }
    }
    /// Current handshake phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Target credit report before the WCN3990 override.
    pub const fn ready(&self) -> Option<Ready> {
        self.ready
    }
    /// For a standalone HTC owner, set this after WMI READY if INIT
    /// negotiated uniform payload lengths (service 176, flag1 bit 19).
    /// The integrated [controller](crate::Controller::start_wmi)
    /// handles negotiation automatically.
    pub const fn set_uniform_htt_length(&mut self, enabled: bool) {
        self.uniform_htt_length = enabled;
    }
    /// Connected endpoint, including the control endpoint.
    #[inline]
    pub fn endpoint(&self, eid: u8) -> Option<Endpoint> {
        self.endpoints.get(usize::from(eid)).copied().flatten()
    }
    /// Lookup by service.
    #[inline]
    pub fn eid(&self, service: Service) -> Option<u8> {
        self.endpoints
            .iter()
            .position(|ep| ep.is_some_and(|e| e.service == service))
            .map(|n| n as u8)
    }

    /// Submit an HTC frame. A separate mapped prefetch segment is valid
    /// only with HTT TX_FRM. A rejected submission leaves sequence and
    /// credit state intact.
    #[inline]
    pub fn send(
        &mut self,
        service: Service,
        body: &[u8],
        prefetch: Option<Segment>,
        submit: impl FnOnce(Engine, Transfer<'_>) -> Result<()>,
    ) -> Result<()> {
        if service != Service::Control && self.phase != Phase::Started {
            return Err(STATE);
        }
        if prefetch.is_some() && service != Service::Htt {
            return Err(FRAME);
        }
        let id = service.uplink().ok_or(Invalid::Route)?;
        let eid = self.eid(service).ok_or(Invalid::Route)?;
        let adrastea = service == Service::Htt && self.eid(Service::Htt2).is_some();
        let ep = self.endpoints[usize::from(eid)]
            .as_mut()
            .ok_or(Invalid::Route)?;
        let len = body
            .len()
            .saturating_add(prefetch.map_or(0, |s| s.len as usize));
        if len > usize::from(ep.max_len) {
            return Err(FRAME);
        }
        // ICNSS2 counts the full download in TX_FRM only, until
        // both sides select HTT_H2T_NO_HTC_HDR_LEN_IN_MSG_LEN.
        // linux: htc/htc_send.c htc_send_data_pkt.
        let count_header = adrastea
            && !self.uniform_htt_length
            && body.first() == Some(&crate::htt::wire::TX_FRAME);
        let payload_len = wire_length(id, len, count_header)?;
        let credits = if service == Service::Wmi {
            let size = usize::from(self.ready.ok_or(STATE)?.credit_size);
            let cost = (len + htc::HDR_LEN).div_ceil(size);
            if cost > 1 {
                return Err(Unsupported::Credits.into());
            }
            if ep.credits == 0 {
                return Err(BUSY);
            }
            1
        } else {
            0
        };
        let header = Header {
            eid,
            payload_len,
            flags: if credits == 0 {
                0
            } else {
                htc::FLAG_NEED_CREDIT_UPDATE
            },
            ctrl0: 0,
            ctrl1: if prefetch.is_some() { 0 } else { ep.sequence },
        }
        .encode();
        let metadata = if prefetch.is_some() && !adrastea {
            0
        } else {
            u16::from(eid)
        };
        submit(
            id,
            Transfer {
                metadata,
                header: &header,
                body,
                prefetch,
            },
        )?;
        ep.credits -= credits;
        if prefetch.is_none() {
            ep.sequence = ep.sequence.wrapping_add(1);
        }
        Ok(())
    }

    /// Send CONNECT_SERVICE for a WMI, HTT or log endpoint.
    pub fn connect(
        &mut self,
        service: Service,
        submit: impl FnOnce(Engine, Transfer<'_>) -> Result<()>,
    ) -> Result<()> {
        if self.phase != Phase::Ready || self.eid(service).is_some() {
            return Err(STATE);
        }
        let flags = if service == Service::Wmi {
            1 << htc::CONN_FLAGS_RECV_ALLOC_SHIFT
        } else {
            htc::CONN_FLAGS_DISABLE_CREDIT_FLOW_CTRL
        };
        let msg = ConnectService {
            service: service as u16,
            flags,
        }
        .encode();
        self.send(Service::Control, &msg, None, submit)?;
        self.phase = Phase::Connecting(service);
        Ok(())
    }

    /// Send SETUP_COMPLETE_EX with receive bundling disabled on SNOC.
    pub fn start(&mut self, submit: impl FnOnce(Engine, Transfer<'_>) -> Result<()>) -> Result<()> {
        if self.phase != Phase::Ready
            || self.eid(Service::Wmi).is_none()
            || self.eid(Service::Htt).is_none()
            || self.eid(Service::Htt2).is_some() != self.eid(Service::Htt3).is_some()
        {
            return Err(STATE);
        }
        self.send(
            Service::Control,
            &SetupComplete { flags: 0 }.encode(),
            None,
            submit,
        )?;
        self.phase = Phase::Started;
        Ok(())
    }

    fn control<'a>(&mut self, body: &'a [u8]) -> Result<Rx<'a>> {
        match htc::message_id(body).map_err(error::htc)? {
            msg::READY => {
                if self.phase != Phase::ReadyPending {
                    return Err(PROTOCOL);
                }
                let r = Ready::decode(body).map_err(error::htc)?;
                if r.credit_size == 0 {
                    return Err(Fault::Credits.into());
                }
                self.ready = Some(r);
                self.phase = Phase::Ready;
                Ok(Rx::Ready(r))
            }
            msg::CONNECT_SERVICE_RESP => {
                let Phase::Connecting(service) = self.phase else {
                    return Err(PROTOCOL);
                };
                let r = ConnectResponse::decode(body).map_err(error::htc)?;
                if r.service != service as u16 {
                    return Err(PROTOCOL);
                }
                if r.status != htc::status::SUCCESS {
                    self.phase = Phase::Ready;
                    return Err(Fault::Connection(r.service, r.status).into());
                }
                let ep = self.endpoints.get_mut(usize::from(r.eid)).ok_or(PROTOCOL)?;
                if ep.is_some() || r.max_msg_size == 0 {
                    return Err(PROTOCOL);
                }
                *ep = Some(Endpoint {
                    service,
                    max_len: r.max_msg_size,
                    credits: u16::from(service == Service::Wmi),
                    sequence: 0,
                });
                self.phase = Phase::Ready;
                Ok(Rx::Connected(service, r.eid))
            }
            msg::SEND_SUSPEND_COMPLETE => Ok(Rx::Suspended),
            // linux: fw-api/fw/htc.h, htc_recv.c HTC_UNKNOWN_MSG.
            // The control header checked by message_id is four bytes.
            7 => Ok(Rx::SuspendRejected(body[2])),
            8 => Ok(Rx::InitialWake),
            other => Ok(Rx::Notice(other, body)),
        }
    }

    /// Check route and lengths before dispatching the payload. A bad
    /// trailer, including a duplicate credit, returns no credits.
    #[inline]
    pub fn on_frame<'a>(&mut self, id: Engine, bytes: &'a [u8]) -> Result<Rx<'a>> {
        Ok(self.receive(id, bytes)?.0)
    }

    // An accepted credit also returns the sole WMI staging buffer.
    #[inline]
    pub(crate) fn receive<'a>(&mut self, id: Engine, bytes: &'a [u8]) -> Result<(Rx<'a>, bool)> {
        let frame = htc::Frame::parse(bytes).map_err(error::htc)?;
        let ep = self.endpoint(frame.hdr.eid).ok_or(PROTOCOL)?;
        // Once the secondary services have been assigned, only the
        // corresponding EID may use each of their receive pipes.
        let wrong_pipe = ep.service == Service::Htt
            && matches!(id, Engine::Data2 | Engine::Data3)
            && self.eid(Service::Htt2).is_some();
        if wrong_pipe || !ep.service.accepts(id) {
            return Err(PROTOCOL);
        }
        let trailer = &bytes[frame.trailer.0..frame.trailer.1];
        let mut credit = None;
        if !trailer.is_empty() {
            let mut invalid = false;
            htc::for_each_credit(trailer, |report| {
                if report.credits == 0 {
                    return;
                }
                let valid = self
                    .endpoint(report.eid)
                    .is_some_and(|e| e.service == Service::Wmi && e.credits == 0);
                if !valid || credit.is_some() || report.credits != 1 {
                    invalid = true;
                }
                credit = Some(report.eid);
            })
            .map_err(error::htc)?;
            if invalid {
                return Err(Error::Device(Fault::Credits));
            }
        }
        let body = &bytes[frame.payload.0..frame.payload.1];
        let message = if body.is_empty() {
            Rx::Credits
        } else {
            match ep.service {
                Service::Control => self.control(body)?,
                Service::Wmi => Rx::Wmi(body),
                Service::Htt | Service::Htt2 | Service::Htt3 => Rx::Htt(body),
                Service::Log => Rx::Log(body),
            }
        };
        if let Some(eid) = credit {
            self.endpoints[usize::from(eid)]
                .as_mut()
                .ok_or(PROTOCOL)?
                .credits = 1;
        }
        Ok((message, credit.is_some()))
    }
}
