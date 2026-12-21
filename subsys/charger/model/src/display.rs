//! A reactive DP partner and optional active SOP' plug. The two
//! destinations track their own mode positions and message IDs.
use super::{Frame, Header, Partner, Revision, Roles, Sop, data, frame};
use dp::alt::{CONFIGURE, Pin, STATUS_UPDATE, SVID};
use std::collections::VecDeque;
use usb_pd::vdm::{self, Kind, Vdm, Version};

/// Inject a fault on the next matching command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Retry after the prescribed holdoff.
    Busy,
    /// Decline without entering or configuring.
    Reject,
    /// Execute the command without returning an acknowledgement.
    Silence,
}

/// One responding mode endpoint.
pub struct Display {
    /// Discover Modes VDOs in wire order.
    pub modes: Vec<u32>,
    /// Status Update payload.
    pub status: u32,
    /// Maximum structured message version accepted.
    pub version: Version,
    /// Current one-based mode.
    pub entered: Option<u8>,
    /// Configured pin assignment.
    pub pin: Option<Pin>,
    /// Commands observed in order.
    pub received: Vec<Vdm>,
    /// Fail the next occurrence of the leading command.
    pub faults: VecDeque<(u8, Fault)>,
    id: u8,
    last: Option<u8>,
}
impl Display {
    /// Advertise up to six modes.
    pub fn new(modes: &[u32], status: u32) -> Self {
        assert!((1..=6).contains(&modes.len()));
        Self {
            modes: modes.to_vec(),
            status,
            version: Version::V2,
            entered: None,
            pin: None,
            received: vec![],
            faults: VecDeque::new(),
            id: 0,
            last: None,
        }
    }
    pub(super) fn reset(&mut self) {
        self.entered = None;
        self.pin = None;
        self.id = 0;
        self.last = None;
    }
    fn execute(&mut self, request: Vdm, f: &Frame) -> Option<Vec<u32>> {
        let position = request.position;
        let prime = f.target == Sop::Prime;
        let pd2 = f.message.header().roles.revision == Revision::R2;
        let objects = match request.command {
            vdm::IDENTITY if prime && pd2 => vec![0x2400_1234, 1, 2 << 5],
            vdm::IDENTITY if prime => vec![0x2400_1234, 1, 0x4321_0011, 2 << 5],
            vdm::IDENTITY => vec![0x0400_1234, 1, 0x1234_0001],
            vdm::SVIDS => vec![u32::from(SVID) << 16],
            _ if request.svid != SVID => return None,
            vdm::MODES => self.modes.clone(),
            vdm::ENTER if self.entered.is_none() && usize::from(position) <= self.modes.len() => {
                self.entered = Some(position);
                vec![]
            }
            _ if self.entered != Some(position) => return None,
            vdm::EXIT => {
                self.entered = None;
                self.pin = None;
                vec![]
            }
            STATUS_UPDATE if !prime && f.message.object(1) == Some(1) => vec![self.status],
            CONFIGURE if f.message.count() == 2 => {
                let word = f.message.object(1)?;
                self.pin = if word == 0 {
                    None
                } else {
                    let select = Pin::parse((word >> 8) as u8)?;
                    let mode = self.modes[usize::from(position - 1)];
                    let shift = if prime || mode & 64 != 0 { 16 } else { 8 };
                    if word != select.configure_sink()
                        || (mode >> shift) & u32::from(select as u8) == 0
                    {
                        return None;
                    }
                    Some(select)
                };
                vec![]
            }
            _ => return None,
        };
        Some(objects)
    }
    fn respond(&mut self, f: &Frame, h: Header) -> Option<Frame> {
        let v = Vdm::parse(&f.message).ok()?;
        if v.kind != Kind::Init || v.command == vdm::ATTENTION {
            return None;
        }
        self.version = self.version.min(v.version);
        self.received.push(v);
        let fault = if self
            .faults
            .front()
            .is_some_and(|(cmd, _)| *cmd == v.command)
        {
            self.faults.pop_front().map(|(_, fault)| fault)
        } else {
            None
        };
        let (kind, objects) = match fault {
            Some(Fault::Busy) => (Kind::Busy, vec![]),
            Some(Fault::Reject) => (Kind::Nak, vec![]),
            _ => match self.execute(v, f) {
                _ if fault == Some(Fault::Silence) => return None,
                None => (Kind::Nak, vec![]),
                Some(o) => (Kind::Ack, o),
            },
        };
        let reply = Vdm {
            version: self.version,
            kind,
            ..v
        };
        Some(Frame {
            target: f.target,
            message: reply.message(h, &objects).ok()?,
        })
    }
}
impl Partner {
    /// Queue a new HPD level, interrupt pulse or other Attention VDO.
    pub fn attention(&mut self, status: u32) -> bool {
        let Some(d) = &mut self.display else {
            return false;
        };
        let Some(position) = d.entered else {
            return false;
        };
        d.status = status;
        let v = Vdm {
            svid: SVID,
            version: d.version,
            position,
            kind: Kind::Init,
            command: vdm::ATTENTION,
        };
        let packet = v.message(self.header(data::VDM), &[status]).unwrap();
        self.replies.push_back(frame(packet));
        true
    }
    pub(super) fn display_request(&mut self, f: &Frame) {
        let h = Header {
            kind: data::VDM,
            id: self.id,
            roles: self.roles,
        };
        if let Some(d) = &mut self.display
            && let Some(reply) = d.respond(f, h)
        {
            self.id = (self.id + 1) & 7;
            self.replies.push_back(reply);
        }
    }
    pub(super) fn cable_request(&mut self, f: &Frame) {
        let Some(d) = &mut self.cable else {
            return;
        };
        let header = f.message.header();
        if d.last.replace(header.id) == Some(header.id) {
            return;
        }
        let h = Header {
            kind: data::VDM,
            id: d.id,
            roles: Roles {
                source: true,
                host: false,
                revision: self.roles.revision.min(header.roles.revision),
            },
        };
        if let Some(reply) = d.respond(f, h) {
            d.id = (d.id + 1) & 7;
            self.replies.push_back(reply);
        }
    }
}
