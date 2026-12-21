//! Deterministic PD PHY, partner and charging component models.
//! Script interrupt and completion reports directly or connect a [`Partner`]
//! to this model or a hardware-window model.
#![forbid(unsafe_code)]
// Preserve cancellation semantics. Only a polled future consumes a scripted event.
#![allow(clippy::unused_async_trait_impl)]
pub mod display;
pub mod path;
use charger::pd::{Arbitration, Config, Interrupt, Phy, Report, Timeouts, Tx};
use hw::{Diag, Kind, Sleep};
use std::collections::VecDeque;
use usb_pd::{
    Completion, Frame, Header, Message, Reset, Revision, Roles, Sop,
    caps::{Caps, Rdo},
    control, data,
    power::Request,
    status,
};

/// Synthetic fixed 5 V and 9 V PDOs plus a PPS APDO.
pub const ADVERTISEMENT: [u32; 3] = [0x2601_912c, 0x0002_d0c8, 0xc0dc_213c];
/// Example dual-role port with an externally limited source.
pub fn config() -> Config {
    Config {
        sink: Some(Caps::new(&ADVERTISEMENT).unwrap()),
        source: Some(Caps::new(&ADVERTISEMENT[..2]).unwrap()),
        revision: Revision::R3,
        limits: charger::Limits {
            max_uv: 11_000_000,
            max_ua: 3_000_000,
            max_uw: 24_000_000,
        },
        no_suspend: true,
        timeouts: Timeouts::LINUX,
    }
}
/// A test packet addressed to the port.
pub const fn frame(message: Message) -> Frame {
    Frame {
        target: Sop::Partner,
        message,
    }
}
/// Partner's next valid RDO response.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Reaction {
    /// Accept and issue PS_RDY.
    #[default]
    Grant,
    /// Acknowledge delivery only.
    Silence,
    /// Accept without PS_RDY.
    Stall,
    /// Decline this RDO.
    Reject,
    /// Ask for a retry.
    Wait,
}
/// Synthetic USB PD source. Replies are ordinary [`Frame`]s suitable
/// for injecting through a real TCPCI or PMIC RX window model.
pub struct Partner {
    /// Source capabilities.
    pub caps: Caps,
    /// Optional DP sink service on SOP.
    pub display: Option<display::Display>,
    /// Optional active cable service on SOP'.
    pub cable: Option<display::Display>,
    /// Partner roles.
    pub roles: Roles,
    /// Source PDP in watts.
    pub watts: u8,
    /// Last accepted request.
    pub granted: Option<Request>,
    /// One reaction per request. Defaults to Grant.
    pub script: VecDeque<Reaction>,
    /// Outgoing frames in order.
    pub replies: VecDeque<Frame>,
    id: u8,
    last: Option<u8>,
}
impl Default for Partner {
    fn default() -> Self {
        Self::new(Caps::new(&ADVERTISEMENT).unwrap())
    }
}
impl Partner {
    /// Start without an explicit contract.
    pub fn new(caps: Caps) -> Self {
        Self {
            caps,
            display: None,
            cable: None,
            roles: Roles {
                source: true,
                host: true,
                revision: Revision::R3,
            },
            watts: 24,
            granted: None,
            script: VecDeque::new(),
            replies: VecDeque::new(),
            id: 0,
            last: None,
        }
    }
    /// Allocate a message header with the next three-bit ID.
    pub fn header(&mut self, kind: u8) -> Header {
        let id = self.id;
        self.id = (self.id + 1) & 7;
        Header {
            kind,
            id,
            roles: self.roles,
        }
    }
    /// Queue Source Capabilities.
    pub fn advertise(&mut self) {
        let header = self.header(data::SOURCE_CAP);
        self.replies
            .push_back(frame(self.caps.message(header).unwrap()));
    }
    /// Queue a control reply.
    pub fn control(&mut self, kind: u8) {
        let header = self.header(kind);
        self.replies
            .push_back(frame(Message::control(header).unwrap()));
    }
    /// Queue an extended single-packet reply.
    pub fn extended(&mut self, kind: u8, payload: &[u8]) {
        let header = self.header(kind);
        self.replies
            .push_back(frame(Message::extended(header, payload, 0).unwrap()));
    }
    /// Process a GoodCRC-completed transmission from the port.
    pub fn receive(&mut self, f: Frame) {
        if f.target == Sop::Prime {
            self.cable_request(&f);
            return;
        }
        if f.target != Sop::Partner {
            return;
        }
        let m = f.message;
        let h = m.header();
        if m.is_control(control::SOFT_RESET) {
            self.id = 0;
            self.last = None;
            self.control(control::ACCEPT);
            return;
        }
        if self.last == Some(h.id) {
            return;
        }
        self.last = Some(h.id);
        self.roles.revision = self.roles.revision.min(h.roles.revision);
        if h.kind == data::VDM && m.count() != 0 {
            self.display_request(&f);
        } else if m.is_control(control::GET_SOURCE_CAP) {
            self.advertise();
        } else if m.is_control(control::GET_SOURCE_CAP_EXT) {
            let mut body = [0; 24];
            body[23] = self.watts;
            self.extended(status::SOURCE_CAP_EXT, &body);
        } else if m.is_control(control::GET_PPS_STATUS) {
            self.extended(status::PPS_STATUS, &[0xc2, 1, 36, 0]);
        } else if m.is_control(control::GET_STATUS) {
            self.extended(status::STATUS, &[34, 2, 0, 0, 0, 1]);
        } else if m.count() == 1 && h.kind == data::REQUEST {
            let caps = self
                .caps
                .message(Header {
                    kind: data::SOURCE_CAP,
                    id: 0,
                    roles: self.roles,
                })
                .unwrap();
            let Ok(rdo) = Rdo::parse(&m, &caps) else {
                self.control(control::REJECT);
                return;
            };
            match self.script.pop_front().unwrap_or_default() {
                Reaction::Silence => {}
                Reaction::Wait => self.control(control::WAIT),
                Reaction::Reject => self.control(control::REJECT),
                Reaction::Stall => self.control(control::ACCEPT),
                Reaction::Grant => {
                    self.granted = Some(rdo.request);
                    self.control(control::ACCEPT);
                    self.control(control::PS_RDY);
                }
            }
        }
    }
}
/// Scriptable transport. A report in `completions` overrides the default
/// Sent result. `incoming` takes precedence over partner replies.
#[derive(Default)]
pub struct Model {
    /// Optional reactive source.
    pub partner: Option<Partner>,
    /// Recorded transmissions.
    pub sent: Vec<Tx>,
    /// GoodCRC configuration history.
    pub roles: Vec<Roles>,
    /// Programmed disconnect thresholds.
    pub thresholds: Vec<charger::pd::Threshold>,
    /// Arbitration history.
    pub arbitration: Vec<Arbitration>,
    /// Pending interrupt reports.
    pub incoming: VecDeque<Report>,
    /// Scripted transmit outcomes.
    pub completions: VecDeque<Report>,
    /// Refuse this many collision checks.
    pub defer: usize,
    /// Fail a numbered access, starting at one.
    pub remove_at: Option<usize>,
    /// Number of completed or attempted operations.
    pub accesses: usize,
    gone: bool,
}
impl Model {
    /// Reactive source with an initial advertisement.
    pub fn source(mut p: Partner) -> Self {
        p.advertise();
        Self {
            partner: Some(p),
            ..Self::default()
        }
    }
    /// Receive a scripted packet.
    pub fn inject(&mut self, f: Frame) {
        self.incoming.push_back(Report {
            rx: Some(f),
            ..Report::default()
        });
    }
    /// Take a completed attempt and its immediate RX packet.
    pub fn simultaneous(&mut self, tx: Completion, rx: Option<Frame>) {
        self.completions.push_back(Report {
            tx: Some(tx),
            rx,
            interrupt: None,
        });
    }
    /// Further PHY accesses return Gone.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        self.gone |= self.remove_at == Some(self.accesses);
        if self.gone { Err(Kind::Gone) } else { Ok(()) }
    }
}
impl charger::pd::Lines<()> for Model {
    type Error = Kind;
    async fn threshold<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        setting: charger::pd::Threshold,
    ) -> Result<(), Kind> {
        self.access()?;
        self.thresholds.push(setting);
        Ok(())
    }
    async fn arbitrate<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        op: Arbitration,
    ) -> Result<bool, Kind> {
        self.access()?;
        self.arbitration.push(op);
        if self.defer > 0 {
            self.defer -= 1;
            Ok(false)
        } else {
            Ok(true)
        }
    }
}
impl Phy<()> for Model {
    async fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        roles: Roles,
    ) -> Result<(), Kind> {
        self.access()?;
        self.roles.push(roles);
        Ok(())
    }
    async fn poll<H: Sleep + Diag + ?Sized>(&mut self, (): &mut (), _: &H) -> Result<Report, Kind> {
        self.access()?;
        if let Some(r) = self.incoming.pop_front() {
            return Ok(r);
        }
        let rx = self.partner.as_mut().and_then(|s| s.replies.pop_front());
        Ok(Report {
            rx,
            ..Report::default()
        })
    }
    async fn transmit<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        tx: Tx,
    ) -> Result<Report, Kind> {
        self.access()?;
        self.sent.push(tx);
        let r = self.completions.pop_front().unwrap_or(Report {
            tx: Some(Completion::Sent),
            ..Report::default()
        });
        if r.tx == Some(Completion::Sent) && r.interrupt.is_none() {
            match tx {
                Tx::Message(f) => {
                    if let Some(p) = &mut self.partner {
                        p.receive(f);
                    }
                }
                Tx::Signal(Reset::Hard, _) => {
                    if let Some(p) = &mut self.partner {
                        p.granted = None;
                        if let Some(d) = &mut p.display {
                            d.reset();
                        }
                        if let Some(d) = &mut p.cable {
                            d.reset();
                        }
                        p.id = 0;
                        p.last = None;
                        p.replies.clear();
                    }
                    return Ok(Report {
                        interrupt: Some(Interrupt::Hard),
                        ..r
                    });
                }
                Tx::Signal(Reset::Cable, _) => {
                    if let Some(d) = self.partner.as_mut().and_then(|p| p.cable.as_mut()) {
                        d.reset();
                    }
                }
            }
        }
        Ok(r)
    }
}
