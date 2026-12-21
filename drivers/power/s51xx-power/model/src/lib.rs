//! Line-level CP peer. The GPIO adapter and provider validate their
//! independent protocols against a shared clock and recorder.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::{cell::RefCell, time::Duration};
use gpio::{Direction, Gpio, Line};
use hw::{Clock, Instant, Kind, time::ms};
use s51xx_power::{Function, Link, Pins, Request, Signal, Warm};
use std::rc::Rc;

/// Timed target behavior and synthetic polarity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Time after ROM link removal until CP2AP_WAKEUP.
    pub boot: Option<Duration>,
    /// Delay from AP2CP_WAKEUP to CP2AP_WAKEUP.
    pub wake: Option<Duration>,
    /// Delay from warm reset until acknowledgment.
    pub warm: Option<Duration>,
    /// Invert all logical test pins.
    pub invert: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            boot: Some(ms(53)),
            wake: Some(ms(6)),
            warm: Some(ms(3)),
            invert: false,
        }
    }
}
impl ModelConfig {
    /// Polarity on the test connector.
    pub const fn line(self, pin: Signal) -> Line<Signal> {
        let negative = matches!(
            pin,
            Signal::Reset | Signal::Warm | Signal::Pmic | Signal::Partial | Signal::WarmAck
        );
        Line {
            pin,
            active_low: negative ^ self.invert,
        }
    }
    /// Matching synthetic pin assignment.
    pub const fn pins(self) -> Pins<Signal> {
        Pins {
            power: self.line(Signal::Power),
            reset: self.line(Signal::Reset),
            wake: self.line(Signal::Wake),
            dump: self.line(Signal::Dump),
            active: self.line(Signal::Active),
            hold: self.line(Signal::Hold),
            peer_wake: self.line(Signal::PeerWake),
            peer_active: self.line(Signal::PeerActive),
            partial: Some(self.line(Signal::Partial)),
            warm: Some(Warm {
                request: self.line(Signal::Warm),
                ack: self.line(Signal::WarmAck),
                pmic: self.line(Signal::Pmic),
            }),
        }
    }
}
/// Fault active until replaced.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fault {
    /// Normal operation.
    #[default]
    None,
    /// Reject an external operation.
    Reject(Request),
    /// Ignore writes to one pin.
    Ignore(Signal),
    /// Return an input fault.
    Read(Signal),
}
/// Accepted operation in the model trace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Logical GPIO transition or redundant write.
    Set(Signal, bool),
    /// Accepted external operation.
    Request(Request),
}
/// One timed transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry {
    /// Timestamp on the line adapter's clock.
    pub time: Instant,
    /// Accepted operation.
    pub action: Action,
}
#[derive(Default)]
struct Host {
    access: bool,
    assigned: bool,
    enabled: bool,
    vectors: bool,
    link: Option<Link>,
    l1: bool,
}
struct Device<H> {
    clock: H,
    cfg: ModelConfig,
    present: bool,
    faults: Fault,
    invalid: u32,
    value: [bool; 12],
    outputs: [bool; 12],
    next: [Option<Instant>; 12],
    host: Host,
    log: Vec<Entry>,
}
impl<H: Clock> Device<H> {
    fn tick(&mut self) {
        for (i, t) in self.next.iter_mut().enumerate() {
            if t.is_some_and(|t| t <= self.clock.now()) {
                self.value[i] = true;
                *t = None;
            }
        }
    }
    fn schedule(&mut self, p: Signal, d: Option<Duration>) {
        self.next[p as usize] = d.map(|delay| self.clock.now().saturating_add(delay));
    }
    fn signal(&mut self, p: Signal, v: bool) {
        self.next[p as usize] = None;
        self.value[p as usize] = v;
    }
    fn level(&self, p: Signal) -> bool {
        self.value[p as usize]
    }
    fn valid(&self) -> Result<(), Kind> {
        if self.present {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
    fn record(&mut self, action: Action) {
        self.log.push(Entry {
            time: self.clock.now(),
            action,
        });
    }
    fn set(&mut self, p: Signal, v: bool) {
        let changed = self.level(p) != v;
        self.signal(p, v);
        self.record(Action::Set(p, v));
        if !changed {
            return;
        }
        match p {
            Signal::Reset if v => {
                self.signal(Signal::PeerWake, false);
                self.signal(Signal::PeerActive, false);
                self.signal(Signal::WarmAck, false);
            }
            Signal::Power => {
                self.signal(Signal::Hold, v);
                if !v {
                    self.signal(Signal::PeerWake, false);
                    self.signal(Signal::PeerActive, false);
                }
            }
            Signal::Warm if v && self.level(Signal::Power) && !self.level(Signal::Reset) => {
                if !self.level(Signal::WarmAck) {
                    self.schedule(Signal::WarmAck, self.cfg.warm);
                }
                self.signal(Signal::PeerWake, false);
            }
            Signal::Warm if !v => self.signal(Signal::WarmAck, false),
            Signal::Partial if !v && self.level(Signal::Power) => {
                self.schedule(Signal::PeerWake, self.cfg.boot);
            }
            Signal::Wake
                if v && self.level(Signal::Power)
                    && self.level(Signal::PeerActive)
                    && !self.level(Signal::PeerWake) =>
            {
                self.schedule(Signal::PeerWake, self.cfg.wake);
            }
            _ => {}
        }
    }
    fn accepts(&self, r: Request) -> bool {
        let host = &self.host;
        match r {
            Request::Access(on) => {
                if on {
                    !host.access
                } else {
                    host.access && !host.assigned && host.link.is_none()
                }
            }
            Request::RestoreAccess => host.access,
            Request::Root(Some(link)) => {
                host.link.is_none()
                    && host.access
                    && self.level(Signal::Power)
                    && !self.level(Signal::Reset)
                    && (link == Link::Rom || self.level(Signal::PeerWake))
            }
            Request::Root(None) => host.link.is_some() && !host.enabled && !host.vectors,
            Request::Function(f) => match f {
                Function::Attach => !host.assigned && host.link.is_some(),
                Function::Suspend | Function::Contain => {
                    host.enabled && !host.vectors && host.link.is_some()
                }
                Function::RestoreBoot | Function::RestoreRuntime => {
                    host.assigned && !host.enabled && host.link.is_some()
                }
                Function::Detach => host.assigned && !host.enabled && !host.vectors,
            },
            Request::Vectors(on) => host.enabled && on != host.vectors,
            Request::L1(on) => host.enabled && on != host.l1,
            Request::LinkAck => host.enabled && host.vectors && self.level(Signal::PeerWake),
            Request::Speed(_) => host.enabled,
            Request::ClockRestart | Request::ClockShutdown => self.level(Signal::Reset),
            Request::PmicReset => self.level(Signal::Power) && !self.level(Signal::Warm),
            Request::Time => self.level(Signal::Power),
        }
    }
    fn request(&mut self, r: Request) -> Result<(), Kind> {
        self.valid()?;
        self.tick();
        if self.faults == Fault::Reject(r) {
            return Err(Kind::Device);
        }
        if !self.accepts(r) {
            self.invalid += 1;
            return Err(Kind::Invalid);
        }
        self.record(Action::Request(r));
        match r {
            Request::Access(on) => self.host.access = on,
            Request::Root(link) => {
                if link.is_none() {
                    self.host.l1 = false;
                    if self.host.link == Some(Link::Rom)
                        && self.level(Signal::Power)
                        && !self.level(Signal::PeerActive)
                    {
                        self.schedule(Signal::PeerWake, self.cfg.boot);
                    }
                }
                self.host.link = link;
            }
            Request::Function(f) => match f {
                Function::Attach => {
                    self.host.assigned = true;
                    self.host.enabled = true;
                }
                Function::Suspend | Function::Contain => self.host.enabled = false,
                Function::RestoreBoot | Function::RestoreRuntime => self.host.enabled = true,
                Function::Detach => self.host.assigned = false,
            },
            Request::Vectors(on) => self.host.vectors = on,
            Request::L1(on) => self.host.l1 = on,
            _ => {}
        }
        Ok(())
    }
}

/// Cloneable GPIO and provider adapter on a supplied monotonic clock.
pub struct Model<H>(Rc<RefCell<Device<H>>>);
impl<H> Clone for Model<H> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}
impl<H: Clock> Model<H> {
    /// Create a powered-off peer.
    pub fn new(clock: H, cfg: ModelConfig) -> Self {
        Self(Rc::new(RefCell::new(Device {
            clock,
            cfg,
            present: true,
            faults: Fault::None,
            invalid: 0,
            value: [false; 12],
            outputs: [false; 12],
            next: [None; 12],
            host: Host::default(),
            log: Vec::new(),
        })))
    }
    /// Initial timing and GPIO assignment.
    pub fn config(&self) -> ModelConfig {
        self.0.borrow().cfg
    }
    /// Current logical line state.
    pub fn level(&self, s: Signal) -> bool {
        let mut d = self.0.borrow_mut();
        d.tick();
        d.level(s)
    }
    /// Drive a peer input, cancelling its timer.
    pub fn signal(&self, s: Signal, on: bool) {
        assert!(s.initial().is_none());
        self.0.borrow_mut().signal(s, on);
    }
    /// Assert a peer input at the requested offset from now.
    pub fn schedule(&self, s: Signal, in_time: Duration) {
        assert!(s.initial().is_none());
        self.0.borrow_mut().schedule(s, Some(in_time));
    }
    /// Replace the active fault.
    pub fn inject(&self, f: Fault) {
        self.0.borrow_mut().faults = f;
    }
    /// Fail GPIO and provider accesses with disappearance.
    pub fn vanish(&self) {
        self.0.borrow_mut().present = false;
    }
    /// Captured GPIO and provider operations.
    pub fn log(&self) -> Vec<Entry> {
        self.0.borrow().log.clone()
    }
    /// Discard the trace.
    pub fn clear(&self) {
        self.0.borrow_mut().log.clear();
    }
    /// Invalid writes or provider requests.
    pub fn violations(&self) -> u32 {
        self.0.borrow().invalid
    }
    /// Accept and audit an external transition.
    pub fn request(&self, r: Request) -> Result<(), Kind> {
        self.0.borrow_mut().request(r)
    }
    /// External operation callback.
    pub fn provider(&self) -> impl AsyncFnMut(Request) -> Result<(), Kind> + use<H> {
        let parent = self.clone();
        async move |r| parent.request(r)
    }
}
impl<H: Clock> Gpio for Model<H> {
    type Pin = Signal;
    type Error = Kind;
    fn get(&self, p: Signal) -> Result<bool, Kind> {
        let mut d = self.0.borrow_mut();
        d.valid()?;
        d.tick();
        if d.faults == Fault::Read(p) {
            return Err(Kind::Device);
        }
        Ok(d.cfg.line(p).invert_if_needed(d.level(p)))
    }
    fn set(&mut self, p: Signal, high: bool) -> Result<(), Kind> {
        let mut d = self.0.borrow_mut();
        d.valid()?;
        d.tick();
        if !d.outputs[p as usize] {
            d.invalid += 1;
            return Err(Kind::Invalid);
        }
        if d.faults != Fault::Ignore(p) {
            let logical = d.cfg.line(p).invert_if_needed(high);
            d.set(p, logical);
        }
        Ok(())
    }
}
impl<H: Clock> Direction for Model<H> {
    fn set_direction(&mut self, p: Signal, level: Option<bool>) -> Result<(), Kind> {
        let mut d = self.0.borrow_mut();
        d.valid()?;
        if level.is_some() != p.initial().is_some() {
            d.invalid += 1;
            return Err(Kind::Invalid);
        }
        d.outputs[p as usize] = level.is_some();
        if let Some(value) = level
            && d.faults != Fault::Ignore(p)
        {
            let logical = d.cfg.line(p).invert_if_needed(value);
            d.set(p, logical);
        }
        Ok(())
    }
}
