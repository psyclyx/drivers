//! Wi-Fi Direct discovery and group allocation on the real control,
//! event, TX and RX rings. No device- or board-specific addresses.
mod common;
#[path = "common/group.rs"]
mod group;
#[path = "p2p/protocol.rs"]
mod protocol;
use brcmfmac::{
    Buffer, Completion, Control, Error, Fault, Flow, FlowKey, FlowState, Invalid, Poll, Ring, Slot,
    Wait, Wake,
    device::station::p2p::{Binding, Controller, Request, Slot as Group, State},
    wire::wl::{
        event::{Event, Kind, Mask, ScanEvent},
        interface::Ap,
        p2p::{Absence, Element, Frame, GroupConfig, Mode, Phase, Role, Search, Signal, Target},
        scan::{Action, Dwell, Join, Target as Selection},
    },
};
use brcmfmac_model::{AccessPoint, Direct, Function, Station};
use common::*;
use eth::MacAddr;
use hw::{Bound, DmaBuffer, time::us};
use wlan::{Channel, Definition, Width};

const DEVICE: MacAddr = MacAddr([2, 1, 2, 3, 4, 5]);
const GROUP: MacAddr = MacAddr([2, 1, 2, 3, 4, 6]);
const SECOND: MacAddr = MacAddr([2, 1, 2, 3, 4, 7]);
const PEER: MacAddr = MacAddr([2, 7, 6, 5, 4, 3]);
const ELEMENT: Element<'static> = Element {
    target: Target::ProbeRequest,
    bytes: &[221, 8, 0x50, 0x6f, 0x9a, 9, 2, 1, 0, 0],
};
const NOA: Absence = Absence::Beacon {
    interval: 102_400,
    absent: 20,
};
const WAIT: Bound = Bound::new(us(70), us(10));
fn channel(mhz: u16) -> Definition {
    Definition::single(Channel::from_mhz(mhz).unwrap()).unwrap()
}
fn config(role: Role) -> GroupConfig {
    GroupConfig {
        role,
        channel: Definition::new(
            Channel::from_mhz(5180).unwrap(),
            Channel::from_mhz(5210).unwrap(),
            None,
            Width::Mhz80,
            0,
        )
        .unwrap(),
    }
}
fn search(phase: Phase, channels: &[Definition]) -> Search<'_> {
    Search {
        phase,
        channels,
        action: Action::Start,
        version: 4,
        sync: 0x1234,
        passive: false,
        dwell: Dwell::FIRMWARE,
    }
}
fn add(role: Role) -> Request<'static> {
    Request::Add {
        slot: 0,
        address: GROUP,
        config: config(role),
    }
}
fn station(s: &S) -> Control<D> {
    let ap = AccessPoint {
        ssid: b"DIRECT-test".to_vec(),
        peer: PEER.0,
        rssi: -42,
        channel: 0xd024,
        extra: vec![],
    };
    let other = AccessPoint {
        ssid: b"other".to_vec(),
        peer: KEY.destination.0,
        rssi: -71,
        ..ap.clone()
    };
    let mut firmware = Station::new(KEY.source.0, vec![ap, other]);
    firmware.direct = Some(Direct::default());
    s.with_device(|m, _| m.station = Some(firmware));
    Control::new(s.alloc(512, 128), s.alloc(512, 128))
}
fn edit<T>(s: &S, change: impl FnOnce(&mut Station) -> T) -> T {
    s.with_device(|m, _| change(m.station.as_mut().unwrap()))
}
struct Fixture<'a> {
    s: S,
    pci: Function,
    radio: Radio<'a>,
    control: Control<D>,
    dma: [D; 1],
    direct: Controller<'a>,
}
impl<'a> Fixture<'a> {
    fn new(flows: &'a mut [Flow], slots: &'a mut [Slot], groups: &'a mut [Group]) -> Self {
        let (s, radio, pci) = active(flows, slots);
        let control = station(&s);
        let dma = [s.alloc(512, 128)];
        let direct = Controller::new(DEVICE, groups, WAIT).unwrap();
        Self {
            s,
            pci,
            radio,
            control,
            dma,
            direct,
        }
    }
    fn prepare(&mut self) {
        let mut session = self
            .control
            .session(&mut self.radio, &self.s, 0, |_| panic!());
        self.s.run(session.events(Mask::p2p(), true)).unwrap();
        self.s.run(session.p2p_concurrency(true)).unwrap();
        self.s.run(session.up(true)).unwrap();
    }
    fn start(&mut self) {
        self.prepare();
        let mut port = self
            .direct
            .port(&mut self.radio, &mut self.control, |_| None);
        self.s.run(port.start(&self.s)).unwrap();
        assert_eq!(port.bss(), Ok(1));
        assert_eq!(self.direct.state(), State::Ready);
        edit(&self.s, |s| {
            assert_eq!(s.values[&(1, "wsec".to_owned())], [4, 0, 0, 0]);
            assert_eq!(s.direct.as_ref().unwrap().address, Some(DEVICE.0));
        });
    }
    fn binding(&mut self, slot: usize) -> brcmfmac::Result<Binding> {
        self.direct
            .port(&mut self.radio, &mut self.control, |_| None)
            .binding(slot)
    }
    fn post(&mut self) {
        if self.radio.posted(Buffer::Event) == 0 {
            self.dma[0].sync_for_device(0, 512);
            self.radio
                .post(&self.s, Buffer::Event, segment(&self.dma[0]), 0)
                .unwrap();
        }
    }
    fn begin(&mut self, cmd: Request<'_>) -> brcmfmac::Result<()> {
        if matches!(
            cmd,
            Request::Add { .. } | Request::Change(..) | Request::Disable(..) | Request::Delete(..)
        ) {
            self.post();
        }
        self.direct
            .port(&mut self.radio, &mut self.control, |_| None)
            .begin(&self.s, cmd, &mut [0; 512])
    }
    fn finish(&mut self) -> brcmfmac::Result<()> {
        let mut port = self.direct.port(
            &mut self.radio,
            &mut self.control,
            group::notify(&self.dma, Signal::parse),
        );
        self.s.run(port.finish(&self.s))
    }
    fn run(&mut self, cmd: Request<'_>) {
        self.begin(cmd).unwrap();
        self.finish().unwrap();
    }
    fn release(&mut self) -> brcmfmac::Result<()> {
        let mut port = self
            .direct
            .port(&mut self.radio, &mut self.control, |_| None);
        self.s.run(port.stop(&self.s))
    }
    fn stop(mut self) {
        self.release().unwrap();
        assert_eq!(self.direct.state(), State::Stopped);
        edit(&self.s, |s| {
            assert!(s.interfaces.is_empty());
            let d = s.direct.as_ref().unwrap();
            assert_eq!(d.mode, None);
            assert!(d.elements.is_empty());
            assert!(d.groups.is_empty());
        });
        self.s.run(self.radio.stop(&self.s, &self.pci)).unwrap();
    }
}
macro_rules! world {
    ($f:ident) => {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 8];
        let mut groups = [Group::EMPTY; 2];
        let mut $f = Fixture::new(&mut flows, &mut slots, &mut groups);
    };
}

#[test]
fn discovery_listen_probe_and_scan_event_dma() {
    world!(f);
    f.start();
    f.run(Request::Element {
        slot: None,
        element: ELEMENT,
        add: true,
    });
    f.run(Request::Respond(true));
    let listen = Mode::Listen {
        channel: channel(2437),
        dwell_ms: 215,
    };
    f.run(Request::Mode(listen));
    let channels = [channel(5180)];
    assert!(
        f.begin(Request::Search(search(Phase::Scan, &channels)))
            .is_err()
    );
    edit(&f.s, |s| {
        let d = s.direct.as_ref().unwrap();
        assert_eq!(d.mode, Some((1, 0x1006, 215)));
        assert!(d.respond);
        assert_eq!(d.elements[&(1, 16)][0], ELEMENT.bytes);
        assert!(s.management(true, PEER.0, &protocol::receive(3)));
        assert!(s.listen_complete());
        assert!(!s.listen_complete());
    });
    let bytes = group::event(&f.s, &mut f.radio);
    let event = Event::parse(&bytes).unwrap();
    assert_eq!((event.bss, event.kind), (1, Kind::P2P_PROBE));
    let frame = Frame::parse(event).unwrap().unwrap();
    assert_eq!(frame.body, b"payload");
    assert_eq!(frame.channel, channel(2437));
    let bytes = group::event(&f.s, &mut f.radio);
    let expiry = Event::parse(&bytes).unwrap();
    assert_eq!((expiry.kind, expiry.bss), (Kind::P2P_LISTEN_COMPLETE, 1));
    f.run(Request::Respond(false));
    f.run(Request::Element {
        slot: None,
        element: ELEMENT,
        add: false,
    });
    for phase in [Phase::Scan, Phase::Search] {
        f.run(Request::Mode(Mode::Discovery(phase)));
        let mut scan = search(phase, &channels);
        f.run(Request::Search(scan));
        let bytes = group::event(&f.s, &mut f.radio);
        let event = Event::parse(&bytes).unwrap();
        assert_eq!(event.bss, 1);
        let ScanEvent::Partial(mut results) = event.scan().unwrap() else {
            panic!()
        };
        assert_eq!(results.sync, scan.sync);
        assert_eq!(results.len(), 1);
        assert_eq!(results.next().unwrap().ssid, b"DIRECT-test");
        for status in [0, 4] {
            if status == 4 {
                scan.action = Action::Abort;
                f.run(Request::Search(scan));
            }
            let bytes = group::event(&f.s, &mut f.radio);
            assert_eq!(
                Event::parse(&bytes).unwrap().scan().unwrap(),
                ScanEvent::Done {
                    status,
                    sync: Some(scan.sync)
                }
            );
        }
    }
    f.stop();
}

impl Fixture<'_> {
    fn join(&mut self, g: Binding) {
        let mut session = self
            .control
            .session(&mut self.radio, &self.s, g.interface, |_| panic!())
            .with_bss(g.bss.into());
        let channels = [channel(5180)];
        let join = Join {
            version: 3,
            ssid: b"DIRECT-test",
            target: Selection::Only(PEER),
            mld: None,
            dwell: Dwell::FIRMWARE,
            channels: &channels,
        };
        self.s.run(session.join(join, &mut [0; 96])).unwrap();
        assert_eq!(self.s.run(session.rssi()), Ok(-42));
        self.link(g, true);
        edit(&self.s, |s| assert_eq!(s.joined, None));
    }
    fn link(&mut self, g: Binding, up: bool) {
        let bytes = group::event(&self.s, &mut self.radio);
        let event = Event::parse(&bytes).unwrap();
        assert_eq!(
            (event.kind, event.interface, event.bss, event.flags),
            (Kind::LINK, g.interface, g.bss, u16::from(up))
        );
    }
}

#[test]
fn client_and_owner_data_use_distinct_indices_and_flow_lifetimes() {
    world!(f);
    f.start();
    f.run(add(Role::Client));
    f.run(Request::Verify(0));
    let g = f.binding(0).unwrap();
    assert_eq!(
        (g.interface, g.bss, g.address, g.role),
        (1, 3, GROUP, Role::Client)
    );
    f.join(g);
    assert!(f.begin(Request::Absence(0, NOA)).is_err());
    assert!(
        f.begin(Request::Add {
            slot: 1,
            address: GROUP,
            config: config(Role::Owner)
        })
        .is_err()
    );
    assert_eq!(f.release(), Err(Error::Invalid(Invalid::Busy)));
    group::traffic(&f.s, &mut f.radio, g.interface, GROUP, PEER);
    let id = f
        .radio
        .create(
            &f.s,
            FlowKey {
                interface: g.interface,
                source: GROUP,
                destination: PEER,
                ..KEY
            },
        )
        .unwrap();
    assert!(matches!(
        f.radio.poll(&f.s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            state: FlowState::Open,
            ..
        }))
    ));
    assert_eq!(
        f.begin(Request::Delete(0)),
        Err(Error::Invalid(Invalid::Busy))
    );
    f.radio.delete(&f.s, id).unwrap();
    assert!(matches!(
        f.radio.poll(&f.s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            state: FlowState::Free,
            ..
        }))
    ));
    // The preposted event buffer remains live across a rejected delete.
    let mut session = f
        .control
        .session(&mut f.radio, &f.s, g.interface, |_| panic!())
        .with_bss(g.bss.into());
    f.s.run(session.leave(PEER, 3)).unwrap();
    let Poll::Item(c) = f.radio.poll(&f.s, Ring::Control).unwrap() else {
        panic!()
    };
    assert_eq!(
        group::notify(&f.dma, Signal::parse)(c),
        Some(Signal::Down {
            interface: g.interface,
            bss: g.bss
        })
    );
    f.run(Request::Change(0, config(Role::Owner)));
    let owner = f.binding(0).unwrap();
    assert_eq!(owner.role, Role::Owner);
    let mut session = f
        .control
        .session(&mut f.radio, &f.s, g.interface, |_| panic!())
        .with_bss(g.bss.into());
    let ap = Ap {
        channel: config(Role::Owner).channel,
        period: 100,
        dtim: 2,
        hidden: false,
        rsn: &[],
    };
    f.s.run(session.configure_ap(ap)).unwrap();
    f.s.run(session.start_ap(b"DIRECT-group")).unwrap();
    f.run(Request::Element {
        slot: Some(0),
        element: Element {
            target: Target::Beacon,
            ..ELEMENT
        },
        add: true,
    });
    f.run(Request::Absence(0, NOA));
    f.run(Request::Opportunistic(0, Some(12)));
    edit(&f.s, |s| {
        let d = s.direct.as_ref().unwrap();
        let g = &d.groups[&1];
        assert_eq!(g.ssid, b"DIRECT-group");
        assert_eq!(g.channel, 0xe02a);
        assert_eq!(g.window, Some(12));
        assert!(g.absence.is_some());
        assert_eq!(d.elements[&(3, 1)][0], ELEMENT.bytes);
    });
    group::traffic(&f.s, &mut f.radio, g.interface, GROUP, PEER);
    f.run(Request::Absence(0, Absence::Reset));
    f.run(Request::Opportunistic(0, None));
    f.run(Request::Add {
        slot: 1,
        address: SECOND,
        config: config(Role::Client),
    });
    let second = f.binding(1).unwrap();
    assert_eq!(
        (second.interface, second.bss, second.address),
        (2, 4, SECOND)
    );
    f.run(Request::Disable(0));
    assert!(f.binding(0).unwrap().disabled);
    assert!(f.begin(Request::Change(0, config(Role::Client))).is_err());
    f.run(Request::Delete(0));
    assert!(f.binding(0).is_err());
    f.run(Request::Verify(1));
    f.run(Request::Delete(1));
    f.stop();
}

#[test]
fn command_and_if_ordering_preserve_ownership() {
    for early in [false, true] {
        world!(f);
        f.start();
        edit(&f.s, |s| {
            s.early_interface = early;
            s.hold_interface = !early;
            s.direct.as_mut().unwrap().add_on_change = true;
        });
        {
            let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
            assert_eq!(
                p.begin(&f.s, add(Role::Client), &mut []),
                Err(Error::Invalid(Invalid::Busy))
            );
        }
        f.begin(add(Role::Client)).unwrap();
        if early {
            let mut port = f.direct.port(
                &mut f.radio,
                &mut f.control,
                group::notify(&f.dma, Signal::parse),
            );
            assert_eq!(f.s.run_within(us(5), port.finish(&f.s)), None);
        } else {
            assert!(matches!(
                f.finish(),
                Err(Error::Timeout {
                    waiting_for: Wait::Interface,
                    ..
                })
            ));
        }
        assert_eq!(f.direct.state(), State::Changing);
        assert_eq!(f.control.pending(), early);
        assert_eq!(
            f.s.run(f.radio.allow_sleep(&f.s)),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(
            f.s.run(f.radio.suspend(&f.s, |_| panic!())),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(
            f.radio.create(&f.s, KEY),
            Err(Error::Invalid(Invalid::Busy))
        );
        let mut other = Controller::new(SECOND, &mut [], WAIT).unwrap();
        assert_eq!(
            f.s.run(
                other
                    .port(&mut f.radio, &mut f.control, |_| None)
                    .start(&f.s)
            ),
            Err(Error::Invalid(Invalid::Busy))
        );
        let mut session = f.control.session(&mut f.radio, &f.s, 0, |_| panic!());
        assert_eq!(
            f.s.run(session.version()),
            Err(Error::Invalid(Invalid::Busy))
        );

        assert!(f.binding(0).is_err());
        assert_eq!(f.release(), Err(Error::Invalid(Invalid::Busy)));
        let mut wrong = Control::new(f.s.alloc(512, 128), f.s.alloc(512, 128));
        let mut p = f.direct.port(&mut f.radio, &mut wrong, |_| None);
        assert_eq!(f.s.run(p.finish(&f.s)), Err(Error::Invalid(Invalid::State)));
        if !early {
            f.s.with_device(|m, cx| m.indicate(cx, brcmfmac::Mailbox::SLEEP.0));
            let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
            assert_eq!(f.s.run_within(us(5), p.finish(&f.s)), None);
            assert_eq!(f.radio.power(), brcmfmac::Power::Requested);
        }
        let commands = f.s.with_device(|m, cx| {
            m.station.as_mut().unwrap().hold_interface = false;
            m.work(cx);
            m.commands.len()
        });
        f.finish().unwrap();
        assert_eq!(f.s.with_device(|m, _| m.commands.len()), commands);
        assert_eq!(f.binding(0).unwrap().role, Role::Client);
        f.run(Request::Change(0, config(Role::DynamicOwner)));
        assert_eq!(f.binding(0).unwrap().role, Role::DynamicOwner);
        f.run(Request::Disable(0));
        f.run(Request::Delete(0));
        f.stop();
    }
}

#[test]
fn all_startup_rejections_unwind_and_can_retry() {
    for failing in 0..7 {
        world!(f);
        f.prepare();
        edit(&f.s, |s| s.reject = Some((failing, -12)));
        let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
        assert!(matches!(
            f.s.run(p.start(&f.s)),
            Err(Error::Device(Fault::Command { status: -12, .. }))
        ));
        f.release().unwrap();
        edit(&f.s, |s| assert_eq!(s.direct.as_ref().unwrap().mode, None));
        let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
        f.s.run(p.start(&f.s)).unwrap();
        f.stop();
    }
}

#[test]
fn cancellation_during_each_discovery_step_and_shutdown() {
    for step in 0..7 {
        world!(f);
        f.prepare();
        let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
        assert_eq!(f.s.run_within(us(5 + step * 10), p.start(&f.s)), None);
        assert!(f.control.pending());
        if step % 2 == 0 {
            let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
            f.s.run(p.start(&f.s)).unwrap();
            assert_eq!(f.s.with_device(|m, _| m.commands.len()), 10);
            assert_eq!(f.s.run_within(us(5), p.stop(&f.s)), None);
            assert!(f.control.pending());
        }
        f.stop();
    }
}

#[test]
fn rejects_missing_concurrency_and_firmware_declines_without_mutating_prior_group() {
    world!(f);
    let mut port = f.direct.port(&mut f.radio, &mut f.control, |_| None);
    assert_eq!(
        f.s.run(port.start(&f.s)),
        Err(Error::Invalid(Invalid::State))
    );
    f.release().unwrap();
    f.start();
    f.run(add(Role::Client));
    let current = f.binding(0).unwrap();
    for cmd in [
        Request::Change(0, config(Role::Owner)),
        Request::Delete(0),
        Request::Verify(0),
    ] {
        edit(&f.s, |s| s.reject = Some((0, -16)));
        f.begin(cmd).unwrap();
        assert!(matches!(
            f.finish(),
            Err(Error::Device(Fault::Command { status: -16, .. }))
        ));
        assert_eq!(f.binding(0), Ok(current));
    }
    f.run(Request::Delete(0));
    for step in 0..2 {
        edit(&f.s, |s| s.reject = Some((step, -16)));
        assert!(matches!(
            f.release(),
            Err(Error::Device(Fault::Command { status: -16, .. }))
        ));
        assert_eq!(f.direct.state(), State::Stopping);
    }
    f.stop();
}

#[test]
fn physical_reset_invalidates_an_unconfirmed_group() {
    world!(f);
    f.start();
    f.begin(add(Role::Owner)).unwrap();
    f.s.run(f.radio.stop(&f.s, &f.pci)).unwrap();
    f.control.reset_stopped(&f.radio).unwrap();
    f.radio.drain_stopped(|_, _| {}).unwrap();
    f.s.run(f.radio.reload(&f.s, &f.pci, &image())).unwrap();
    f.radio.start(&f.s, DEPTHS, Wake::InBand).unwrap();
    assert_eq!(f.finish(), Err(Error::Invalid(Invalid::State)));
    assert!(f.release().is_err());
    f.direct.after_reset(&f.s);
    f.start();
    f.run(add(Role::Client));
    f.run(Request::Delete(0));
    f.stop();
}

#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(station, &async |s, radio, control| {
        let mut session = control.session(radio, s, 0, |_| panic!());
        session.events(Mask::p2p(), true).await?;
        session.p2p_concurrency(true).await?;
        session.up(true).await?;
        let mut table = [Group::EMPTY; 1];
        let mut direct = Controller::new(DEVICE, &mut table, WAIT)?;
        let dma = [s.alloc(128, 128)];
        direct.port(radio, control, |_| None).start(s).await?;
        for cmd in [
            add(Role::Client),
            Request::Change(0, config(Role::Owner)),
            Request::Disable(0),
            Request::Delete(0),
        ] {
            dma[0].sync_for_device(0, 128);
            radio.post(s, Buffer::Event, segment(&dma[0]), 0)?;
            let mut port = direct.port(radio, control, group::notify(&dma, Signal::parse));
            port.begin(s, cmd, &mut [])?;
            port.finish(s).await?;
        }
        direct.port(radio, control, |_| None).stop(s).await
    });
    println!("P2P {n} accesses");
    assert!(n > 0);
}

#[test]
fn unsupported_radio_and_stale_query_responses() {
    world!(f);
    f.prepare();
    for reply in [(-23, vec![]), (0, vec![0; 4])] {
        f.s.with_device(|m, _| m.replies.push_back(reply));
        let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
        assert_eq!(
            f.s.run(p.start(&f.s)),
            Err(brcmfmac::Unsupported::Direct.into())
        );
        f.release().unwrap();
    }
    let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
    f.s.run(p.start(&f.s)).unwrap();
    f.run(add(Role::Client));
    for reply in [
        vec![],
        vec![0],
        vec![0; 4],
        vec![4, 0, 0, 0],
        vec![3, 1, 0, 0],
    ] {
        f.s.with_device(|m, _| m.replies.push_back((0, reply)));
        f.begin(Request::Verify(0)).unwrap();
        assert!(matches!(
            f.finish(),
            Err(Error::Device(Fault::Response { .. }))
        ));
        assert!(!f.control.pending());
    }
    f.run(Request::Verify(0));
    f.run(Request::Delete(0));
    f.stop();
}

#[path = "p2p/negotiation.rs"]
mod negotiation;
