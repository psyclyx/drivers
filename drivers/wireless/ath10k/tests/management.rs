//! Station, AP and power lifecycle over real DMA messages.
mod common;
#[path = "management/nan.rs"]
mod nan;
#[path = "management/offload.rs"]
mod offload;
#[path = "management/path.rs"]
mod path;
#[path = "management/regulatory.rs"]
mod regulatory;
#[path = "management/roaming.rs"]
mod roaming;
#[path = "management/sleep.rs"]
mod sleep;
#[path = "management/telemetry.rs"]
mod telemetry;
#[path = "management/wake.rs"]
mod wake;
use ath10k::{
    Engine, Error, Escalation, Fault, Invalid, Result, Rx, Service, State, Wait,
    wmi::{
        Bss, Event, Management, Request as R, Sleep, WAKE_ENGINE,
        channel::{Channel, Domain, Phy, Policy},
        event::Wake,
        mgmt::Packet,
        peer::{Association, Capabilities, Cipher, Key, Kind, Peer},
        scan::{Id, Scan},
        setting::{Radio, Remote, Setting, Station, Vdev},
        vdev::{Access, Interface, Role, Start, Template, Up},
        wake::{Network, NetworkList, Pattern, Triggers},
    },
};
use ath10k_model::Fault as Inject;
use common::*;
use eth::MacAddr;
use hw::{DmaBuffer, Segment, time::us};
use qca_fw::wmi::Writer;
use wlan::{Band, Definition};

const ADDRESS: MacAddr = MacAddr([2, 1, 2, 3, 4, 5]);
const PEER: Peer = Peer {
    vdev: 1,
    mac: MacAddr([2, 7, 8, 9, 0, 1]),
};
const STA: Interface = Interface {
    id: 1,
    role: Role::Station,
    mac: ADDRESS,
};
const ID: Id = Id::linux(1);
fn primary() -> wlan::Channel {
    wlan::Channel::new(Band::Ghz5, 36).unwrap()
}
fn channel() -> Channel {
    Channel {
        definition: Definition::single(primary()).unwrap(),
        phy: Phy::Legacy,
        policy: Policy::HT | Policy::VHT,
        minimum: 0,
        maximum: 22,
        regulatory: 22,
        antenna: 0,
    }
}
fn start() -> Start<'static> {
    Start {
        vdev: 1,
        channel: channel(),
        interval: 100,
        dtim: 2,
        ssid: b"",
        hidden: false,
        pmf: true,
        rate: 0,
        power: 0,
        no_ack: false,
    }
}
fn association() -> Association<'static> {
    Association {
        peer: PEER,
        reassociate: false,
        aid: 7,
        flags: Capabilities::QOS | Capabilities::PTK,
        capabilities: 0x431,
        listen: 10,
        ht: 0,
        maximum: 65535,
        density: 4,
        rate_caps: 0,
        streams: 1,
        vht: 0,
        channel: channel(),
        legacy: &[12, 24, 48],
        mcs: &[],
        vht_rates: [0; 4],
    }
}
fn beacon() -> Vec<u8> {
    let mut frame = vec![0; 36];
    frame[0] = 0x80;
    frame[4..10].fill(255);
    frame[10..16].copy_from_slice(&ADDRESS.0);
    frame[16..22].copy_from_slice(&ADDRESS.0);
    frame[32] = 100;
    frame.extend_from_slice(&[0, 3, b'a', b'b', b'c', 5, 4, 0, 2, 0, 0]);
    frame
}
struct Owner {
    s: S,
    c: C,
    _fw: Fw,
    plane: Plane,
    mlme: Management,
    memory: Scratch,
}
impl Owner {
    fn new() -> Self {
        Self::with(ath10k_model::ModelConfig::firmware())
    }
    fn with(cfg: ath10k_model::ModelConfig) -> Self {
        let (s, c, fw, plane) = operational_with(cfg);
        let mlme = fw.management().unwrap();
        Self {
            s,
            c,
            _fw: fw,
            plane,
            mlme,
            memory: Scratch::new(),
        }
    }
    fn station() -> Self {
        Self::new().join()
    }
    fn join(self) -> Self {
        let mut t = self;
        t.command(R::Create(STA));
        t.command(R::Add(PEER, Kind::Default));
        t.command(R::Start(start()));
        t.command(R::Associate(association()));
        t.command(R::Up(Up {
            vdev: 1,
            aid: 7,
            bssid: PEER.mac,
        }));
        t
    }
    fn issue(&mut self, v: R<'_>) -> Result<()> {
        self.s.run(self.mlme.issue(
            &mut self.c,
            &self.s,
            v,
            &mut self.memory.workspace(),
            |_| Ok(()),
        ))
    }
    fn command(&mut self, v: R<'_>) {
        self.issue(v).unwrap();
        assert_eq!(self.mlme.pending(), None);
        assert_clean(&self.s);
    }
    fn event(&mut self, id: u32, tag: u16, v: &[u32]) {
        let mut b = [0; 128];
        let mut w = Writer::command(&mut b, id).unwrap();
        w.words(tag, v).unwrap();
        let n = w.finish();
        self.s.with_device(|m, cx| m.event(cx, &b[..n]));
    }
    fn poll(&mut self) -> Result<()> {
        while self
            .mlme
            .poll(&mut self.c, &self.s, &mut self.memory.rx)?
            .is_some()
        {}
        Ok(())
    }
    fn suspend(&mut self, mode: Sleep) -> Result<()> {
        self.s.run(self.mlme.suspend(
            &mut self.c,
            &self.s,
            mode,
            &self.plane,
            &mut self.memory.workspace(),
            |_| Ok(()),
        ))
    }
    fn resume(&mut self) -> Result<Option<Wake>> {
        self.s.run(
            self.mlme
                .resume(&mut self.c, &self.s, &mut self.memory.workspace(), |_| {
                    Ok(())
                }),
        )
    }
    fn fault(&self, f: Inject) {
        self.s.with_device(|m, _| m.inject(f));
    }
    fn teardown(&mut self) {
        self.command(R::Down(1));
        self.command(R::Remove(PEER));
        self.command(R::Stop(1));
        self.command(R::Delete(1));
        assert_eq!(self.mlme.port(1), None);
        assert_eq!(self.mlme.station(PEER), None);
        self.s.with_device(|m, _| {
            assert_eq!(m.radio().ports.len(), 0);
            assert_eq!(m.radio().peers.len(), 0);
        });
    }
}

#[test]
fn station_and_key_lifecycle() {
    let mut t = Owner::new();
    t.command(R::Domain(Domain {
        current: 3,
        codes: [1, 2],
        limits: [11, 12],
    }));
    t.command(R::Channels(&[channel()]));
    t.command(R::Set(Setting::Radio(Radio::RxChains, 3)));
    t.command(R::Create(STA));
    t.command(R::Set(Setting::Interface(1, Vdev::Streams, 2)));
    t.command(R::Set(Setting::Station(1, Station::Idle, 50)));
    t.command(R::Set(Setting::Sleep(1, true)));
    t.command(R::Add(PEER, Kind::Default));
    let id = t.mlme.station(PEER).unwrap().id;
    assert_eq!(t.mlme.mapped(id).unwrap().peer, PEER);
    assert_eq!(t.issue(R::Delete(1)), Err(Error::Invalid(Invalid::State)));
    t.command(R::Start(start()));
    let up = Up {
        vdev: 1,
        aid: 7,
        bssid: PEER.mac,
    };
    assert_eq!(t.issue(R::Up(up)), Err(Error::Invalid(Invalid::State)));
    t.command(R::Associate(association()));
    t.command(R::Up(up));
    assert_eq!(t.mlme.port(1).unwrap().bss, Bss::Up(up));
    let key = Key {
        peer: PEER,
        slot: 0,
        group: false,
        cipher: Cipher::Ccmp,
        material: &[0x55; 16],
    };
    t.command(R::Key(key));
    assert_eq!(t.memory.tx[..120], [0; 120]);
    t.command(R::Set(Setting::Peer(PEER, Remote::Authorize, 1)));
    assert!(t.mlme.station(PEER).unwrap().authorized);
    t.s.with_device(|m, _| assert!(m.radio().slots.contains(&(1, PEER.mac, 0, false))));
    t.command(R::Restart(start()));
    assert_eq!(t.mlme.port(1).unwrap().bss, Bss::Up(up));
    t.command(R::Key(Key {
        cipher: Cipher::Clear,
        material: &[],
        ..key
    }));
    t.s.with_device(|m, _| assert_eq!(m.radio().slots.len(), 0));
    t.command(R::Flush(PEER, u32::MAX));
    t.teardown();
}

#[test]
fn access_point_templates_and_queue_pause() {
    let mut t = Owner::new();
    t.command(R::Create(Interface {
        role: Role::AccessPoint,
        ..STA
    }));
    t.command(R::Start(Start {
        ssid: b"abc",
        ..start()
    }));
    let frame = beacon();
    let template = Template {
        vdev: 1,
        frame: &frame,
        caps: 0,
        erp: 0,
        probe: &[],
    };
    t.command(R::Template(template));
    let mut probe = frame.clone();
    probe[0] = 0x50;
    t.command(R::Template(Template {
        frame: &probe,
        ..template
    }));
    t.command(R::Wmm(
        1,
        &[Access {
            windows: [15, 1023],
            aifs: 3,
            txop: 0,
            admission: false,
            no_ack: false,
        }; 4],
    ));
    t.command(R::Up(Up {
        vdev: 1,
        aid: 0,
        bssid: ADDRESS,
    }));
    t.command(R::Add(PEER, Kind::Default));
    t.command(R::Associate(association()));
    t.s.with_device(|m, _| {
        let p = &m.radio().ports[&1];
        assert_eq!(p.beacon, frame);
        assert_eq!(p.probe, probe);
    });
    assert!(t.mlme.tx_enabled(1));
    t.event(0x4005, 230, &[4, 0, 2, 0, 0]);
    t.event(0x4005, 230, &[5, 0, 2, 0, 0]);
    t.event(0x4005, 230, &[4, 1, 2, 0, 0]);
    t.poll().unwrap();
    assert!(!t.mlme.tx_enabled(1));
    t.event(0x4005, 230, &[5, 1, 2, 0, 0]);
    t.event(0x1e004, 231, &[0, 0, 1]);
    t.poll().unwrap();
    assert!(!t.mlme.tx_enabled(1));
    t.event(0x1e004, 231, &[0, 0, 2]);
    t.poll().unwrap();
    assert!(t.mlme.tx_enabled(1));
    t.teardown();
}

#[test]
fn scanning_and_cancel() {
    let mut t = Owner::new();
    t.command(R::Create(STA));
    let channels = [primary()];
    let scan = Scan {
        ssids: &[b"abc", b""],
        extra: &[1, 1, 12],
        ..Scan::passive(ID, &channels)
    };
    t.command(R::Scan(scan));
    assert_eq!(t.mlme.scanning(), Some(ID));
    assert_eq!(
        t.issue(R::Scan(scan)),
        Err(Error::Invalid(Invalid::Pending))
    );
    assert_eq!(
        t.suspend(Sleep::Wireless),
        Err(Error::Invalid(Invalid::Busy))
    );
    t.event(0x3001, 36, &[2, 0, 0, 0xa001, 0xa111, 1]);
    t.poll().unwrap();
    assert_eq!(t.mlme.scanning(), Some(ID));
    t.command(R::Cancel(ID));
    assert_eq!(t.mlme.scanning(), None);
    t.command(R::Scan(Scan::passive(ID, &channels)));
    t.s.with_device(|m, cx| {
        m.management_rx(cx, 36, 0, &beacon());
        m.scan_complete(cx, 0);
    });
    let mut network = false;
    while let Some(msg) = t.mlme.poll(&mut t.c, &t.s, &mut t.memory.rx).unwrap() {
        if let Rx::Wmi(bytes) = msg
            && let Event::Receive(v) = Event::parse(bytes).unwrap()
        {
            let b = v.frame().unwrap().beacon().unwrap();
            assert_eq!(b.ssid, Some(b"abc".as_slice()));
            assert_eq!(v.channel, 36);
            network = true;
        }
    }
    assert!(network);
    assert_eq!(t.mlme.scanning(), None);
    t.command(R::Delete(1));
}

#[test]
fn failed_start_rolls_back() {
    let mut t = Owner::new();
    t.command(R::Create(STA));
    t.fault(Inject::Status(17));
    let error = t.issue(R::Start(start())).unwrap_err();
    assert_eq!(error, Error::Device(Fault::Rejected(0x5001, 17)));
    assert_eq!(C::escalation(error), Escalation::None);
    assert_eq!(t.mlme.port(1).unwrap().bss, Bss::Created);
    assert_eq!(t.mlme.pending(), None);
    t.fault(Inject::None);
    t.command(R::Start(start()));
    t.command(R::Stop(1));
    t.command(R::Delete(1));
}

#[test]
fn unrelated_echo_does_not_release_pending() {
    let mut t = Owner::new();
    t.fault(Inject::DropEvent(0x1d001));
    t.event(0x1d001, 54, &[19]);
    let error = t.issue(R::Echo(20)).unwrap_err();
    assert!(matches!(
        error,
        Error::Timeout {
            waiting_for: Wait::Wmi(0x1d001),
            ..
        }
    ));
    assert_eq!(t.issue(R::Echo(19)), Err(Error::Invalid(Invalid::Pending)));
    t.event(0x1d001, 54, &[20]);
    t.s.run(t.mlme.finish(&mut t.c, &t.s, &mut t.memory.rx, |_| Ok(())))
        .unwrap();
    assert_eq!(t.mlme.pending(), None);
    t.fault(Inject::None);
    t.command(R::Echo(21));
}

#[test]
fn management_tx_receive_and_bundles() {
    let mut t = Owner::new();
    t.command(R::Create(STA));
    t.poll().unwrap();
    let frame = beacon();
    let mut dma = t.s.alloc(frame.len(), 8);
    dma.write_bytes(0, &frame);
    dma.sync_for_device(0, frame.len());
    let packet = Packet {
        vdev: 1,
        mapping: Segment::new(dma.bus_addr(), frame.len() as u32),
        frame: &frame,
    };
    let send = |t: &mut Owner| {
        t.mlme
            .transmit(&mut t.c, &t.s, packet, &mut t.memory.tx)
            .unwrap()
    };
    assert_eq!(send(&mut t), 0);
    assert_eq!(t.mlme.outstanding(), 1);
    t.poll().unwrap();
    assert_eq!(t.mlme.outstanding(), 0);
    t.s.with_device(|m, _| assert_eq!(m.radio().management, core::slice::from_ref(&frame)));
    t.fault(Inject::NoMgmt);
    assert_eq!(send(&mut t), 0);
    t.poll().unwrap();
    assert_eq!(send(&mut t), 1);
    t.poll().unwrap();
    assert_eq!(
        t.suspend(Sleep::Wireless),
        Err(Error::Invalid(Invalid::Busy))
    );
    let batch = |t: &mut Owner, ids: [u32; 2]| {
        let mut bytes = [0; 80];
        let mut w = Writer::command(&mut bytes, 0x7007).unwrap();
        w.words(552, &[2]).unwrap();
        w.words(16, &ids).unwrap();
        w.words(16, &[0, 0]).unwrap();
        let n = w.finish();
        t.s.with_device(|m, cx| m.event(cx, &bytes[..n]));
        t.poll()
    };
    assert_eq!(batch(&mut t, [0, 0]), Err(Error::Device(Fault::Protocol)));
    assert_eq!(t.mlme.outstanding(), 2);
    batch(&mut t, [1, 0]).unwrap();
    assert_eq!(t.mlme.outstanding(), 0);
    assert_eq!(send(&mut t), 0);
    t.c.quiesce(&t.s).unwrap();
    t.s.with_device(|m, _| m.reset());
    t.c.after_reset(&t.s);
    let mut returned = vec![];
    t.mlme.after_reset(|id| returned.push(id));
    assert_eq!(returned, [0]);
}

#[test]
fn wireless_and_target_sleep() {
    let mut t = Owner::new();
    t.command(R::Create(STA));
    t.command(R::Wake(1, Triggers::LOST_BEACON | Triggers::PATTERN, true));
    t.command(R::Pattern(Pattern {
        vdev: 1,
        slot: 3,
        offset: 0,
        bytes: &[5; 20],
        mask: &[255; 20],
    }));
    let networks = [Network {
        ssid: b"test",
        threshold: Some(-71),
        hidden: false,
    }];
    t.command(R::Networks(NetworkList {
        vdev: 1,
        networks: &networks,
        channels: &[primary()],
        passive: true,
        fast: 5000,
        iterations: 2,
        slow: 30000,
        delay: 1,
        privacy: None,
    }));
    t.command(R::Echo(0x33));
    t.s.with_device(|m, _| {
        let p = &m.radio().ports[&1];
        assert_eq!((p.events, p.patterns, p.networks), (0x201, 8, 1));
    });
    t.suspend(Sleep::Wireless).unwrap();
    assert_eq!(WAKE_ENGINE, Engine::Event);
    assert_eq!(t.c.state(), State::Suspended);
    assert_eq!(
        t.c.send(&t.s, Service::Wmi, b"tx"),
        Err(Error::Invalid(Invalid::State))
    );
    t.fault(Inject::WakeReason(22));
    assert_eq!(t.resume().unwrap().unwrap().reason, 22);
    assert_eq!(t.c.state(), State::Running);
    t.command(R::RemovePattern(1, 3));
    t.command(R::StopNetworks(1));
    t.command(R::Wake(1, Triggers::LOST_BEACON | Triggers::PATTERN, false));
    t.suspend(Sleep::Target(false)).unwrap();
    assert_eq!(t.resume(), Ok(None));
    t.command(R::Echo(0x34));
    t.s.with_device(|m, _| {
        let p = &m.radio().ports[&1];
        assert_eq!((p.events, p.patterns, p.networks), (0, 0, 0));
    });
    assert_clean(&t.s);
}

#[test]
fn cancelled_wake_waits_for_one_reply() {
    let mut t = Owner::new();
    t.suspend(Sleep::Wireless).unwrap();
    t.fault(Inject::DropEvent(0x13001));
    assert!(
        t.s.run_within(
            us(25),
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(t.c.state(), State::Resuming);
    t.event(0x13001, 49, &[0, 0, 9, 0]);
    assert_eq!(t.resume().unwrap().unwrap().reason, 9);
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, 0x13004, 0x13005]));
    assert_clean(&t.s);
}

#[test]
fn cancelled_resume_before_credit_retries_publication() {
    let mut t = Owner::new();
    t.fault(Inject::NoCredit);
    t.suspend(Sleep::Wireless).unwrap();
    t.fault(Inject::None);
    assert!(
        t.s.run_within(
            us(25),
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(t.c.state(), State::Resuming);
    t.s.with_device(|m, cx| m.message(cx, Engine::Event, 2, &[], Some(2)));
    assert!(t.resume().unwrap().is_some());
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, 0x13004, 0x13005]));
    assert_clean(&t.s);
}
#[test]
fn ipa_per_station_steering_and_power_guard() {
    let mut t = Owner::station();
    assert_eq!(t.issue(R::Ipa(STA, true)), Err(Invalid::State.into()));
    let mut w = prepared(&t.s, &t.plane);
    t.s.run(
        w.bind(&mut t.c, &t.s, &t.plane, BELLS, &mut t.memory.rx, |msg| {
            t.mlme.observe(msg)
        }),
    )
    .unwrap();
    t.s.run(w.enable(&mut t.c, &t.s, &mut t.memory.rx, |msg| t.mlme.observe(msg)))
        .unwrap();
    assert_eq!(
        t.issue(R::Ipa(
            Interface {
                role: Role::AccessPoint,
                ..STA
            },
            true
        )),
        Err(Invalid::State.into())
    );
    t.command(R::Ipa(STA, true));
    assert!(t.mlme.port(1).unwrap().ipa);
    assert_eq!(t.issue(R::Down(1)), Err(Invalid::State.into()));
    t.command(R::Echo(3));
    t.s.with_device(|m, cx| {
        assert!(m.radio().ports[&1].ipa);
        assert_eq!(m.wdi_rx(cx, 0, &[1; 34]), None);
        assert_eq!(m.wdi_rx(cx, 1, &[2; 34]).unwrap(), [2; 34]);
    });
    assert_eq!(t.suspend(Sleep::Wireless), Err(Invalid::Busy.into()));
    t.s.run(w.pause(&mut t.c, &t.s, &mut t.memory.rx, |msg| t.mlme.observe(msg)))
        .unwrap();
    t.suspend(Sleep::Wireless).unwrap();
    assert!(t.resume().unwrap().is_some());
    t.s.run(w.enable(&mut t.c, &t.s, &mut t.memory.rx, |msg| t.mlme.observe(msg)))
        .unwrap();
    t.command(R::Ipa(STA, false));
    t.command(R::Echo(4));
    assert!(!t.mlme.port(1).unwrap().ipa);
    t.s.with_device(|m, cx| assert_eq!(m.wdi_rx(cx, 1, &[2; 34]), None));
    t.s.run(w.pause(&mut t.c, &t.s, &mut t.memory.rx, |msg| t.mlme.observe(msg)))
        .unwrap();
    t.teardown();
    t.c.quiesce(&t.s).unwrap();
    t.s.with_device(|m, _| m.reset());
    t.c.after_reset(&t.s);
    w.after_reset(&t.s);
}
