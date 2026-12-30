//! In-band NAN data path setup, peer consent, HTT traffic and retirement.
use super::{
    Engine, Error, Event, Fault, Inject, Interface, Invalid, Kind, Owner, PEER, Peer, R, Role, Rx,
    Up, Wait, assert_clean,
    nan::{ENABLE, SERVICE},
    start, us,
};
use ath10k::{
    Unsupported,
    htt::{Encapsulation, Options, Packet, Report},
    regs,
    wmi::{
        nan::Operation,
        ndp::{self, Target},
    },
};
use eth::MacAddr;
use hw::{DmaBuffer, Segment};
use probe::audit;
use proptest::prelude::*;
use qca_fw::wmi::Writer;

const NDI: Interface = Interface {
    id: 2,
    role: Role::NanData,
    mac: MacAddr([2, 3, 4, 5, 6, 7]),
};
const SELF: Peer = Peer {
    vdev: NDI.id,
    mac: NDI.mac,
};
const REMOTE: Peer = Peer {
    vdev: NDI.id,
    mac: MacAddr([2, 7, 6, 5, 4, 3]),
};
const TARGET: Target = Target {
    subscription: 1,
    instance: 0x10203,
    discovery: PEER.mac,
};

fn started() -> Owner {
    let mut t = Owner::new();
    t.discovery(ENABLE);
    t.discovery(Operation::Subscribe(SERVICE));
    t.command(R::Create(NDI));
    t.command(R::Add(SELF, Kind::Default));
    t.command(R::Start(ath10k::wmi::vdev::Start {
        vdev: 2,
        pmf: false,
        ..start()
    }));
    t.command(R::Up(Up {
        vdev: 2,
        aid: 0,
        bssid: SELF.mac,
    }));
    assert!(!t.mlme.tx_enabled(2));
    t
}

fn matched(t: &mut Owner) {
    t.s.with_device(|m, cx| {
        assert!(m.nan_match(cx, 1, TARGET.instance, TARGET.discovery, b"agreed"));
    });
    t.poll().unwrap();
}

fn negotiated() -> Owner {
    let mut t = started();
    matched(&mut t);
    t.command(t.mlme.initiate(2, TARGET).unwrap());
    assert!(t.mlme.path(2).unwrap().peer.is_none());
    assert_eq!(
        t.issue(R::Add(REMOTE, Kind::NanData)),
        Err(Invalid::State.into())
    );
    t.s.with_device(|m, cx| assert!(m.nan_accept(cx, 2, REMOTE.mac)));
    t.poll().unwrap();
    let peer = t.mlme.path(2).unwrap().peer.unwrap();
    assert_eq!(peer, REMOTE);
    t.command(R::Add(peer, Kind::NanData));
    assert!(!t.mlme.tx_enabled(2));
    t.s.with_device(|m, cx| assert!(m.nan_confirm(cx, 2, true)));
    t.poll().unwrap();
    assert!(t.mlme.tx_enabled(2));
    assert_eq!(t.mlme.data_peer(2).unwrap().peer, REMOTE);
    t
}

fn teardown(t: &mut Owner) {
    assert!(!t.mlme.tx_enabled(2));
    assert_eq!(t.mlme.path(2), None);
    assert_eq!(t.issue(R::Down(2)), Err(Invalid::State.into()));
    t.command(R::Remove(REMOTE));
    t.command(R::Down(2));
    t.command(R::Remove(SELF));
    t.command(R::Stop(2));
    t.command(R::Delete(2));
    t.discovery(Operation::Disable);
    assert_clean(&t.s);
}

#[test]
fn named_service_to_ethernet_and_explicit_release() {
    let mut t = negotiated();
    let peer = t.mlme.data_peer(2).unwrap().id;
    // A discovery expiry is distinct from the data link lifetime.
    t.s.with_device(|m, cx| assert!(m.nan_expire(cx, 1, None)));
    t.poll().unwrap();
    assert_eq!(t.mlme.nan().last(), None);
    assert!(t.mlme.tx_enabled(2));
    let mut packet = [0; 64];
    packet[..6].copy_from_slice(&REMOTE.mac.0);
    packet[6..12].copy_from_slice(&SELF.mac.0);
    packet[12..14].copy_from_slice(&[0x86, 0xdd]);
    packet[14] = 0x60;
    packet[19] = 10;
    packet[20] = 59;
    packet[21] = 1;
    let mut dma = t.s.alloc(64, 4);
    dma.write_bytes(0, &packet);
    dma.sync_for_device(0, 64);
    let id = t
        .plane
        .transmit(
            &mut t.c,
            &t.s,
            Packet {
                fragments: &[Segment::new(dma.bus_addr(), 64)],
                len: 64,
                vdev: 2,
                tid: 6,
                mode: Encapsulation::Ethernet,
                options: Options::NO_AGGR,
                checksum: false,
                frequency: None,
            },
        )
        .unwrap();
    t.c.reclaim(&t.s, Engine::Transmit).unwrap();
    t.s.with_device(|m, cx| {
        assert_eq!(m.data().sent.last().unwrap().packet, packet);
        packet[..12].rotate_left(6);
        assert!(m.nan_receive(cx, 2, &packet));
    });
    let mut reports = (false, false);
    while let Some(item) = t.mlme.poll(&mut t.c, &t.s, &mut t.memory.rx).unwrap() {
        if let Rx::Htt(data) = item {
            t.plane
                .process(&t.s, data, |r| match r {
                    Report::Sent(done) => {
                        assert_eq!(id, done.id);
                        reports.0 = true;
                    }
                    Report::Received(frame) => {
                        assert_eq!((frame.info().vdev, frame.info().peer), (Some(2), peer));
                        assert_eq!(frame.copy(&mut [0; 64]).unwrap(), packet);
                        reports.1 = true;
                    }
                    Report::Dropped(_) | Report::Notice(_) => panic!(),
                })
                .unwrap();
        }
    }
    assert_eq!(reports, (true, true));
    assert_eq!(t.issue(R::Remove(REMOTE)), Err(Invalid::State.into()));
    t.command(t.mlme.end_path(2).unwrap());
    t.s.with_device(|m, cx| assert!(!m.nan_receive(cx, 2, &packet)));
    teardown(&mut t);
    let trace = t.s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
}

#[test]
fn permission_is_bound_to_one_observed_match_and_owner() {
    let mut blocked = Owner::restricted(Inject::NoNanData);
    assert_eq!(
        blocked.issue(R::Create(NDI)),
        Err(Unsupported::Service(96).into())
    );
    let mut t = started();
    assert!(t.mlme.initiate(2, TARGET).is_err());
    matched(&mut t);
    for target in [
        Target {
            subscription: 2,
            ..TARGET
        },
        Target {
            instance: 0,
            ..TARGET
        },
        Target {
            discovery: REMOTE.mac,
            ..TARGET
        },
    ] {
        assert!(t.mlme.initiate(2, target).is_err());
    }
    let permission = t.mlme.initiate(2, TARGET).unwrap();
    matched(&mut t);
    assert_eq!(t.issue(permission), Err(Invalid::State.into()));
    let permission = t.mlme.initiate(2, TARGET).unwrap();
    t.s.with_device(|m, cx| assert!(m.nan_expire(cx, 1, None)));
    t.poll().unwrap();
    assert_eq!(t.issue(permission), Err(Invalid::State.into()));
    t.discovery(Operation::Subscribe(SERVICE));
    matched(&mut t);
    let command = t.mlme.initiate(2, TARGET).unwrap();
    t.fault(Inject::Status(5));
    assert_eq!(t.issue(command), Err(Fault::Rejected(0x38002, 5).into()));
    assert_eq!(t.mlme.path(2), None);
    assert_eq!(t.issue(command), Err(Invalid::State.into()));
    assert_clean(&t.s);
}

#[test]
fn remote_rejection_and_early_positive_confirmation() {
    let mut t = started();
    matched(&mut t);
    t.command(t.mlme.initiate(2, TARGET).unwrap());
    t.s.with_device(|m, cx| assert!(m.nan_confirm(cx, 2, false)));
    t.poll().unwrap();
    assert_eq!(t.mlme.path(2), None);
    matched(&mut t);
    t.command(t.mlme.initiate(2, TARGET).unwrap());
    t.s.with_device(|m, cx| {
        assert!(m.nan_accept(cx, 2, REMOTE.mac));
        assert!(m.nan_confirm(cx, 2, true));
    });
    t.poll().unwrap();
    assert!(!t.mlme.tx_enabled(2));
    assert_eq!(
        t.issue(R::Add(REMOTE, Kind::Default)),
        Err(Invalid::State.into())
    );
    t.command(R::Add(REMOTE, Kind::NanData));
    assert!(t.mlme.tx_enabled(2));
    t.s.with_device(|m, cx| assert!(m.nan_disconnect(cx, 2)));
    t.poll().unwrap();
    teardown(&mut t);
}

fn end_record(instance: u32, remaining: u32) -> Vec<u8> {
    let mut b = [0; 128];
    let mut w = Writer::command(&mut b, 0x38007).unwrap();
    Writer::array(w.reserve(18, 32).unwrap())
        .words(512, &[1, 2, 0, instance, 0x0506_0702, 0x0304, remaining])
        .unwrap();
    let n = w.finish();
    b[..n].to_vec()
}

#[test]
fn cancelled_end_resumes_after_matching_release_only() {
    let mut t = negotiated();
    let id = t.mlme.path(2).unwrap().instance;
    t.fault(Inject::Status(9));
    assert_eq!(
        t.issue(t.mlme.end_path(2).unwrap()),
        Err(Fault::Rejected(0x38004, 9).into())
    );
    assert!(t.mlme.tx_enabled(2));
    t.fault(Inject::DropEvent(0x38007));
    let req = t.mlme.end_path(2).unwrap();
    assert!(
        t.s.run_within(
            us(25),
            t.mlme
                .issue(&mut t.c, &t.s, req, &mut t.memory.workspace(), |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(0x38007)));
    assert!(!t.mlme.tx_enabled(2));
    assert!(t.mlme.end_path(2).is_err());
    t.mlme.observe(Rx::Wmi(&end_record(id + 1, 0))).unwrap();
    assert!(t.mlme.observe(Rx::Wmi(&end_record(id, 1))).is_err());
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(0x38007)));
    t.fault(Inject::None);
    t.s.with_device(|m, cx| m.event(cx, &end_record(id, 0)));
    t.s.run(t.mlme.finish(&mut t.c, &t.s, &mut t.memory.rx, |_| Ok(())))
        .unwrap();
    teardown(&mut t);
}

#[test]
fn early_end_and_late_ack_remain_distinct() {
    let mut t = negotiated();
    t.fault(Inject::DropEvent(0x38004));
    assert!(matches!(
        t.issue(t.mlme.end_path(2).unwrap()),
        Err(Error::Timeout {
            waiting_for: Wait::Wmi(0x38004),
            ..
        })
    ));
    assert_eq!(t.mlme.path(2), None);
    assert!(t.mlme.pending().is_some());
    t.fault(Inject::None);
    t.event(0x38004, 509, &[1, 0, 0]);
    t.poll().unwrap();
    assert!(t.mlme.pending().is_some());
    t.event(0x38004, 509, &[2, 0, 0]);
    t.poll().unwrap();
    teardown(&mut t);
}

#[test]
fn malformed_batch_and_missing_channel_are_rejected() {
    let end = end_record(33, 0);
    for n in 0..end.len() {
        assert!(Event::parse(&end[..n]).is_err());
    }
    let mut b = [0; 128];
    let mut w = Writer::command(&mut b, 0x38006).unwrap();
    w.words(511, &[2, 1, 0, 0, 0, 0, 0, 0, 1, 1]).unwrap();
    for tag in [17, 17, 18, 16] {
        w.push(tag, &[]).unwrap();
    }
    let n = w.finish();
    assert!(Event::parse(&b[..n]).is_err());
}

proptest! {
    #[test]
    fn end_fields(instance in any::<u32>(), remaining in any::<u32>()) {
        let m=end_record(instance,remaining);
        let Event::Path(ndp::Event::Ended(list))=Event::parse(&m).unwrap() else {panic!()};
        let e=list.records().next().unwrap();
        prop_assert_eq!((e.peer,e.instance,e.remaining),(REMOTE,instance,remaining));
    }
    #[test]
    fn confirm_counts(count in any::<u32>(), n in 0usize..4) {
        let mut b=[0;256];
        let mut w=Writer::command(&mut b,0x38006).unwrap();
        w.words(511,&[2,1,0,0,0,0,0,0,1,count]).unwrap();
        w.push(17,&[]).unwrap();
        w.push(17,&[]).unwrap();
        let mut list=Writer::array(w.reserve(18,n*28).unwrap());
        for _ in 0..n {list.words(80,&[2412,0,0,0,0,0]).unwrap();}
        w.words(16,&[1;3][..n]).unwrap();
        let length=w.finish();
        prop_assert_eq!(Event::parse(&b[..length]).is_ok(), count as usize==n);
    }
}

async fn exercise(s: &super::S, mmio: impl hw::Mmio) -> ath10k::Result<()> {
    use super::{DEPTHS, Fw, SETTINGS, Scratch, alloc, config, data};
    let mut controller = ath10k::Controller::new(mmio, alloc(s, DEPTHS), config())?;
    let mut firmware = Fw::new(s.alloc(1024, 64), ath10k::htt::Format::Native);
    let mut plane = data(s, SETTINGS);
    let mut storage = Scratch::new();
    let mut io = storage.workspace();
    controller
        .start(s, &mut firmware, &mut plane, &mut io, |_| Ok(()))
        .await?;
    let mut owner = firmware.management()?;
    let prepare = [
        owner.nan().request(ENABLE),
        R::Create(NDI),
        R::Add(SELF, Kind::Default),
        R::Start(ath10k::wmi::vdev::Start {
            vdev: 2,
            pmf: false,
            ..start()
        }),
        R::Up(Up {
            vdev: 2,
            aid: 0,
            bssid: SELF.mac,
        }),
    ];
    for command in prepare {
        owner
            .issue(&mut controller, s, command, &mut io, |_| Ok(()))
            .await?;
    }
    owner
        .issue(
            &mut controller,
            s,
            owner.nan().request(Operation::Subscribe(SERVICE)),
            &mut io,
            |_| Ok(()),
        )
        .await?;
    s.with_device(|m, cx| assert!(m.nan_match(cx, 1, TARGET.instance, TARGET.discovery, b"ok")));
    owner
        .issue(&mut controller, s, R::Echo(1), &mut io, |_| Ok(()))
        .await?;
    owner
        .issue(
            &mut controller,
            s,
            owner.initiate(2, TARGET)?,
            &mut io,
            |_| Ok(()),
        )
        .await?;
    s.with_device(|m, cx| assert!(m.nan_accept(cx, 2, REMOTE.mac)));
    owner
        .issue(&mut controller, s, R::Echo(2), &mut io, |_| Ok(()))
        .await?;
    owner
        .issue(
            &mut controller,
            s,
            R::Add(REMOTE, Kind::NanData),
            &mut io,
            |_| Ok(()),
        )
        .await?;
    s.with_device(|m, cx| assert!(m.nan_confirm(cx, 2, true)));
    owner
        .issue(&mut controller, s, R::Echo(3), &mut io, |_| Ok(()))
        .await?;
    assert!(owner.tx_enabled(2));
    for command in [
        owner.end_path(2)?,
        R::Remove(REMOTE),
        R::Down(2),
        R::Remove(SELF),
        R::Stop(2),
        R::Delete(2),
        owner.nan().request(Operation::Disable),
    ] {
        owner
            .issue(&mut controller, s, command, &mut io, |_| Ok(()))
            .await?;
    }
    controller.quiesce(s)?;
    controller.after_reset(s);
    firmware.after_reset();
    plane.after_reset(|_| panic!());
    owner.after_reset(|_| panic!());
    Ok(())
}

#[test]
fn loss_during_negotiation_and_release() {
    use probe::fault::{Faulty, Removal};
    let run = |k| {
        let s = sim::Sim::new(
            ath10k_model::Model::new(ath10k_model::ModelConfig::firmware()),
            super::BASE,
        );
        let fault = Removal::after(k);
        let io = Faulty::new(s.mmio(), &fault);
        let r = s
            .run_within(hw::time::ms(5), exercise(&s, io))
            .expect("bounded");
        if fault.lost_reads() > 0 {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        } else {
            r.unwrap();
            assert_clean(&s);
        }
        fault.accesses()
    };
    let n = run(u64::MAX);
    println!("ath10k NAN data path accesses {n}");
    for k in 0..=n {
        run(k);
    }
}
