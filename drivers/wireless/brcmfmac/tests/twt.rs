//! Target wake time negotiation, event DMA and actual packet counters.
mod common;
#[path = "common/group.rs"]
mod group;
#[path = "twt/protocol.rs"]
mod protocol;
use brcmfmac::{
    Buffer, Control, Error, Fault, Flow, Invalid, Poll, Ring, Slot, Wake,
    device::station::twt::{Confirmation, Reply},
    wire::wl::{
        event::{Event, Kind, Mask},
        mlo,
        scan::{Dwell, Join, Target},
        twt::{self, Command, Config, Detail, Id, Limits, Link, Notice, Range, Snapshot, Stats},
    },
};
use brcmfmac_model::{AccessLink, AccessPoint, MultiLink, Station, TargetWake};
use common::*;
use eth::MacAddr;
use hw::{DmaBuffer, time::us};

const PEER: MacAddr = MacAddr([2, 3, 4, 5, 6, 7]);
const ALLOWED: Limits = Limits {
    duration: Range { min: 64, max: 4000 },
    interval: Range {
        min: 512,
        max: 100_000,
    },
};
const REQUEST: Limits = Limits {
    duration: Range { min: 300, max: 500 },
    interval: Range {
        min: 2000,
        max: 4000,
    },
};
fn config(session: Option<Id>, link: Option<Link>) -> Command {
    Command::Configure(Config {
        session,
        requested: REQUEST,
        limits: ALLOWED,
        link,
    })
}
fn install(s: &S) -> Control<D> {
    let ap = AccessPoint {
        peer: KEY.destination.0,
        ssid: b"sample".to_vec(),
        channel: 0xd024,
        rssi: -47,
        extra: vec![],
    };
    let mut station = Station::new(KEY.source.0, vec![ap]);
    station.twt = Some(TargetWake::new([13, 18], [64, 4000, 512, 100_000]));
    s.with_device(|m, _| m.station = Some(station));
    Control::new(s.alloc(1024, 128), s.alloc(1024, 128))
}
fn engine<T>(s: &S, f: impl FnOnce(&mut TargetWake) -> T) -> T {
    s.with_device(|m, _| f(m.station.as_mut().unwrap().twt.as_mut().unwrap()))
}
fn mask() -> Mask {
    let mut events = Mask::EMPTY;
    events.set(Kind::TWT, true).unwrap();
    events
}
fn join(ml: bool) -> Join<'static> {
    Join {
        version: 3,
        ssid: b"sample",
        target: Target::Only(KEY.destination),
        mld: ml.then_some(PEER),
        dwell: Dwell::FIRMWARE,
        channels: &[],
    }
}

fn associate(s: &S, radio: &mut Radio<'_>, control: &mut Control<D>, ml: bool) -> Option<Link> {
    let mut c = control.session(radio, s, 0, |_| panic!());
    s.run(c.events(mask(), true)).unwrap();
    s.run(c.up(true)).unwrap();
    let links = if ml {
        s.with_device(|m, _| {
            m.station.as_mut().unwrap().multi_link = Some(MultiLink::new(
                2,
                PEER.0,
                vec![
                    AccessLink {
                        id: 11,
                        peer: KEY.destination.0,
                        channel: 0xd024,
                        power: 1,
                    },
                    AccessLink {
                        id: 7,
                        peer: [2, 0, 0, 0, 1, 1],
                        channel: 0x5005,
                        power: 2,
                    },
                ],
            ));
        });
        let config = s
            .run(c.mlo_capabilities())
            .unwrap()
            .configuration(KEY.source)
            .unwrap();
        s.run(c.configure_mlo(config, true)).unwrap();
        Some(mlo::Station::new(
            config,
            mlo::Route {
                interface: 0,
                bss: 0,
            },
        ))
    } else {
        None
    };
    s.run(c.join(join(ml), &mut [0; 128])).unwrap();
    let mut cmd = c.begin_twt(Command::Capabilities).unwrap();
    let Reply::Capabilities(caps) = s.run(c.finish_twt(&mut cmd, &mut [0; 8])).unwrap() else {
        panic!()
    };
    assert!(caps.device.request() && caps.device.flexible() && caps.device.broadcast());
    assert!(caps.peer.respond() && caps.peer.required());
    let mut cmd = c.begin_twt(Command::Range).unwrap();
    assert_eq!(
        s.run(c.finish_twt(&mut cmd, &mut [0; 20])),
        Ok(Reply::Limits(ALLOWED))
    );
    links.map(|mut state| {
        s.run(c.mlo_status(&mut state)).unwrap();
        Link::from(state.link(1).unwrap())
    })
}
fn report_for(event: Event<'_>) -> brcmfmac::Result<Option<Notice>> {
    event.twt()
}
fn change(
    s: &S,
    radio: &mut Radio<'_>,
    control: &mut Control<D>,
    command: Command,
) -> (Confirmation, Notice) {
    let dma = [s.alloc(256, 128)];
    dma[0].sync_for_device(0, 256);
    radio.post(s, Buffer::Event, segment(&dma[0]), 0).unwrap();
    let mut report = None;
    let mut consume = group::notify(&dma, report_for);
    let mut client = control.session(radio, s, 0, |c| report = consume(c));
    let mut cmd = client.begin_twt(command).unwrap();
    let Reply::Submitted(token) = s.run(client.finish_twt(&mut cmd, &mut [])).unwrap() else {
        panic!()
    };
    assert!(!cmd.pending());
    let notice = report.unwrap_or_else(|| {
        let Poll::Item(c) = radio.poll(s, Ring::Control).unwrap() else {
            panic!()
        };
        consume(c).unwrap()
    });
    let session = control.session(radio, s, 0, |_| panic!());
    assert_eq!(session.matches_twt(token, notice), Ok(true));
    assert_eq!(
        session.matches_twt(
            token,
            Notice {
                interface: 1,
                ..notice
            }
        ),
        Ok(false)
    );
    (token, notice)
}
fn stats(
    s: &S,
    radio: &mut Radio<'_>,
    control: &mut Control<D>,
    session: Id,
    clear: bool,
) -> Snapshot {
    let mut caller = control.session(radio, s, 0, |_| panic!());
    let mut cmd = caller.begin_twt(Command::Stats { session, clear }).unwrap();
    let mut bytes = [0; twt::STATS_BYTES];
    let Reply::Stats(mut results) = s.run(caller.finish_twt(&mut cmd, &mut bytes)).unwrap() else {
        panic!()
    };
    assert_eq!(results.len(), 1);
    results.next().unwrap()
}

#[test]
fn service_periods_count_actual_dma_and_disconnect_ends_the_schedule() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 6];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    assert_eq!(associate(&s, &mut radio, &mut control, false), None);
    let (_, start) = change(&s, &mut radio, &mut control, config(None, None));
    let id = start.session.unwrap();
    let Detail::Agreement(a) = start.detail else {
        panic!()
    };
    assert!(!a.update() && a.info());
    assert_eq!((a.wake, a.duration, a.interval), (0x1_0000_0002, 400, 3000));
    for early in [None, Some(104)] {
        assert!(engine(&s, |t| t.begin_period(id.raw())));
        group::traffic(&s, &mut radio, 0, KEY.source, KEY.destination);
        if early.is_some() {
            group::traffic(&s, &mut radio, 0, KEY.source, KEY.destination);
        }
        assert!(engine(&s, |t| t.end_period(early)));
    }
    let counters = stats(&s, &mut radio, &mut control, id, true);
    assert_eq!(counters.peer, KEY.destination);
    assert_eq!(counters.sequence, 2);
    assert_eq!(counters.tx, counters.rx);
    assert_eq!(
        (
            counters.tx.total,
            counters.tx.minimum,
            counters.tx.maximum,
            counters.tx.average,
            counters.tx.bytes
        ),
        (3, 1, 2, 1, 18)
    );
    assert_eq!((counters.early_count, counters.early_duration), (1, 104));
    let empty = stats(&s, &mut radio, &mut control, id, false);
    assert_eq!((empty.sequence, empty.rx.total, empty.tx.total), (0, 0, 0));
    let (_, pause) = change(&s, &mut radio, &mut control, Command::Suspend(id));
    assert_eq!(
        pause.detail,
        Detail::Info {
            resume: false,
            flow: 0,
            wake: 0
        }
    );
    assert!(!engine(&s, |t| t.begin_period(id.raw())));
    let (_, resume) = change(&s, &mut radio, &mut control, Command::Resume(id));
    assert_eq!(
        resume.detail,
        Detail::Info {
            resume: true,
            flow: 0,
            wake: 1000
        }
    );
    let (_, end) = change(&s, &mut radio, &mut control, Command::Teardown(id));
    assert_eq!(
        end.detail,
        Detail::Teardown {
            flow: 0,
            broadcast: 255,
            all: false
        }
    );
    assert!(engine(&s, |t| t.session(id.raw()).is_none()));
    let (_, again) = change(&s, &mut radio, &mut control, config(None, None));
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.leave(KEY.destination, 3)).unwrap();
    assert!(engine(&s, |t| t
        .session(again.session.unwrap().raw())
        .is_none()));
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn mlo_addressing_and_peer_changes_with_early_events() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 5];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let link = associate(&s, &mut radio, &mut control, true);
    assert_eq!(link, Some(Link { index: 1, id: 7 }));
    s.with_device(|m, _| m.station.as_mut().unwrap().early_interface = true);
    let (token, initial) = change(&s, &mut radio, &mut control, config(None, link));
    let id = initial.session.unwrap();
    assert_eq!(initial.link, Some(7));
    assert_eq!(stats(&s, &mut radio, &mut control, id, false).link, Some(7));
    let (update, notice) = change(&s, &mut radio, &mut control, config(Some(id), link));
    let Detail::Agreement(a) = notice.detail else {
        panic!()
    };
    assert!(a.update());
    let c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(c.matches_twt(token, notice), Ok(false));
    assert_eq!(c.matches_twt(update, initial), Ok(false));
    assert_eq!(
        c.matches_twt(
            update,
            Notice {
                link: Some(1),
                ..notice
            }
        ),
        Ok(false)
    );
    engine(&s, |t| t.reject = Some((2, -110)));
    let (_, reject) = change(&s, &mut radio, &mut control, Command::Suspend(id));
    assert_eq!(
        (reject.detail, reject.reason, reject.status),
        (Detail::InfoFailed, 2, -110)
    );
    assert!(!engine(&s, |t| t.session(id.raw()).unwrap().suspended));
    s.with_device(|m, _| assert!(m.station.as_mut().unwrap().end_twt(id.raw(), 4)));
    let bytes = group::event(&s, &mut radio);
    let end = Event::parse(&bytes).unwrap().twt().unwrap().unwrap();
    assert_eq!((end.session, end.reason, end.link), (Some(id), 4, Some(7)));
    assert!(matches!(end.detail, Detail::Teardown { .. }));
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn retained_command_and_matching_require_same_boot_and_dma() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let mut wrong = Control::new(s.alloc(1024, 128), s.alloc(1024, 128));
    associate(&s, &mut radio, &mut control, false);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert!(matches!(
        c.begin_twt(config(None, None)),
        Err(Error::Invalid(Invalid::Busy))
    ));
    let mut cmd = c.begin_twt(Command::Range).unwrap();
    assert_eq!(
        s.run(c.finish_twt(&mut cmd, &mut [0; 4])),
        Err(Error::Invalid(Invalid::Command))
    );
    assert_eq!(
        s.run_within(us(5), c.finish_twt(&mut cmd, &mut [0; 20])),
        None
    );
    assert!(cmd.pending());
    let mut other = wrong.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(
        s.run(other.finish_twt(&mut cmd, &mut [0; 20])),
        Err(Error::Invalid(Invalid::State))
    );
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(
        s.run(c.finish_twt(&mut cmd, &mut [0; 20])),
        Ok(Reply::Limits(ALLOWED))
    );
    let (old, notice) = change(&s, &mut radio, &mut control, config(None, None));
    let mut pending = control
        .session(&mut radio, &s, 0, |_| panic!())
        .begin_twt(Command::Range)
        .unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
    control.reset_stopped(&radio).unwrap();
    radio.drain_stopped(|_, _| {}).unwrap();
    s.run(radio.reload(&s, &pci, &image())).unwrap();
    radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    assert!(engine(&s, |t| t.session(1).is_none()));
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(
        c.matches_twt(old, notice),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        s.run(c.finish_twt(&mut pending, &mut [0; 20])),
        Err(Error::Invalid(Invalid::State))
    );
    s.with_device(|m, _| m.station.as_mut().unwrap().twt = None);
    let mut unsupported = c.begin_twt(Command::Range).unwrap();
    assert!(matches!(
        s.run(c.finish_twt(&mut unsupported, &mut [0; 20])),
        Err(Error::Device(Fault::Command { status: -23, .. }))
    ));
    assert!(!unsupported.pending());
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(install, &async |s, radio, control| {
        let mut c = control.session(radio, s, 0, |_| panic!());
        c.up(true).await?;
        c.events(mask(), true).await?;
        c.join(join(false), &mut [0; 128]).await?;
        let mut work = [0; twt::STATS_BYTES];
        for query in [Command::Capabilities, Command::Range] {
            let mut cmd = c.begin_twt(query)?;
            c.finish_twt(&mut cmd, &mut work).await?;
        }
        let id = Id::new(1).unwrap();
        let dma = [s.alloc(256, 128)];
        s.with_device(|m, _| m.station.as_mut().unwrap().early_interface = true);
        for setter in [
            config(None, None),
            Command::Suspend(id),
            Command::Resume(id),
            Command::Teardown(id),
        ] {
            dma[0].sync_for_device(0, 256);
            radio.post(s, Buffer::Event, segment(&dma[0]), 0)?;
            let mut report = None;
            let mut receive = group::notify(&dma, report_for);
            let mut c = control.session(radio, s, 0, |e| report = receive(e));
            let mut cmd = c.begin_twt(setter)?;
            let Reply::Submitted(token) = c.finish_twt(&mut cmd, &mut []).await? else {
                return Err(Invalid::State.into());
            };
            let c = control.session(radio, s, 0, |_| panic!());
            assert!(c.matches_twt(token, report.unwrap())?);
        }
        Ok(())
    });
    println!("TWT {n} accesses");
    assert!(n > 0);
}

#[test]
fn one_short_posted_event_slot_blocks_setup_without_dma_publication() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    associate(&s, &mut radio, &mut control, false);
    let small = s.alloc(128, 128);
    let large = s.alloc(256, 128);
    for (index, dma) in [&large, &small].iter().enumerate() {
        dma.sync_for_device(0, dma.len());
        radio
            .post(&s, Buffer::Event, segment(dma), index as u64)
            .unwrap();
    }
    let n = s.with_device(|m, _| m.commands.len());
    let mut session = control.session(&mut radio, &s, 0, |_| panic!());
    assert!(matches!(
        session.begin_twt(config(None, None)),
        Err(Error::Invalid(Invalid::Dma))
    ));
    assert_eq!(s.with_device(|m, _| m.commands.len()), n);
    assert_eq!(radio.posted(Buffer::Event), 2);
    assert!(!control.pending());
    s.run(radio.stop(&s, &pci)).unwrap();
}
