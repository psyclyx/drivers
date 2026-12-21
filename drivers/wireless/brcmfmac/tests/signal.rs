//! Firmware service intervals and per-station RSSI thresholds over PCIe.
mod common;
#[path = "common/group.rs"]
mod group;

use brcmfmac::{
    Buffer, Control, Error, Fault, Flow, Invalid, Poll, Ring, Slot,
    device::station::Lpas,
    wire::wl::{
        code,
        event::{Event, Kind, Mask},
        interface::{Create, Role},
        scan::{Dwell, Join, Target},
        signal::{Interval, Listen, Timing, Wake, Window},
    },
};
use brcmfmac_model::{AccessPoint, BrcmfmacModel, Fault as Inject, Signal, Station};
use common::*;
use eth::MacAddr;
use hw::{DmaBuffer, time::us};
use proptest::prelude::*;

const LIMITS: Window = Window {
    low: -75,
    high: -35,
};
const SECOND: MacAddr = MacAddr([2, 0, 1, 2, 3, 4]);
const TIMING: Timing = Timing {
    period: 100,
    dtim: 2,
};

fn install(s: &S) -> Control<D> {
    let aps = [KEY.destination, SECOND].map(|peer| AccessPoint {
        peer: peer.0,
        ssid: b"service".to_vec(),
        channel: 0xd024,
        rssi: -50,
        extra: vec![],
    });
    s.with_device(|m, _| m.station = Some(Station::new(KEY.source.0, aps.into())));
    Control::new(s.alloc(512, 128), s.alloc(512, 128))
}
fn station<T>(s: &S, f: impl FnOnce(&mut Station) -> T) -> T {
    s.with_device(|m, _| f(m.station.as_mut().unwrap()))
}
fn profile() -> Listen {
    TIMING
        .sleep(
            Interval::Requested {
                dtims: 8,
                listen: 9,
            },
            999,
            800,
            Wake::EveryBeacon,
        )
        .unwrap()
}
fn join(peer: MacAddr) -> Join<'static> {
    Join {
        version: 3,
        ssid: b"service",
        target: Target::Only(peer),
        mld: None,
        dwell: Dwell::FIRMWARE,
        channels: &[],
    }
}
fn mask() -> Mask {
    let mut mask = Mask::EMPTY;
    mask.set(Kind::RSSI_LQM, true).unwrap();
    mask
}

proptest! {
    #[test]
    fn spacing_uses_whole_dtims(period: u16, dtim:u8, dtims:u32, listen:u16, maximum:u32, extend:u32) {
        let timing= Timing{period,dtim};
        let schedule = timing.sleep(Interval::Requested{dtims,listen},maximum,extend,Wake::Concurrent);
        let unit = u64::from(period)*u64::from(dtim);
        if unit==0 || dtims==0 || listen==0 || maximum==0 || extend==0 {
            prop_assert!(schedule.is_err());
        }else{
            let schedule=schedule.unwrap();
            let count=u64::from(schedule.dtims());
            prop_assert!((1..=u64::from(dtims)).contains(&count));
            prop_assert!(count==1 || (count*unit<=u64::from(maximum)&&count*u64::from(dtim)<=u64::from(listen)));
            prop_assert!(count==u64::from(dtims) || (count+1)*unit>u64::from(maximum) || (count+1)*u64::from(dtim)>u64::from(listen));
            prop_assert_eq!(schedule.extended(),count*unit>=u64::from(extend));
            prop_assert_eq!(schedule.every_beacon(),Some(false));
        }
    }

    #[test]
    fn upper_threshold_precedes_lower_on_wire(low:i8, high:i8){
        let bytes = Window{low,high}.encode();
        prop_assert_eq!(bytes.is_ok(),low<high);
        if let Ok(bytes) = bytes {
            prop_assert_eq!(bytes,[1,0,high.cast_unsigned(),low.cast_unsigned()]);
        }
    }
}

#[test]
fn listen_limits_and_wake_roles() {
    for (w, flag) in [
        (Wake::Concurrent, Some(false)),
        (Wake::EveryBeacon, Some(true)),
        (Wake::Firmware, None),
    ] {
        let l = Listen::awake(w);
        assert_eq!(
            (l.dtims(), l.every_beacon(), l.extended()),
            (0, flag, false)
        );
        let long = TIMING.sleep(Interval::Longest, 799, 600, w).unwrap();
        assert_eq!(
            (long.dtims(), long.extended(), long.every_beacon()),
            (3, true, flag.map(|_| false))
        );
    }
    let requested = Interval::Requested {
        dtims: u32::MAX,
        listen: 1,
    };
    let short = TIMING.sleep(requested, 1, 201, Wake::EveryBeacon).unwrap();
    assert_eq!((short.dtims(), short.extended()), (1, false));
    assert_eq!(
        TIMING.sleep(requested, 1, 0, Wake::Firmware),
        Err(Invalid::Command.into())
    );
    assert!(TIMING.sleep(requested, 0, 1, Wake::Firmware).is_err());
    assert!(
        Timing {
            period: 0,
            ..TIMING
        }
        .sleep(requested, 300, 100, Wake::Firmware)
        .is_err()
    );
    assert!(
        Timing { dtim: 0, ..TIMING }
            .sleep(requested, 300, 100, Wake::Firmware)
            .is_err()
    );
    assert!(
        TIMING
            .sleep(
                Interval::Requested {
                    dtims: 0,
                    listen: 1
                },
                1,
                1,
                Wake::Firmware
            )
            .is_err()
    );
    assert!(
        TIMING
            .sleep(
                Interval::Requested {
                    dtims: 1,
                    listen: 0
                },
                1,
                1,
                Wake::Firmware
            )
            .is_err()
    );
    let longest = Timing { period: 1, dtim: 1 }
        .sleep(Interval::Longest, u32::MAX, u32::MAX, Wake::Firmware)
        .unwrap();
    assert_eq!((longest.dtims(), longest.extended()), (u32::MAX, true));
}

#[test]
fn d3_retains_monitor_and_defers_rssi_dma_until_resume() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 5];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let events = [s.alloc(128, 128)];
    events[0].sync_for_device(0, 128);
    radio
        .post(&s, Buffer::Event, segment(&events[0]), 0)
        .unwrap();
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.up(true)).unwrap();
    assert!(matches!(
        s.run(c.beacon_timing()),
        Err(Error::Device(Fault::Command {
            code: code::GET_BEACON,
            status: -17
        }))
    ));
    s.run(c.events(mask(), true)).unwrap();
    s.run(c.join(join(KEY.destination), &mut [0; 128])).unwrap();
    let timing = s.run(c.beacon_timing()).unwrap();
    assert_eq!(timing, TIMING);
    assert_eq!(timing, Timing::from(s.run(c.bss(&mut [0; 256])).unwrap()));
    s.run(c.rssi_monitor(Some(LIMITS))).unwrap();
    assert_eq!(s.run(c.listen(profile())), Ok(Lpas::Applied));
    assert_eq!(
        station(&s, |v| v.signal(0)),
        Some(Signal {
            dtims: 4,
            lpas: true,
            delay: true,
            every: false,
            window: Some([-75, -35])
        })
    );
    s.run(radio.suspend(&s, |_| {})).unwrap();
    s.with_device(|m, cx| {
        let v = m.station.as_mut().unwrap();
        assert!(!v.sample_rssi(0, -75));
        assert!(v.sample_rssi(0, -80));
        assert!(!v.sample_rssi(0, -84));
        m.work(cx);
    });
    assert_eq!(radio.posted(Buffer::Event), 1);
    s.run(radio.resume(&s)).unwrap();
    s.with_device(BrcmfmacModel::work);
    let Poll::Item(item) = radio.poll(&s, Ring::Control).unwrap() else {
        panic!()
    };
    let mut consume = group::notify(&events, |event| Ok(Some((event.peer, event.rssi()?))));
    assert_eq!(consume(item), Some((KEY.destination, -80)));
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.listen(Listen::awake(Wake::EveryBeacon))).unwrap();
    assert_eq!(s.run(c.rssi()), Ok(-84));
    s.run(c.rssi_monitor(None)).unwrap();
    assert_eq!(
        station(&s, |v| v.signal(0)),
        Some(Signal {
            every: true,
            ..Signal::default()
        })
    );
    assert!(!station(&s, |v| v.sample_rssi(0, -22)));
    s.run(c.leave(KEY.destination, 3)).unwrap();
    assert_eq!(station(&s, |v| v.signal(0)), None);
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn concurrent_stations_keep_distinct_associations_settings_and_armed_windows() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 6];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let events = [s.alloc(256, 128), s.alloc(256, 128)];
    for (i, dma) in events.iter().enumerate() {
        dma.sync_for_device(0, dma.len());
        radio
            .post(&s, Buffer::Event, segment(dma), i as u64)
            .unwrap();
    }
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.up(true)).unwrap();
    let mut subscriptions = mask();
    subscriptions.set(Kind::IF, true).unwrap();
    s.run(c.events(subscriptions, true)).unwrap();
    s.run(c.join(join(KEY.destination), &mut [0; 128])).unwrap();
    s.run(c.listen(Listen::awake(Wake::EveryBeacon))).unwrap();
    s.run(c.rssi_monitor(Some(LIMITS))).unwrap();
    let created = s
        .run(c.create_interface(Create {
            version: 3,
            role: Role::Station,
            address: None,
        }))
        .unwrap();
    let id = created.interface.unwrap();
    let Poll::Item(add) = radio.poll(&s, Ring::Control).unwrap() else {
        panic!()
    };
    let notice = group::notify(&events, |e| e.interface_change().map(Some))(add).unwrap();
    assert_eq!((notice.interface, notice.bss), (id, created.bss));
    let mut c = control
        .session(&mut radio, &s, id, |_| panic!())
        .with_bss(created.bss.into());
    s.run(c.join(join(SECOND), &mut [0; 128])).unwrap();
    s.run(c.listen(Listen::awake(Wake::Concurrent))).unwrap();
    s.run(c.rssi_monitor(Some(Window {
        low: -60,
        high: -40,
    })))
    .unwrap();
    station(&s, |v| {
        assert!(v.signal(0).unwrap().every);
        assert!(!v.signal(id).unwrap().every);
        assert!(!v.sample_rssi(0, -38));
        assert!(v.sample_rssi(id, -38));
    });
    s.with_device(BrcmfmacModel::work);
    let Poll::Item(item) = radio.poll(&s, Ring::Control).unwrap() else {
        panic!()
    };
    let mut report = group::notify(&events, |e| {
        Ok(Some((e.interface, e.bss, e.peer, e.rssi()?)))
    });
    assert_eq!(report(item), Some((id, created.bss, SECOND, -38)));
    let mut c = control
        .session(&mut radio, &s, id, |_| panic!())
        .with_bss(created.bss.into());
    s.run(c.rssi_monitor(None)).unwrap();
    s.run(c.leave(SECOND, 3)).unwrap();
    s.run(c.remove_interface()).unwrap();
    let notification = group::event(&s, &mut radio);
    let removed = Event::parse(&notification)
        .unwrap()
        .interface_change()
        .unwrap();
    assert_eq!((removed.interface, removed.operation), (id, 2));
    assert_eq!(station(&s, |v| v.signal(id)), None);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(s.run(c.rssi()), Ok(-38));
    s.run(c.rssi_monitor(None)).unwrap();
    s.run(c.leave(KEY.destination, 3)).unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn unsupported_lpas_is_optional_other_failures_stop_and_permit_reapplication() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    for i in 0..4 {
        station(&s, |v| v.reject = Some((i, -16)));
        assert_eq!(
            s.run(c.listen(profile())),
            Err(Fault::Command {
                code: code::SET_VAR,
                status: -16
            }
            .into())
        );
        let current = station(&s, |v| v.signal(0)).unwrap_or_default();
        assert_eq!(
            (current.dtims, current.lpas, current.delay),
            (if i == 0 { 0 } else { 4 }, i >= 2, i >= 3)
        );
        s.run(c.listen(Listen::awake(Wake::EveryBeacon))).unwrap();
    }
    station(&s, |v| v.reject = Some((1, -23)));
    assert_eq!(s.run(c.listen(profile())), Ok(Lpas::Unsupported));
    assert_eq!(
        station(&s, |v| v.signal(0)),
        Some(Signal {
            dtims: 4,
            delay: true,
            ..Signal::default()
        })
    );
    s.with_device(|m, _| m.inject(Inject::Pause));
    assert!(
        s.run_within(us(1), c.listen(Listen::awake(Wake::Firmware)))
            .is_none()
    );
    assert!(control.pending());
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.finish(&mut [])).unwrap();
    s.run(c.listen(Listen::awake(Wake::Firmware))).unwrap();
    assert_eq!(station(&s, |v| v.signal(0)), Some(Signal::default()));
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn rejects_short_records_and_incomplete_event_posts() {
    let event = Event {
        flags: 0,
        kind: Kind::RSSI_LQM,
        status: 0,
        reason: 0,
        auth: 0,
        peer: KEY.destination,
        name: b"net",
        interface: 0,
        bss: 0,
        data: &[1, 0xc0, 9, 10],
    };
    assert_eq!(event.rssi(), Ok(-64));
    for data in [
        b"".as_slice(),
        &[1, 200, 0],
        &[2, 200, 0, 0],
        &[1, 200, 0, 0, 1],
    ] {
        assert_eq!(Event { data, ..event }.rssi(), Err(Invalid::Event.into()));
    }
    assert!(
        Event {
            kind: Kind::IF,
            ..event
        }
        .rssi()
        .is_err()
    );
    assert!(Event { status: 1, ..event }.rssi().is_err());
    assert!(
        Event {
            peer: MacAddr([0; 6]),
            ..event
        }
        .rssi()
        .is_err()
    );
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = install(&s);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(
        s.run(c.rssi_monitor(Some(LIMITS))),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        s.run(c.rssi_monitor(Some(Window { low: 2, high: -1 }))),
        Err(Invalid::Command.into())
    );
    let dma = s.alloc(64, 128);
    dma.sync_for_device(0, dma.len());
    radio.post(&s, Buffer::Event, segment(&dma), 0).unwrap();
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(
        s.run(c.rssi_monitor(Some(LIMITS))),
        Err(Invalid::Dma.into())
    );
    assert!(!control.pending());
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(install, &async |s, radio, control| {
        let dma = [s.alloc(128, 128)];
        dma[0].sync_for_device(0, dma[0].len());
        radio.post(s, Buffer::Event, segment(&dma[0]), 0)?;
        let mut c = control.session(radio, s, 0, |_| panic!());
        c.up(true).await?;
        c.events(mask(), true).await?;
        c.join(join(KEY.destination), &mut [0; 128]).await?;
        let timing = c.beacon_timing().await?;
        c.listen(timing.sleep(Interval::Longest, 600, 600, Wake::EveryBeacon)?)
            .await?;
        c.rssi_monitor(Some(LIMITS)).await?;
        s.with_device(|m, cx| {
            assert!(m.station.as_mut().unwrap().sample_rssi(0, -96));
            m.work(cx);
        });
        let Poll::Item(item) = radio.poll(s, Ring::Control)? else {
            panic!()
        };
        assert_eq!(group::notify(&dma, |e| e.rssi().map(Some))(item), Some(-96));
        let mut c = control.session(radio, s, 0, |_| panic!());
        c.rssi_monitor(None).await?;
        c.listen(Listen::awake(Wake::EveryBeacon)).await?;
        Ok(())
    });
    println!("Signal {n} accesses");
    assert!(n > 0);
}
