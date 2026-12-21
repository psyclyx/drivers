//! PROXD over the control, event and DMA rings.
mod common;
#[path = "ftm/protocol.rs"]
mod protocol;
use brcmfmac::{
    Buffer, Completion, Control, Error, Fault, Flow, Invalid, Poll, Ring, Slot, Wake,
    wire::wl::{
        event::{Event, Kind, Mask},
        ftm::{Api, Config, Notice},
        scan::{Dwell, Join, Target},
    },
};
use brcmfmac_model::{AccessPoint, FineTiming, Station, TimingFormat};
use common::*;
use hw::{DmaBuffer, time::us};

const CONFIG: Config = Config {
    api: Api::V4,
    slot: 19,
    peer: KEY.destination,
    frames: 6,
};
fn install(s: &S) -> Control<D> {
    let ap = AccessPoint {
        peer: KEY.destination.0,
        ssid: b"timing".to_vec(),
        channel: 0xd024,
        rssi: -49,
        extra: vec![127, 9, 0, 0, 0, 0, 0, 0, 0, 0, 64],
    };
    let mut station = Station::new(KEY.source.0, vec![ap]);
    station.timing = Some(FineTiming::new(TimingFormat::V3, 24_326, 923));
    s.with_device(|m, _| m.station = Some(station));
    Control::new(s.alloc(1024, 128), s.alloc(1024, 128))
}

fn edit<T>(s: &S, f: impl FnOnce(&mut Station) -> T) -> T {
    s.with_device(|m, _| f(m.station.as_mut().unwrap()))
}

fn join() -> Join<'static> {
    Join {
        version: 3,
        ssid: b"timing",
        target: Target::Only(KEY.destination),
        mld: None,
        dwell: Dwell::FIRMWARE,
        channels: &[],
    }
}
fn mask() -> Mask {
    let mut mask = Mask::EMPTY;
    mask.set(Kind::PROXD, true).unwrap();
    mask
}

fn prepare(s: &S, radio: &mut Radio<'_>, ctrl: &mut Control<D>) -> [D; 2] {
    let mut c = ctrl.session(radio, s, 0, |_| panic!());
    s.run(c.events(mask(), true)).unwrap();
    s.run(c.up(true)).unwrap();
    s.run(c.join(join(), &mut [0; 128])).unwrap();
    let dma = [s.alloc(2048, 128), s.alloc(2048, 128)];
    for (i, d) in dma.iter().enumerate() {
        d.sync_for_device(0, 2048);
        radio.post(s, Buffer::Event, segment(d), i as u64).unwrap();
    }
    dma
}

fn take(dma: &[D], c: Completion, events: &mut Vec<Vec<u8>>) {
    if let Completion::Event {
        cookie,
        offset,
        length,
        status: 0,
        ..
    } = c
    {
        let d = &dma[cookie as usize];
        let mut bytes = vec![0; usize::from(length)];
        d.sync_for_cpu(usize::from(offset), bytes.len());
        d.read_bytes(usize::from(offset), &mut bytes);
        events.push(bytes);
    }
}

#[test]
fn version_query_is_read_only_and_rejects_mismatched_firmware() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _pci) = active(&mut flows, &mut slots);
    let mut ctrl = install(&s);
    let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
    edit(&s, |st| st.wlc_version[0] = 11);
    assert_eq!(s.run(c.ftm_api()), Err(Error::Invalid(Invalid::Command)));
    for (api, major) in [(Api::V3, 12), (Api::V3, 15), (Api::V4, 16), (Api::V4, 21)] {
        edit(&s, |st| {
            st.wlc_version[0] = major;
            st.timing.as_mut().unwrap().version = api as u16;
        });
        assert_eq!(s.run(c.ftm_api()), Ok(api));
        edit(&s, |st| st.timing.as_mut().unwrap().version = 0x501);
        assert!(matches!(
            s.run(c.ftm_api()),
            Err(Error::Device(Fault::Response { .. }))
        ));
    }
    edit(&s, |st| {
        let service = st.timing.take().unwrap();
        assert!(service.idle());
        assert_eq!(service.commands, []);
    });
    assert!(matches!(
        s.run(c.ftm_api()),
        Err(Error::Device(Fault::Command { status: -23, .. }))
    ));
}

#[test]
fn both_command_versions_and_three_layouts() {
    for (api, format, early) in [
        (Api::V3, TimingFormat::V1, true),
        (Api::V3, TimingFormat::V2, false),
        (Api::V4, TimingFormat::V2, true),
        (Api::V4, TimingFormat::V3, false),
    ] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let dma = prepare(&s, &mut radio, &mut ctrl);
        edit(&s, |st| {
            st.timing.as_mut().unwrap().format = format;
            st.early_interface = early;
        });
        let mut out = [0; 512];
        let mut events = Vec::new();
        let mut c = ctrl.session(&mut radio, &s, 0, |e| take(&dma, e, &mut events));
        let mut exchange = c.begin_ftm(Config { api, ..CONFIG }, out.len()).unwrap();
        s.run(c.start_ftm(&mut exchange, &mut out)).unwrap();
        assert!(!exchange.pending());
        assert_eq!(events.len(), if early { 2 } else { 0 });
        while events.len() < 2 {
            let Poll::Item(item) = radio.poll(&s, Ring::Control).unwrap() else {
                panic!()
            };
            take(&dma, item, &mut events);
        }
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        assert!(matches!(
            c.begin_ftm(CONFIG, 512),
            Err(Error::Invalid(Invalid::Busy))
        ));
        for bytes in &events {
            let notice = Notice::parse(Event::parse(bytes).unwrap())
                .unwrap()
                .unwrap();
            if let Some(b) = notice.burst {
                let details: Vec<_> = b.samples().collect();
                assert_eq!(details.len(), 1);
                assert_eq!(details[0].id, 1);
                assert_eq!(b.report.mean.unwrap().id, 0);
                assert_eq!(details[0].rtt.picoseconds(), 24_326);
                assert_eq!(details[0].rssi, -49);
                assert_eq!(
                    details[0].channel,
                    if format == TimingFormat::V1 {
                        None
                    } else {
                        Some(0xd024)
                    }
                );
            }
            assert!(
                !c.observe_ftm(
                    &mut exchange,
                    Notice {
                        id: 0x7c01,
                        ..notice
                    }
                )
                .unwrap()
            );
            assert!(c.observe_ftm(&mut exchange, notice).unwrap());
        }
        assert!(exchange.ended());
        let result = s
            .run(c.close_ftm(&mut exchange, &mut out))
            .unwrap()
            .unwrap();
        assert_eq!(result.millimetres(), Some(3605));
        assert_eq!(result.status.unwrap().code, 0);
        assert!(exchange.closed());
        edit(&s, |st| {
            let f = st.timing.as_ref().unwrap();
            assert!(f.idle());
            assert_eq!(f.commands, [2, 4, 18, 19, 3]);
        });
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}

#[test]
fn cancellation_at_each_stage_reconciles_the_firmware_lease() {
    for timeout in (0..=100).step_by(5) {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let _dma = prepare(&s, &mut radio, &mut ctrl);
        let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
        let mut job = c.begin_ftm(CONFIG, 512).unwrap();
        let mut buf = [0; 512];
        if let Some(result) = s.run_within(us(timeout), c.start_ftm(&mut job, &mut buf)) {
            result.unwrap();
        } else {
            assert!(job.pending());
        }
        assert_eq!(
            s.run(radio.allow_sleep(&s)),
            Err(Error::Invalid(Invalid::Busy))
        );
        let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
        if let Some(result) = s.run_within(us(5), c.close_ftm(&mut job, &mut buf)) {
            assert_eq!(result.unwrap(), None);
        } else {
            assert!(job.pending());
            assert_eq!(
                s.run(c.start_ftm(&mut job, &mut buf)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(s.run(c.close_ftm(&mut job, &mut buf)).unwrap(), None);
        }
        assert!(job.closed());
        edit(&s, |st| {
            let t = st.timing.as_ref().unwrap();
            assert!(t.idle());
            for op in [2, 3, 4, 8, 18, 19] {
                assert!(t.commands.iter().filter(|&&v| v == op).count() <= 1);
            }
        });
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}

#[test]
fn rejection_cannot_disable_another_session_or_lose_teardown() {
    for skip in 0..7 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let _dma = prepare(&s, &mut radio, &mut ctrl);
        edit(&s, |st| st.reject = Some((skip, -2)));
        let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
        let mut buf = [0; 512];
        let mut job = c.begin_ftm(CONFIG, 512).unwrap();
        let result = s
            .run(c.start_ftm(&mut job, &mut buf))
            .and_then(|()| s.run(c.close_ftm(&mut job, &mut buf)).map(|_| ()));
        assert!(
            matches!(
                result,
                Err(Error::Device(Fault::Command { status: -2, .. }))
            ),
            "{skip} {result:?}"
        );
        if !job.closed() {
            assert_eq!(s.run(c.close_ftm(&mut job, &mut buf)).unwrap(), None);
        }
        assert!(job.closed());
        assert!(edit(&s, |st| st.timing.as_ref().unwrap().idle()));
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}

#[test]
fn pending_query_is_bound_to_dma_and_firmware_boot() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut ctrl = install(&s);
    let _dma = prepare(&s, &mut radio, &mut ctrl);
    let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
    let mut job = c.begin_ftm(CONFIG, 512).unwrap();
    assert_eq!(
        s.run(c.start_ftm(&mut job, &mut [0; 128])),
        Err(Error::Invalid(Invalid::Command))
    );
    let mut buf = [0; 512];
    assert_eq!(s.run_within(us(5), c.start_ftm(&mut job, &mut buf)), None);
    let mut other = Control::new(s.alloc(512, 128), s.alloc(512, 128));
    let mut alt = other.session(&mut radio, &s, 0, |_| {});
    assert_eq!(
        s.run(alt.close_ftm(&mut job, &mut buf)),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(job.pending());
    s.run(radio.stop(&s, &pci)).unwrap();
    ctrl.reset_stopped(&radio).unwrap();
    radio.drain_stopped(|_, _| {}).unwrap();
    s.run(radio.reload(&s, &pci, &image())).unwrap();
    radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    let _replacement = prepare(&s, &mut radio, &mut ctrl);
    let mut c = ctrl.session(&mut radio, &s, 0, |_| {});
    let mut next = c.begin_ftm(CONFIG, 512).unwrap();
    assert_eq!(
        s.run(c.start_ftm(&mut job, &mut buf)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(s.run(c.close_ftm(&mut next, &mut buf)).unwrap(), None);
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn peer_validation_blocks_unadvertised_or_changed_associations() {
    for mode in 0..5 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let _dma = prepare(&s, &mut radio, &mut ctrl);
        edit(&s, |st| {
            let ap = st.joined.as_mut().unwrap();
            match mode {
                0 => ap.extra.clear(),
                1 => ap.extra[10] = 0,
                2 => ap.extra.truncate(10),
                3 => ap.extra.extend(ap.extra.clone()),
                _ => ap.peer[5] ^= 1,
            }
        });
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        let mut job = c.begin_ftm(CONFIG, 512).unwrap();
        assert!(s.run(c.start_ftm(&mut job, &mut [0; 512])).is_err());
        assert!(job.closed());
        assert!(edit(&s, |st| st
            .timing
            .as_ref()
            .unwrap()
            .commands
            .is_empty()));
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}

#[test]
fn a_failed_burst_has_no_distance_and_roaming_discards_results() {
    for roam in [false, true] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let dma = prepare(&s, &mut radio, &mut ctrl);
        edit(&s, |st| {
            st.early_interface = true;
            if !roam {
                st.timing.as_mut().unwrap().status = -1026;
            }
        });
        let mut events = Vec::new();
        let mut c = ctrl.session(&mut radio, &s, 0, |e| take(&dma, e, &mut events));
        let mut job = c.begin_ftm(CONFIG, 512).unwrap();
        let mut buf = [0; 512];
        s.run(c.start_ftm(&mut job, &mut buf)).unwrap();
        assert_eq!(events.len(), if roam { 2 } else { 1 });
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        for data in events {
            let notice = Notice::parse(Event::parse(&data).unwrap())
                .unwrap()
                .unwrap();
            assert!(c.observe_ftm(&mut job, notice).unwrap());
        }
        if roam {
            edit(&s, |st| st.joined.as_mut().unwrap().peer[4] ^= 1);
            assert_eq!(
                s.run(c.close_ftm(&mut job, &mut buf)),
                Err(Error::Invalid(Invalid::State))
            );
        } else {
            let out = s.run(c.close_ftm(&mut job, &mut buf)).unwrap().unwrap();
            assert_eq!(out.status.unwrap().code, -1026);
            assert_eq!(out.millimetres(), None);
        }
        assert!(job.closed());
        assert!(edit(&s, |st| st.timing.as_ref().unwrap().idle()));
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}

#[test]
fn both_notifications_require_capacity_before_publication() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut ctrl = install(&s);
    let dma = [s.alloc(2048, 128), s.alloc(256, 128)];
    for (i, d) in dma.iter().enumerate() {
        d.sync_for_device(0, d.len());
        radio.post(&s, Buffer::Event, segment(d), i as u64).unwrap();
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        let expected = if i == 0 { Invalid::Busy } else { Invalid::Dma };
        assert!(matches!(c.begin_ftm(CONFIG,512), Err(Error::Invalid(v)) if v==expected));
        assert!(
            c.begin_ftm(
                Config {
                    frames: 32,
                    ..CONFIG
                },
                512
            )
            .is_err()
        );
    }
    assert!(!ctrl.pending());
    assert!(edit(&s, |st| st
        .timing
        .as_ref()
        .unwrap()
        .commands
        .is_empty()));
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn removal_during_association_start_and_stop() {
    let accesses = control::sweep(install, &async |s, radio, ctrl| {
        let mut c = ctrl.session(radio, s, 0, |_| {});
        assert_eq!(c.ftm_api().await?, Api::V4);
        c.up(true).await?;
        c.events(mask(), true).await?;
        c.join(join(), &mut [0; 128]).await?;
        let dma = [s.alloc(1024, 128), s.alloc(1024, 128)];
        for (i, d) in dma.iter().enumerate() {
            d.sync_for_device(0, 1024);
            radio.post(s, Buffer::Event, segment(d), i as u64)?;
        }
        edit(s, |st| st.early_interface = true);
        let mut buf = [0; 512];
        let mut events = Vec::new();
        let mut c = ctrl.session(radio, s, 0, |e| take(&dma, e, &mut events));
        let mut job = c.begin_ftm(CONFIG, buf.len())?;
        c.start_ftm(&mut job, &mut buf).await?;
        let mut c = ctrl.session(radio, s, 0, |_| {});
        for data in &events {
            let n = Notice::parse(Event::parse(data)?)?.ok_or(Invalid::Event)?;
            c.observe_ftm(&mut job, n)?;
        }
        let outcome = c.close_ftm(&mut job, &mut buf).await?;
        assert_eq!(
            outcome.and_then(brcmfmac::device::station::ftm::Outcome::millimetres),
            Some(3605)
        );
        Ok(())
    });
    println!("{accesses} accesses");
    assert!(accesses > 10);
}

#[test]
fn reconnect_to_same_peer_cancels_a_terminal_result() {
    for during in [false, true] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, pci) = active(&mut flows, &mut slots);
        let mut ctrl = install(&s);
        let dma = prepare(&s, &mut radio, &mut ctrl);
        edit(&s, |st| st.early_interface = true);
        let mut events = Vec::new();
        let mut c = ctrl.session(&mut radio, &s, 0, |e| take(&dma, e, &mut events));
        let mut job = c.begin_ftm(CONFIG, 512).unwrap();
        let mut buf = [0; 512];
        s.run(c.start_ftm(&mut job, &mut buf)).unwrap();
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        for data in events {
            let notice = Notice::parse(Event::parse(&data).unwrap())
                .unwrap()
                .unwrap();
            assert!(c.observe_ftm(&mut job, notice).unwrap());
        }
        assert!(job.ended());
        if during {
            assert_eq!(s.run_within(us(5), c.close_ftm(&mut job, &mut buf)), None);
            assert!(job.pending());
        }
        let same_peer = edit(&s, |st| st.joined.take().unwrap());
        job.cancel();
        edit(&s, |st| st.joined = Some(same_peer));
        assert!(!job.ended());
        assert_eq!(s.run(c.close_ftm(&mut job, &mut buf)).unwrap(), None);
        assert!(job.closed());
        assert!(edit(&s, |st| st.timing.as_ref().unwrap().idle()));
        s.run(radio.stop(&s, &pci)).unwrap();
    }
}
