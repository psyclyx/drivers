//! DMS, board data and bidirectional calibration files.
mod common;
use common::*;
use qcom_icnss::{
    Board, Boot, CalibrationRequest, Error, Fault, Invalid, Mac, Notice, Profile, State,
};
use qcom_icnss_model::{Fault as Inject, MODEM, ModelConfig, WLAN};
use qmi::wlfw::{self, Calibration, Indication, Request, id};
use qmi::{Message, code, dms};

#[test]
fn discover_and_transfer_mac_without_cross_talk() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    let mut attempts = 0;
    let server = s
        .run(c.discover_dms(&s, &mut async || {
            attempts += 1;
            (attempts == 4).then_some(MODEM)
        }))
        .unwrap();
    assert_eq!(attempts, 4);
    assert_eq!(
        s.run(c.provision(&mut m, &s, WLAN)),
        Err(Invalid::Peer.into())
    );
    m.inject(dms::GET_MAC_ADDRESS, Inject::OtherPeer);
    m.notify(Indication::Xo(42));
    m.inject(id::MAC_ADDR, Inject::Stale);
    assert_eq!(
        s.run(c.provision(&mut m, &s, server)),
        Ok(Mac::Provisioned([2, 0, 0, 0, 0, 7]))
    );
    assert_eq!(m.mac, c.mac());
    assert_eq!(c.notifications().xo, Some(42));
    let calls = m.sent();
    let (dms, query) = &calls[calls.len() - 2];
    assert_eq!(*dms, MODEM.address);
    assert_eq!(
        dms::Device::parse(Message::parse(query).unwrap()),
        Ok(dms::Device::Wlan)
    );
    assert_eq!(calls.last().unwrap().0, WLAN.address);
}
#[test]
fn dms_absence_and_malformed_responses_keep_address_unset() {
    for mac in [None, Some([0; 6]), Some([3; 6])] {
        let (s, mut m, mut p) = world_with(ModelConfig {
            mac,
            ..ModelConfig::default()
        });
        let mut work = Work::new();
        let mut c = work.controller(&config());
        s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
        let result = s.run(c.provision(&mut m, &s, MODEM));
        assert_eq!(
            result,
            if mac.is_none() {
                Ok(Mac::Unprovisioned)
            } else {
                Err(Fault::Address.into())
            }
        );
        assert_eq!(c.mac(), None);
        assert_eq!(m.mac, None);
        assert_eq!(
            s.run(c.program_mac(&mut m, &s, [0xff; 6])),
            Err(Invalid::Address.into())
        );
        s.run(c.program_mac(&mut m, &s, [2; 6])).unwrap();
        assert_eq!(c.mac(), Some([2; 6]));
    }
}
#[test]
fn dms_lookup_retries_and_rejection_are_bounded() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut cfg = config();
    cfg.retries.dms = 2;
    let mut c = work.controller(&cfg);
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    let mut attempts = 0;
    assert_eq!(
        s.run(c.discover_dms(&s, &mut async || {
            attempts += 1;
            None
        })),
        Err(Fault::Discovery.into())
    );
    assert_eq!(attempts, 3);
    m.inject(
        dms::GET_MAC_ADDRESS,
        Inject::Reject(code::INCOMPATIBLE_STATE),
    );
    assert_eq!(
        s.run(c.provision(&mut m, &s, MODEM)),
        Err(Fault::Rejected(dms::GET_MAC_ADDRESS, code::INCOMPATIBLE_STATE).into())
    );
    assert!(c.pending().is_none());
}

#[test]
fn mainline_board_file_and_xo_trim() {
    let (s, mut m, mut p) = world_with(ModelConfig {
        host_board: true,
        ..ModelConfig::default()
    });
    let mut work = Work::new();
    let mut cfg = config();
    cfg.profile = Profile::ATH10K;
    cfg.profile.registration.xo = Some(true);
    let mut c = work.controller(&cfg);
    s.run(c.start(&mut m, &s, WLAN, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(c.state(), State::Booting);
    assert!(!c.notifications().ready);
    s.run(c.wait_msa(&mut m, &s)).unwrap();
    let file = [0x64; wlfw::MAX_DATA * 2 + 3];
    s.run(c.board(
        &mut m,
        &s,
        Board {
            file: 0,
            kind: None,
            bytes: &file,
        },
    ))
    .unwrap();
    assert_eq!(m.board(), file);
    let mut files = m.sent().iter().filter_map(|(_, bytes)| {
        let msg = Message::parse(bytes).unwrap();
        if msg.header.id == id::BDF_DOWNLOAD {
            let Request::Board { fragment, .. } = Request::parse(msg).unwrap() else {
                panic!()
            };
            Some((fragment.segment, fragment.data.len(), fragment.last))
        } else {
            None
        }
    });
    assert_eq!(files.next(), Some((0, 6144, false)));
    assert_eq!(files.next(), Some((1, 6144, false)));
    assert_eq!(files.next(), Some((2, 3, true)));
    assert_eq!(files.next(), None);
    s.run(c.calibration(&mut m, &s, Calibration::default()))
        .unwrap();
    assert_eq!(m.report.unwrap().xo, Some(12));
    assert_eq!(
        s.run(c.wait_ready(&mut m, &s, &mut accept)),
        Ok(Boot::Ready)
    );
}
#[test]
fn malformed_message_quirk_applies_only_on_the_final_bdf() {
    for (profile, bytes, code, expected) in [
        (Profile::ATH10K, 30, code::MALFORMED_MSG, true),
        (Profile::ATH10K, 7000, code::MALFORMED_MSG, false),
        (Profile::ATH10K, 30, code::INTERNAL, false),
        (Profile::ICNSS, 30, code::MALFORMED_MSG, false),
    ] {
        let (s, mut m, _) = world_with(ModelConfig {
            host_board: true,
            ..ModelConfig::default()
        });
        let mut work = Work::new();
        let mut cfg = config();
        cfg.profile = profile;
        let mut c = work.controller(&cfg);
        s.run(c.start(&mut m, &s, WLAN, &mut accept)).unwrap();
        m.inject(
            id::BDF_DOWNLOAD,
            if expected {
                Inject::LastMalformed
            } else {
                Inject::Reject(code)
            },
        );
        let result = s.run(c.board(
            &mut m,
            &s,
            Board {
                file: 0,
                kind: None,
                bytes: &vec![0x5d; bytes],
            },
        ));
        if expected {
            result.unwrap();
        } else {
            assert_eq!(
                result,
                Err(Error::Device(Fault::Rejected(id::BDF_DOWNLOAD, code)))
            );
        }
    }
}
#[test]
fn transfer_calibration_in_order_amid_boot_events() {
    let (s, mut m, _) = world_with(ModelConfig {
        ready: false,
        ..ModelConfig::default()
    });
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(c.start(&mut m, &s, WLAN, &mut accept)).unwrap();
    m.notify(Indication::Download {
        file: 4,
        size: Some(7010),
        location: Some(2),
    });
    let input = vec![4; 7010];
    let updated = vec![5; 8123];
    m.update(2, &updated);
    m.notify(Indication::Ready);
    assert!(matches!(
        s.run(c.wait_ready(&mut m, &s, &mut accept)),
        Ok(Boot::Calibration(CalibrationRequest::Download {
            file: 4,
            ..
        }))
    ));
    assert_eq!(
        s.run(c.supply_calibration(&mut m, &s, 4, &input[..500])),
        Err(Invalid::File.into())
    );
    s.run(c.supply_calibration(&mut m, &s, 4, &input)).unwrap();
    assert_eq!(m.calibration(4), Some(input.as_slice()));
    assert!(matches!(
        s.run(c.wait_ready(&mut m, &s, &mut accept)),
        Ok(Boot::Calibration(CalibrationRequest::Update {
            file: 2,
            ..
        }))
    ));
    assert_eq!(
        s.run(c.fetch_calibration(&mut m, &s, 2, &mut [0; 16])),
        Err(Invalid::Space.into())
    );
    let mut out = vec![0x37; updated.len() + 1];
    let n = s.run(c.fetch_calibration(&mut m, &s, 2, &mut out)).unwrap();
    assert_eq!(out[n], 0x37);
    assert_eq!(&out[..n], updated);
    assert_eq!(
        s.run(c.wait_ready(&mut m, &s, &mut accept)),
        Ok(Boot::Ready)
    );
}
#[test]
fn received_segments_must_match_file_and_cursor() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    m.update(2, &[0xa3; 32]);
    assert_eq!(
        c.pump(&mut m, &s),
        Ok(Some(Notice::Updated(id::INITIATE_CAL_UPDATE)))
    );
    m.inject(id::CAL_UPDATE, Inject::BadSegment);
    let mut out = [0xcd; 32];
    assert_eq!(
        s.run(c.fetch_calibration(&mut m, &s, 2, &mut out)),
        Err(Fault::Fragment.into())
    );
    assert_eq!(out, [0xcd; 32]);
    assert!(c.next_calibration().is_some());
}
#[test]
fn request_burst_exhaustion_is_explicit() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    for index in 0..5 {
        m.notify(Indication::Download {
            file: index,
            size: None,
            location: None,
        });
        let reply = c.pump(&mut m, &s);
        if index < 4 {
            assert_eq!(reply, Ok(Some(Notice::Updated(id::INITIATE_CAL_DOWNLOAD))));
        } else {
            assert_eq!(reply, Err(Fault::Overflow.into()));
        }
    }
    assert_eq!(c.state(), State::Failed);
}
