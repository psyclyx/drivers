//! Scenarios against the CDC-NCM function in `halos-usb-model`: bind and
//! negotiation (defaults, NTB32, odd device parameters, missing pieces),
//! link notifications, tx/rx round trips, aggregation, malformed NTBs,
//! stalls, disconnect.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use usb::host::{HostController, TransferError};
use usb::wire::ch9::Speed;
use usb_model::ncm::{Corrupt, EP_IN, NcmFault, NcmModelConfig, Params};
use usb_ncm::quirks::CDC_NCM_ZLP_INFO;
use usb_ncm::wire::cdc::{ncap, request};
use usb_ncm::{After, Bind, Error, ErrorExt, Fault, LinkEvent, NcmFlags, NtbFormat, Wait};

#[test]
fn binds_with_linux_defaults() {
    let n = net();
    let ncm = &n.ncm;
    assert_eq!((ncm.control, ncm.data, ncm.data_alt), (0, 1, 1));
    assert_eq!(ncm.mac, [0x02, 0x00, 0x5e, 0x10, 0x17, 0x01]);
    assert_eq!(ncm.format, NtbFormat::Ntb16);
    // rx: min(16384, 32768) told to the device; tx: 16384 plus the pad byte.
    assert_eq!(ncm.rx_max, 16384);
    assert_eq!(ncm.tx_max, 16385);
    assert_eq!(ncm.min_tx_pkt, 16385 - 3 * 512);
    assert_eq!(ncm.tx_max_datagrams, 40);
    assert_eq!(ncm.max_ndp_size, 8 + 41 * 4);
    assert_eq!(ncm.alignment.modulus, 4);
    assert_eq!(ncm.alignment.remainder, 2);
    assert_eq!(ncm.max_datagram_size, 1514);
    assert_eq!(ncm.mtu, 1500);
    assert!(ncm.filtering_supported);
    // Linux's order on the wire.
    n.model(|m| {
        assert_eq!(m.set_interfaces, [(1, 1), (1, 0), (1, 1)]);
        let reqs: Vec<(u8, u16)> = m.requests.iter().map(|r| (r.0, r.1)).collect();
        assert_eq!(
            reqs,
            [
                (request::GET_NTB_PARAMETERS, 0),
                (request::SET_CRC_MODE, 0),
                (request::SET_NTB_FORMAT, 0),
                (request::SET_NTB_INPUT_SIZE, 0),
                (request::GET_MAX_DATAGRAM_SIZE, 0),
            ]
        );
        assert_eq!(
            m.requests_of(request::SET_NTB_INPUT_SIZE)[0].1,
            16384u32.to_le_bytes()
        );
        assert_eq!(m.in_size, 16384);
        assert_eq!(m.format, NtbFormat::Ntb16);
    });
}

#[test]
fn ntb32_when_preferred_and_round_trip() {
    let mut n = net_with(NcmModelConfig::default(), Speed::High, |c| {
        c.flags = NcmFlags::PREFER_NTB32;
    });
    assert_eq!(n.ncm.format, NtbFormat::Ntb32);
    assert_eq!(n.ncm.max_ndp_size, 16 + 41 * 8);
    n.model(|m| {
        assert_eq!(m.requests_of(request::SET_NTB_FORMAT)[0].0, 1);
        assert_eq!(m.format, NtbFormat::Ntb32);
        m.loopback = true;
    });
    let frames: Vec<_> = (0..12).map(|i| frame(60 + i * 97, i as u8)).collect();
    n.send(&frames);
    n.model(|m| {
        assert_eq!(m.received, frames);
        assert!(m.out_errors.is_empty(), "{:?}", m.out_errors);
    });
    assert_eq!(n.recv_all(), frames);
}

#[test]
fn ntb16_only_device_gets_no_format_request() {
    let mut mc = NcmModelConfig::default();
    mc.params.formats = 1;
    let n = net_with(mc, Speed::High, |c| c.flags = NcmFlags::PREFER_NTB32);
    assert_eq!(n.ncm.format, NtbFormat::Ntb16);
    n.model(|m| assert_eq!(m.requests_of(request::SET_NTB_FORMAT).len(), 0));
}

#[test]
fn odd_device_parameters() {
    let mc = NcmModelConfig {
        params: Params {
            formats: 1,
            in_max: 1000, // below the spec's 2048
            in_divisor: 4,
            in_remainder: 0,
            in_alignment: 4,
            out_max: 2048,
            out_divisor: 32,
            out_remainder: 6,
            out_alignment: 6, // not a power of two
            out_max_datagrams: 8,
        },
        capabilities: ncap::MAX_DATAGRAM_SIZE,
        max_segment_size: 9000,
        ..NcmModelConfig::default()
    };
    let mut n = net_with(mc, Speed::High, |_| {});
    let ncm = n.ncm;
    // SET_NTB_INPUT_SIZE(2048) is refused (above dwNtbInMaxSize): rx_max
    // keeps the device's value, as Linux does.
    assert_eq!(ncm.rx_max, 1000);
    // tx: dwNtbOutMaxSize exactly, so no pad byte.
    assert_eq!(ncm.tx_max, 2048);
    assert_eq!(ncm.tx_max_datagrams, 8);
    assert_eq!(ncm.alignment.ndp_modulus, 4);
    assert_eq!(ncm.alignment.modulus, 32);
    assert_eq!(ncm.alignment.remainder, (6u16.wrapping_sub(14)) & 31);
    // wMaxSegmentSize 9000 clamps to 8192, which the device accepts.
    assert_eq!(ncm.max_datagram_size, 8192);
    assert_eq!(ncm.max_mtu, 9000 - 14);
    assert!(!ncm.filtering_supported);
    n.model(|m| {
        assert_eq!(m.requests_of(request::SET_CRC_MODE).len(), 0);
        assert_eq!(m.requests_of(request::SET_NTB_FORMAT).len(), 0);
        assert_eq!(m.max_datagram_size, 8192);
        m.loopback = true;
    });
    // Twenty small frames: eight per NTB, each payload where the device's
    // divisor and remainder put it.
    let frames: Vec<_> = (0..20).map(|i| frame(64 + i, i as u8)).collect();
    let ntbs = n.send(&frames);
    assert_eq!(ntbs.len(), 3);
    n.model(|m| {
        assert_eq!(m.received, frames);
        assert!(m.out_errors.is_empty(), "{:?}", m.out_errors);
        let counts: Vec<usize> = m.out_ntbs.iter().map(|x| x.1).collect();
        assert_eq!(counts, [8, 8, 4]);
    });
    // The device builds NTBs of at most 1000 bytes; all come back.
    assert_eq!(n.recv_all(), frames);
    // The packet filter is not sent without ETH_FILTER.
    let sim = n.w.sim.clone();
    let sent = sim
        .run(
            n.ncm
                .set_packet_filter(&mut n.w.host, &sim, &n.cfg, &n.dev, 0x0c),
        )
        .unwrap();
    assert!(!sent);
}

#[test]
fn link_notifications() {
    let mut n = net();
    // Selecting the data altsetting reports the speed, then the link.
    let ev = n.notifications();
    assert_eq!(
        ev,
        [
            LinkEvent::Speed {
                rx: 1_000_000_000,
                tx: 1_000_000_000
            },
            LinkEvent::Carrier(true)
        ]
    );
    assert!(n.link.carrier());
    // A repeated state is absorbed; a change is not.
    n.model(|m| {
        m.set_link(true);
        m.set_link(false);
        m.speed_change(100_000_000, 50_000_000);
    });
    assert_eq!(
        n.notifications(),
        [
            LinkEvent::Carrier(false),
            LinkEvent::Speed {
                rx: 100_000_000,
                tx: 50_000_000
            }
        ]
    );
    assert_eq!(n.link.tx_speed(), 50_000_000);
}

#[test]
fn speed_change_split_over_two_packets() {
    let mc = NcmModelConfig {
        notify_maxp: 8,
        ..NcmModelConfig::default()
    };
    let mut n = net_with(mc, Speed::Full, |_| {});
    let ev = n.notifications();
    assert_eq!(
        ev,
        [
            LinkEvent::Speed {
                rx: 1_000_000_000,
                tx: 1_000_000_000
            },
            LinkEvent::Carrier(true)
        ]
    );
}

#[test]
fn aggregation_by_count_and_size() {
    let mut n = net();
    n.model(|m| m.loopback = true);
    // 50 small frames: 40 per NTB.
    let small: Vec<_> = (0u8..50).map(|i| frame(60, i)).collect();
    let ntbs = n.send(&small);
    assert_eq!(
        ntbs.iter().map(|t| t.datagrams).collect::<Vec<_>>(),
        [40, 10]
    );
    assert_eq!(n.tx.stats().reason_max_datagram, 1);
    // Full-size frames: ten per 16 KiB NTB, which is padded to tx_max.
    let big: Vec<_> = (0u8..25).map(|i| frame(1514, i)).collect();
    let ntbs = n.send(&big);
    assert_eq!(
        ntbs.iter().map(|t| t.datagrams).collect::<Vec<_>>(),
        [10, 10, 5]
    );
    assert_eq!(ntbs[0].segment.len, n.ncm.tx_max);
    assert!(n.tx.stats().reason_ntb_full >= 2);
    let mut all = small.clone();
    all.extend(big.iter().cloned());
    n.model(|m| {
        assert_eq!(m.received, all);
        assert!(m.out_errors.is_empty(), "{:?}", m.out_errors);
    });
    assert_eq!(n.recv_all(), all);
    // Sequence numbers run on both sides.
    assert_eq!(n.rx.stats().sequence_glitches, 0);
}

#[test]
fn ndp_to_end_round_trip() {
    let mut n = net_with(NcmModelConfig::default(), Speed::Super, |c| {
        c.flags = NcmFlags::NDP_TO_END;
    });
    n.model(|m| m.loopback = true);
    let frames: Vec<_> = (0..30).map(|i| frame(100 + 40 * i, i as u8)).collect();
    n.send(&frames);
    n.model(|m| {
        assert_eq!(m.received, frames);
        assert!(m.out_errors.is_empty(), "{:?}", m.out_errors);
    });
    assert_eq!(n.recv_all(), frames);
}

/// `FLAG_SEND_ZLP`: an NTB that ends exactly on a packet boundary (only
/// possible at `tx_max == dwNtbOutMaxSize`, which is not padded) goes out
/// as one transfer with `URB_ZERO_PACKET`; the function sees the NTB and
/// then a zero-length packet, and the host reports one completion.
#[test]
fn send_zlp_uses_zero_packet_flag() {
    let mc = NcmModelConfig {
        params: Params {
            out_max: 16384,
            ..Params::default()
        },
        ..NcmModelConfig::default()
    };
    let mut n = net_with(mc, Speed::High, |c| c.info = CDC_NCM_ZLP_INFO);
    assert!(n.ncm.params.zero_packet);
    assert_eq!(n.ncm.tx_max, 16384);
    n.model(|m| m.loopback = true);
    // Fill with full frames, then find the last frame size that ends the
    // NTB exactly at tx_max.
    let i = n.next_buf;
    let mut frames = Vec::new();
    while n.ncm.tx_max - n.tx.len() > 1500 {
        let room = n.ncm.tx_max - n.tx.len();
        let f = frame(
            if room > 1514 + 1600 { 1514 } else { 200 },
            frames.len() as u8,
        );
        assert!(matches!(
            n.tx.push(&mut n.ntb_bufs[i], &f),
            usb_ncm::Push::Queued { .. }
        ));
        frames.push(f);
    }
    let last = (14..=1514usize)
        .rev()
        .find(|&s| {
            let mut t = n.tx;
            let mut scratch = hw::dma::HostDma::new(vec![0u8; t.buffer_len()], hw::BusAddr(0));
            matches!(
                t.push(&mut scratch, &frame(s, 0)),
                usb_ncm::Push::Queued { .. }
            ) && t.len() == n.ncm.tx_max
        })
        .expect("a frame size that fills the NTB exactly");
    let f = frame(last, 0xee);
    n.tx.push(&mut n.ntb_bufs[i], &f);
    frames.push(f);
    let ntb = n.flush().unwrap();
    assert!(ntb.zlp);
    assert_eq!(ntb.segment.len, 16384);
    n.model(|m| {
        assert_eq!(m.zlps, 1);
        assert_eq!(m.received, frames);
        assert!(m.out_errors.is_empty(), "{:?}", m.out_errors);
    });
}

#[test]
fn oversized_frame_dropped() {
    let mut n = net();
    let i = n.next_buf;
    assert_eq!(
        n.tx.push(&mut n.ntb_bufs[i], &frame(20_000, 1)),
        usb_ncm::Push::Dropped
    );
    assert_eq!(n.tx.stats().dropped, 1);
    assert!(n.flush().is_none());
}

#[test]
fn malformed_rx_ntbs_rejected() {
    let mut n = net();
    for c in [
        Corrupt::NthSignature,
        Corrupt::BlockLength,
        Corrupt::NdpSignature,
        Corrupt::NdpOffset,
        Corrupt::DatagramPastEnd,
    ] {
        n.model(|m| {
            m.inject(NcmFault::CorruptIn(c));
            m.send_to_host(frame(100, 1));
        });
        assert_eq!(n.recv_once().unwrap(), Vec::<Vec<u8>>::new(), "{c:?}");
    }
    let s = *n.rx.stats();
    // NTH signature, block length and NDP offset are errors; a bad NDP
    // signature skips the table; a datagram past the end ends it.
    assert_eq!(s.errors, 3);
    assert_eq!(s.bad_ndps, 1);
    assert_eq!(s.bad_datagrams, 1);
    // Raw garbage of every short length, then a good NTB still parses.
    for len in [0usize, 1, 11, 12, 19, 20, 31] {
        n.model(|m| m.raw_in.push_back(vec![0x4e; len]));
        let _ = n.recv_once();
    }
    n.model(|m| m.send_to_host(frame(200, 9)));
    assert_eq!(n.recv_once().unwrap(), [frame(200, 9)]);
}

#[test]
fn bind_failures() {
    // No union and no IAD: no data interface.
    let mc = NcmModelConfig {
        union: false,
        iad: false,
        ..NcmModelConfig::default()
    };
    let (.., r, _) = try_net(mc, Speed::High, |_| {}, |_| {});
    assert_eq!(r.unwrap_err(), Error::from(Bind::NoDataInterface));
    // No union but an IAD of two interfaces: the next interface.
    let mc = NcmModelConfig {
        union: false,
        ..NcmModelConfig::default()
    };
    let (.., r, _) = try_net(mc, Speed::High, |_| {}, |_| {});
    assert_eq!(r.unwrap().data, 1);
    // A MAC string that is not 12 hex digits.
    let mc = NcmModelConfig {
        mac: "02:00:5e:10:17:01".into(),
        ..NcmModelConfig::default()
    };
    let (.., r, _) = try_net(mc, Speed::High, |_| {}, |_| {});
    // usb_string truncates to 12 characters: "02:00:5e:10:" is not hex.
    assert_eq!(r.unwrap_err(), Error::from(Bind::BadMacAddress));
    // No notification endpoint for a FLAG_LINK_INTR function.
    let mc = NcmModelConfig {
        notify_endpoint: false,
        ..NcmModelConfig::default()
    };
    let (.., r, _) = try_net(mc, Speed::High, |_| {}, |_| {});
    assert_eq!(r.unwrap_err(), Error::from(Bind::MissingEndpoints));
    // The data altsetting refused.
    let (w, .., r, _) = try_net(
        NcmModelConfig::default(),
        Speed::High,
        |_| {},
        |m| {
            m.inject(NcmFault::RefuseDataAlt);
        },
    );
    assert!(matches!(
        r.unwrap_err(),
        Error::Device(Fault::Transfer {
            error: TransferError::Stall,
            during: Wait::SetInterface
        })
    ));
    drop(w);
}

#[test]
fn get_ntb_parameters_stall_fails_bind() {
    let (.., r, _) = try_net(
        NcmModelConfig::default(),
        Speed::High,
        |_| {},
        |m| {
            m.inject(NcmFault::StallGetParams);
        },
    );
    assert!(matches!(
        r.unwrap_err(),
        Error::Device(Fault::Transfer {
            error: TransferError::Stall,
            during: Wait::NtbParameters
        })
    ));
}

#[test]
fn soft_negotiation_failures_are_tolerated() {
    // SET_NTB_FORMAT refused: NTB16. SET_NTB_INPUT_SIZE refused: the
    // device's size stays.
    let (w, _, _, _, r, _) = try_net(
        NcmModelConfig::default(),
        Speed::High,
        |c| c.flags = NcmFlags::PREFER_NTB32,
        |m| {
            m.inject(NcmFault::StallSetFormat);
            m.inject(NcmFault::StallInputSize);
        },
    );
    let ncm = r.unwrap();
    assert_eq!(ncm.format, NtbFormat::Ntb16);
    assert_eq!(ncm.rx_max, 32768);
    drop(w);
}

#[test]
fn stalled_bulk_endpoints_recover() {
    let mut n = net();
    n.model(|m| {
        m.loopback = true;
        m.inject(NcmFault::StallIn);
        m.send_to_host(frame(80, 3));
    });
    let c = n.recv_once().unwrap_err();
    assert_eq!(After::from_status(&c.status), After::ClearHalt);
    let sim = n.w.sim.clone();
    sim.run(n.ncm.clear_halt(&mut n.w.host, &sim, &n.cfg, &n.dev, EP_IN))
        .unwrap();
    assert_eq!(n.recv_once().unwrap(), [frame(80, 3)]);

    // OUT: the NTB stalls; clear the halt and send again.
    n.model(|m| m.inject(NcmFault::StallOut));
    let i = n.next_buf;
    n.tx.push(&mut n.ntb_bufs[i], &frame(70, 4));
    let ntb = n.tx.finish(&mut n.ntb_bufs[i]).unwrap();
    n.ncm
        .transmit(&mut n.w.host, &sim, &n.dev, &ntb, 1)
        .unwrap();
    let out = n.ncm.bulk_out.address;
    let c = n.w.wait_completion(&n.dev.clone(), out, LIMIT).unwrap();
    assert_eq!(c.status, Err(TransferError::Stall));
    sim.run(n.ncm.clear_halt(&mut n.w.host, &sim, &n.cfg, &n.dev, out))
        .unwrap();
    n.ncm
        .transmit(&mut n.w.host, &sim, &n.dev, &ntb, 2)
        .unwrap();
    let c = n.w.wait_completion(&n.dev.clone(), out, LIMIT).unwrap();
    assert_eq!(c.status, Ok(()));
    n.model(|m| assert_eq!(m.received, [frame(70, 4)]));
}

#[test]
fn transaction_errors_are_resubmitted() {
    let mut n = net();
    n.w.host
        .with(|m, _| m.device_mut(1).unwrap().faults.transaction_error_next = true);
    n.model(|m| m.send_to_host(frame(90, 5)));
    let c = n.recv_once().unwrap_err();
    assert_eq!(c.status, Err(TransferError::TransactionError));
    assert_eq!(After::from_status(&c.status), After::Throttle);
    // usbnet waits THROTTLE_JIFFIES; the host halted the endpoint on the
    // error (usb's halt-on-error rule), so `recover` also resets it
    // host-side.
    let sim = n.w.sim.clone();
    let t0 = sim.now();
    sim.run(
        n.ncm
            .recover(&mut n.w.host, &sim, &n.cfg, &n.dev, EP_IN, After::Throttle),
    )
    .unwrap();
    assert!(sim.now() - t0 >= n.cfg.timeouts.throttle);
    assert_eq!(n.recv_once().unwrap(), [frame(90, 5)]);
}

#[test]
#[allow(clippy::many_single_char_names)]
fn disconnect_and_vanish() {
    let mut n = net();
    n.w.host.with(|m, _| {
        m.detach(1);
    });
    let sim = n.w.sim.clone();
    let seg = Segment::new(n.rx_buf.bus_addr(), n.ncm.rx_max);
    n.ncm
        .submit_rx(&mut n.w.host, &sim, &n.dev, seg, 1)
        .unwrap();
    let c = n.w.wait_completion(&n.dev.clone(), EP_IN, LIMIT).unwrap();
    assert_eq!(c.status, Err(TransferError::Disconnected));
    assert_eq!(After::from_status(&c.status), After::Stop);
    let e = sim
        .run(
            n.ncm
                .change_mtu(&mut n.w.host, &sim, &n.cfg, &n.dev, &mut n.w.scratch, 1400),
        )
        .unwrap_err();
    assert!(e.is_gone(), "{e:?}");

    // A host that vanished mid-bind.
    let (mut w, mut dev, config, cfg, _, mut alts) =
        try_net(NcmModelConfig::default(), Speed::High, |_| {}, |_| {});
    // The class descriptors come from the configuration's own copy.
    let sim = w.sim.clone();
    let b = usb_ncm::Binding::detect(&cfg, &config).unwrap();
    w.host.vanish();
    let r = sim.run(usb_ncm::Ncm::bind(
        &mut w.host,
        &sim,
        &cfg,
        &mut dev,
        &config,
        &b,
        &mut alts,
        &mut w.scratch,
    ));
    assert_eq!(r.unwrap_err(), Error::Gone);
}

#[test]
fn packet_filter_mtu_and_unbind() {
    let mut n = net();
    let sim = n.w.sim.clone();
    let f = usb_ncm::Ncm::packet_filter(false, true);
    assert_eq!(f, 0x0e);
    assert!(
        sim.run(
            n.ncm
                .set_packet_filter(&mut n.w.host, &sim, &n.cfg, &n.dev, f)
        )
        .unwrap()
    );
    n.model(|m| assert_eq!(m.packet_filter, Some(0x0e)));
    // MTU above max_mtu is refused; below it renegotiates the datagram size.
    assert_eq!(n.ncm.max_mtu, 1500);
    assert!(
        sim.run(
            n.ncm
                .change_mtu(&mut n.w.host, &sim, &n.cfg, &n.dev, &mut n.w.scratch, 1501)
        )
        .is_err()
    );
    sim.run(
        n.ncm
            .change_mtu(&mut n.w.host, &sim, &n.cfg, &n.dev, &mut n.w.scratch, 1400),
    )
    .unwrap();
    assert_eq!(n.ncm.mtu, 1400);
    // 1414 clamps to the 1514 minimum, which the device already has.
    assert_eq!(n.ncm.max_datagram_size, 1514);
    // Unbind cancels and returns the data interface to altsetting 0.
    let config = n.config.clone();
    sim.run(
        n.ncm
            .unbind(&mut n.w.host, &sim, &n.cfg, &n.dev, &config, &mut n.alts),
    )
    .unwrap();
    assert_eq!(n.ncm.data_alt, 0);
    n.model(|m| {
        assert_eq!(m.data_alt, 0);
        assert_eq!(m.set_interfaces.last(), Some(&(1, 0)));
    });
}

#[test]
fn update_rxtx_max_like_sysfs() {
    let mut n = net();
    let sim = n.w.sim.clone();
    sim.run(n.ncm.update_rxtx_max(
        &mut n.w.host,
        &sim,
        &n.cfg,
        &n.dev,
        &mut n.w.scratch,
        65536,
        4096,
    ))
    .unwrap();
    // rx clamps to dwNtbInMaxSize; tx 4096 gets the pad byte.
    assert_eq!(n.ncm.rx_max, 32768);
    assert_eq!(n.ncm.tx_max, 4097);
    n.model(|m| assert_eq!(m.in_size, 32768));
    // New aggregator and parser from the new sizes still round-trip.
    n.tx = n.ncm.tx_aggregator(&n.cfg).unwrap();
    n.rx = n.ncm.rx_parser(&n.cfg);
    n.model(|m| m.loopback = true);
    let frames: Vec<_> = (0..8).map(|i| frame(1000, i)).collect();
    let ntbs = n.send(&frames);
    // Three 1000-byte frames fit 4097 bytes after the NTH and the NDP.
    assert_eq!(ntbs.len(), 3);
    assert_eq!(n.recv_all(), frames);
    let _ = n.w.host.take_port_changes();
}
