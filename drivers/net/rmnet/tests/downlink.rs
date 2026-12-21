//! Receive geometry, integrity policy, reconstruction and command ordering.
mod common;
use common::{Banks, MUX, format, ip, udp, world};
use hw::ByteSource;
use qmap::{
    Envelope, Metadata, Mode,
    coal::{Coalesced, Pair, Status},
    control::{self, Flow, Kind, Marker, Order, Traffic},
};
use raw_ip::{Headers, Status as Check};
use rmnet::{Command, Config, Error, Fault, Inbound, Integrity, Invalid, Path};
use rmnet_model::{Model, downlink};
fn group(ip: &[u8], entries: &[Pair], status: Status) -> Vec<u8> {
    let coal = Coalesced::new(status, entries).unwrap();
    let e = Envelope::new(MUX, false, Metadata::Coalesced(coal), ip.len(), 2).unwrap();
    let mut bytes = vec![0; e.size()];
    e.write(ip, &mut bytes).unwrap();
    bytes
}
const fn pair(length: u16, packets: u8) -> Pair {
    Pair { length, packets }
}
#[test]
fn preflight_before_first_command() {
    let s = world();
    let mut banks = Banks::default();
    let mut f = format(Mode::Plain);
    f.down.datagrams = 2;
    let c = banks.start(&s, Config::LINUX, f);
    let mut buf = [0; 20];
    Flow {
        enabled: false,
        family: 0,
        sequence: 1,
        qos: 0,
    }
    .write(MUX, 1, &mut buf)
    .unwrap();
    assert!(c.receive(&[]).is_err());
    assert!(c.receive(&buf.repeat(3)[..]).is_err());
    let mut bad = buf.to_vec();
    bad.extend_from_slice(&[0, MUX, 0, 5, 1, 2]);
    assert!(matches!(
        c.receive(&bad[..]),
        Err(Error::Device(Fault::Map(qmap::Error::Short)))
    ));
    assert!(c.enabled(MUX));
    assert!(!c.has_feedback());
    assert!(matches!(
        c.receive(&vec![0; 16385][..]),
        Err(Error::Device(Fault::Length))
    ));
}
#[test]
fn bad_frames_do_not_desynchronize_later_delivery() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::Plain));
    let data = udp(b"odd");
    let mut first = downlink(Mode::Plain, MUX, &data, false, false, 1).unwrap();
    let second = downlink(Mode::Plain, 3, &data, false, false, 1).unwrap();
    first[34] ^= 2;
    let inputs = [
        first,
        second,
        downlink(Mode::Plain, MUX, &data, false, false, 4).unwrap(),
    ]
    .concat();
    let mut rx = c.receive(inputs.as_slice()).unwrap();
    assert_eq!(rx.remaining(), 3);
    assert!(matches!(
        rx.next(&mut c, s.now()),
        Err(Error::Device(Fault::Checksum))
    ));
    assert!(matches!(
        rx.next(&mut c, s.now()),
        Err(Error::Device(Fault::Interface(3)))
    ));
    let Some(Inbound::Packet(p)) = rx.next(&mut c, s.now()).unwrap() else {
        panic!()
    };
    assert_eq!(p.integrity, Integrity::Verified);
    assert_eq!(p.bytes.len(), data.len());
    assert_eq!(rx.consumed(), inputs.len());
    assert!(rx.next(&mut c, s.now()).unwrap().is_none());
}
#[test]
fn trailer_and_hardware_checksum_policy() {
    let s = world();
    let mut banks = Banks::default();
    for mode in [Mode::V5, Mode::DownlinkV4] {
        for trust in [true, false] {
            let mut c = banks.start(
                &s,
                Config {
                    trust_v5: trust,
                    ..Config::LINUX
                },
                format(mode),
            );
            let data = udp(b"odd");
            let mut bytes = downlink(mode, MUX, &data, true, true, 4).unwrap();
            let mut rx = c.receive(bytes.as_slice()).unwrap();
            let Some(Inbound::Packet(p)) = rx.next(&mut c, s.now()).unwrap() else {
                panic!()
            };
            let trusted = mode == Mode::V5 && trust;
            assert_eq!(p.priority, mode == Mode::V5);
            assert_eq!(
                p.integrity,
                if trusted {
                    Integrity::Hardware
                } else {
                    Integrity::Verified
                }
            );
            if mode == Mode::V5 {
                bytes[37] ^= 7;
            } else {
                *bytes.last_mut().unwrap() ^= 2;
            }
            let mut corrupted = c.receive(bytes.as_slice()).unwrap();
            assert_eq!(corrupted.next(&mut c, s.now()).is_ok(), trusted);
            let mut bad = downlink(mode, MUX, &data, true, true, 4).unwrap();
            let offset = mode.parse(bad.as_slice()).unwrap().payload().offset();
            bad[offset + 10] ^= 1;
            let mut rx = c.receive(bad.as_slice()).unwrap();
            assert!(matches!(
                rx.next(&mut c, s.now()),
                Err(Error::Device(Fault::Checksum))
            ));
        }
    }
}
#[test]
fn udp_absence_and_transport_deferral() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::V5));
    for v6 in [false, true] {
        let mut data = ip(v6, false, b"abc");
        let h = Headers::parse(data.as_slice()).unwrap();
        data[h.checksum()..h.checksum() + 2].fill(0);
        let wire = downlink(Mode::V5, MUX, &data, true, false, 1).unwrap();
        let mut rx = c.receive(wire.as_slice()).unwrap();
        if v6 {
            assert!(rx.next(&mut c, s.now()).is_err());
        } else {
            let Some(Inbound::Packet(p)) = rx.next(&mut c, s.now()).unwrap() else {
                panic!()
            };
            assert_eq!(p.integrity, Integrity::Absent);
        }
    }
    let mut icmp = ip(true, false, b"abc");
    icmp[6] = 58;
    let wire = downlink(Mode::V5, MUX, &icmp, false, false, 1).unwrap();
    let Some(Inbound::Packet(p)) = c
        .receive(wire.as_slice())
        .unwrap()
        .next(&mut c, s.now())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(p.integrity, Integrity::Unchecked);
}
#[test]
fn tcp_reconstruction_wrap_and_isolated_error() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::V5));
    let mut template = ip(false, true, b"111");
    template.extend_from_slice(b"22233344");
    let wire = group(
        &template,
        &[pair(43, 3), pair(42, 1)],
        Status {
            errors: 2,
            channel: 3,
            ..Status::default()
        },
    );
    let Some(Inbound::Coalesced(members)) = c
        .receive(wire.as_slice())
        .unwrap()
        .next(&mut c, s.now())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(
        (members.mux(), members.len(), members.status().channel),
        (MUX, 4, 3)
    );
    for (i, member) in members.enumerate() {
        let mut out = [0x55; 45];
        let mut header = [0x66; 40];
        if i == 1 {
            assert_eq!(member.integrity(), Integrity::Failed);
            assert_eq!(member.rewrite(&mut header), Err(Fault::Checksum.into()));
            assert_eq!(member.copy(&mut out), Err(Fault::Checksum.into()));
            assert!(member.payload().is_err());
            assert_eq!(out, [0x55; 45]);
            continue;
        }
        let n = member.copy(&mut out).unwrap();
        assert_eq!(member.rewrite(&mut header).unwrap(), n);
        assert_eq!(header, out[..40]);
        assert_eq!(raw_ip::verify(&out[..n]), Ok(Check::Valid));
        assert_eq!(out[40], b'1' + i as u8);
        assert_eq!(
            u16::from_be_bytes(out.array_at(4)),
            0xfffeu16.wrapping_add(i as u16)
        );
        assert_eq!(
            u32::from_be_bytes(out.array_at(24)),
            0xffff_fffcu32.wrapping_add(i as u32 * 3)
        );
        assert_eq!(
            out[33],
            if i == 0 {
                0x90
            } else if i == 3 {
                0x19
            } else {
                0x10
            }
        );
    }
}
#[test]
fn gro_partial_seed_and_udp_zero_policy() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::V5));
    for v6 in [false, true] {
        let mut template = ip(v6, false, b"abcd");
        let h = Headers::parse(template.as_slice()).unwrap();
        if !v6 {
            template[h.checksum()..h.checksum() + 2].fill(0);
        }
        template.extend_from_slice(b"efghijklmnopqr");
        let len = h.header_len() as u16;
        let wire = group(
            &template,
            &[pair(len + 4, 4), pair(len + 2, 1)],
            Status {
                errors: 4,
                ..Status::default()
            },
        );
        let Some(Inbound::Coalesced(mut members)) = c
            .receive(wire.as_slice())
            .unwrap()
            .next(&mut c, s.now())
            .unwrap()
        else {
            panic!()
        };
        let run = members.next_run().unwrap();
        assert_eq!((run.run().count, run.run().bytes), (2, 8));
        let mut dst = [0; 64];
        let n = run.copy(&mut dst).unwrap();
        assert_eq!(n, h.header_len() + 8);
        let seed = u16::from_be_bytes(dst.array_at(h.checksum()));
        if v6 {
            let hdr = Headers::parse(&dst[..n]).unwrap();
            assert_eq!(seed, raw_ip::pseudo(&dst, hdr, 8).unwrap());
        } else {
            assert_eq!(seed, 0);
            assert_eq!(run.integrity(), Integrity::Absent);
        }
        assert_eq!(members.next_run().unwrap().integrity(), Integrity::Failed);
        assert_eq!(members.next_run().unwrap().run().count, 1);
        let last = members.next_run().unwrap();
        assert!(last.run().last);
        let n = last.copy(&mut dst).unwrap();
        assert_eq!(
            raw_ip::verify(&dst[..n]).unwrap(),
            if v6 { Check::Valid } else { Check::Absent }
        );
        assert!(members.next_run().is_none());
    }
}
#[test]
fn erratum_forces_single_packet_software_verification() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::V5));
    let mut template = udp(b"hello");
    let status = Status {
        reason: 3,
        value: 2,
        errors: 1,
        ..Status::default()
    };
    let wire = group(&template, &[pair(33, 1)], status);
    let Some(Inbound::Coalesced(mut members)) = c
        .receive(wire.as_slice())
        .unwrap()
        .next(&mut c, s.now())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(members.next().unwrap().integrity(), Integrity::Verified);
    template[32] ^= 1;
    let wire = group(&template, &[pair(33, 1)], status);
    assert!(matches!(
        c.receive(wire.as_slice()).unwrap().next(&mut c, s.now()),
        Err(Error::Device(Fault::Checksum))
    ));
    for length in [27, 32, 34, 2000] {
        let wire = group(&template, &[pair(length, 1)], Status::default());
        assert!(
            c.receive(wire.as_slice())
                .unwrap()
                .next(&mut c, s.now())
                .is_err()
        );
    }
}
#[test]
fn command_backpressure_keeps_cursor_and_ack_bytes() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::DownlinkV4));
    let mut wire = vec![0; 56];
    let flow = Flow {
        enabled: false,
        family: 1,
        sequence: 123,
        qos: 3,
    };
    flow.write(MUX, 1, &mut wire).unwrap();
    Flow {
        enabled: true,
        ..flow
    }
    .write(MUX, 2, &mut wire[28..])
    .unwrap();
    let mut rx = c.receive(&wire[..]).unwrap();
    assert!(
        matches!(rx.next(&mut c,s.now()).unwrap(),Some(Inbound::Control(Command::Flow(MUX,f))) if f==flow)
    );
    assert!(!c.enabled(MUX));
    assert!(matches!(
        rx.next(&mut c, s.now()),
        Err(Error::Invalid(Invalid::Pending))
    ));
    assert_eq!(rx.consumed(), 28);
    let mut peer = Model::default();
    peer.busy = 1;
    let fb = c.feedback().unwrap().unwrap();
    assert_eq!(fb.path(), Path::Data);
    assert_eq!(fb.wire().len(), 20);
    assert_eq!(fb.wire()[5], Kind::Ack as u8);
    let saved = fb.wire().to_vec();
    assert!(!fb.try_send(&s, &mut peer).unwrap());
    assert!(
        c.feedback()
            .unwrap()
            .unwrap()
            .try_send(&s, &mut peer)
            .unwrap()
    );
    assert_eq!(peer.history, [saved]);
    assert!(rx.next(&mut c, s.now()).unwrap().is_some());
    assert!(c.enabled(MUX));
    c.feedback().unwrap().unwrap().sent(s.now());
    assert!(!c.has_feedback());
}
#[test]
fn burst_markers_and_unknown_commands() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::Plain));
    let mut raw = [0; 256];
    let traffic = Traffic {
        mux: u32::from(MUX),
        flow: 77,
        bytes: 400,
        packets: 3,
    };
    let burst = control::Burst {
        sequence: 123,
        bytes: 400,
        packets: 3,
        flows: 1,
    };
    let header = control::Header::request(control::START, 5);
    let n = burst
        .write(255, header, Order::Little, &[traffic], &mut raw)
        .unwrap();
    let Command::Marker(got, Marker::Start(record, rows)) = c.control(s.now(), &raw[..n]).unwrap()
    else {
        panic!()
    };
    assert_eq!(got, header);
    assert_eq!(record, burst);
    assert_eq!(rows.get(0), Some(traffic));
    assert!(!c.has_feedback());
    for len in [0, 130] {
        let n = control::Header::request(99, 8)
            .write(22, &vec![0; len], &mut raw)
            .unwrap();
        assert!(matches!(
            c.control(s.now(), &raw[..n]),
            Ok(Command::Rejected(_, Kind::Unsupported))
        ));
        let fb = c.feedback().unwrap().unwrap();
        assert_eq!(fb.wire().len(), 12);
        assert_eq!(fb.wire()[5], 2);
        fb.sent(s.now());
    }
}

#[test]
fn gro_does_not_merge_ip_options() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::V5));
    let mut template = udp(b"abc");
    template.splice(20..20, [1, 1, 0, 0]);
    template[0] = 0x46;
    raw_ip::repair(&mut template, raw_ip::Checksum::Full).unwrap();
    template.extend_from_slice(b"def");
    let wire = group(
        &template,
        &[pair(35, 2)],
        Status {
            valid: true,
            ..Status::default()
        },
    );
    let Some(Inbound::Coalesced(mut members)) = c
        .receive(wire.as_slice())
        .unwrap()
        .next(&mut c, s.now())
        .unwrap()
    else {
        panic!()
    };
    let mut data = [0; 35];
    for _ in 0..2 {
        let member = members.next_run().unwrap();
        assert_eq!(member.run().count, 1);
        member.copy(&mut data).unwrap();
        assert_eq!(raw_ip::verify(&data), Ok(Check::Valid));
    }
}
