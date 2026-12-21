//! Ring ownership, backpressure and fragmented channel routing.
mod common;
use common::*;
use cpif::{Alignment, Flags, Interrupt, Layout, Mode, Plan, Sequence};
use exynos_cpif::{Error, Event, Fault, Inbox, Invalid, Lane, Slot};
use exynos_cpif_model::Fault as Inject;
use hw::time::ms;
use ipc::{Datagram, Packet};
use proptest::prelude::*;

fn small(tx: u32, rx: u32) -> (World, Engine) {
    let mut cfg = config();
    cfg.map.raw.tx = tx;
    cfg.map.raw.rx = rx;
    up_with(&cfg)
}
#[test]
fn channel_routing_and_qos() {
    let (s, mut c) = up();
    for ch in [245, 246, 93, 129, 136, 240, 239, 41, 94, 91, 137, 1] {
        assert!(c.send(&s, ch, &[ch; 3]).unwrap());
    }
    assert!(c.send_with(&s, 240, b"priority", true, None).unwrap());
    assert!(c.send_with(&s, 245, b"fmt", true, None).unwrap());
    assert_eq!(
        c.send(&s, 241, b"runtime"),
        Err(Invalid::Channel(241).into())
    );
    assert!(c.occupancy(&s, Lane::Raw).unwrap().space > 0);
    assert!(c.busy(&s).unwrap());
    assert_eq!(
        bell(&s, &mut c).message(),
        Some(Interrupt::Data(Flags::SEND_RAW | Flags::SEND_FMT))
    );
    assert_eq!(collect(&s, Lane::Formatted, Mode::Ipc), 6);
    assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 7);
    assert_eq!(collect(&s, Lane::Priority, Mode::Ipc), 1);
    assert!(!c.busy(&s).unwrap());
    s.with_device(|m, _| {
        let channels = m
            .packets
            .iter()
            .map(|p| p.header.channel())
            .collect::<Vec<_>>();
        assert_eq!(
            channels,
            [
                245, 246, 93, 129, 136, 245, 240, 239, 41, 94, 91, 137, 1, 240
            ]
        );
        assert_eq!(m.packets[13].body, b"priority");
    });
}
#[test]
fn boot_and_dump_raw_poll_without_notification() {
    for (mode, ch) in [(Mode::Boot, 241), (Mode::Dump, 242)] {
        let mut cfg = config();
        cfg.boot = Alignment::None;
        let (s, mut c) = world(cfg, ms(0));
        c.prepare(&s, mode, 0).unwrap();
        c.start(&s).unwrap();
        let bytes = [0x12; 3001];
        assert!(c.send(&s, ch, &bytes).unwrap());
        assert!(!c.pending());
        assert!(c.send(&s, 245, b"service").is_err());
        assert_eq!(collect(&s, Lane::Raw, mode), 1);
        s.with_device(|m, _| assert_eq!(m.packets[0].body, bytes));
        deliver(&s, Lane::Raw, ch, b"loaded");
        let mut body = [0; 6];
        let h = c.receive_frame(&s, Lane::Raw, &mut body).unwrap().unwrap();
        assert_eq!(h.channel(), ch);
        assert_eq!(&body, b"loaded");
    }
}
#[test]
fn partial_dump_preserves_controls_and_boot_wait_is_bounded() {
    let mut cfg = config();
    cfg.boot = Alignment::None;
    cfg.map.raw.tx = 17;
    let (s, mut c) = up_with(&cfg);
    c.update(&s, exynos_cpif::Field::Host, 3).unwrap();
    c.stop(&s);
    c.prepare_partial_dump(&s).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.mode(), Mode::Dump);
    assert_eq!(c.host_status(), 3);
    assert!(c.begin_image(exynos_cpif::boot::Image::Single, 12).is_err());
    s.run(c.write_boot(&s, 241, b"one")).unwrap();
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().pending, 15);
    let now = s.now();
    assert!(matches!(
        s.run(c.write_boot(&s, 241, b"two")),
        Err(Error::Timeout {
            waiting_for: exynos_cpif::Wait::Space,
            ..
        })
    ));
    assert_eq!(s.now().since(now), ms(950));
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().pending, 15);
}
#[test]
fn backpressure_and_ack_batch() {
    let (s, mut c) = small(33, 33);
    assert!(c.send(&s, 41, b"one").unwrap());
    assert!(c.send(&s, 41, b"two").unwrap());
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().space, 0);
    assert!(!c.send(&s, 41, b"no").unwrap());
    assert_eq!(
        bell(&s, &mut c).message(),
        Some(Interrupt::Data(Flags::SEND_RAW | Flags::REQ_ACK_RAW))
    );
    assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 2);
    assert!(c.send(&s, 41, b"new").unwrap());
    assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 1);
    s.with_device(|m, _| {
        assert_eq!(
            m.packets[2].header.control(),
            cpif::Control::Sit {
                sequence: 3,
                local: 3,
                config: 0xc000,
            }
        );
    });
    deliver(&s, Lane::Raw, 41, b"ok");
    let requests = Flags::REQ_ACK_RAW | Flags::REQ_ACK_FMT;
    s.with_device(|m, cx| m.send(cx, Interrupt::Data(requests)))
        .unwrap();
    assert_eq!(msg(&s, &mut c), Event::Data(requests));
    assert!(c.peek(&s, Lane::Formatted).unwrap().is_none());
    assert!(c.discard_frame(&s, Lane::Raw).unwrap().is_some());
    assert_eq!(
        bell(&s, &mut c).message(),
        Some(Interrupt::Data(
            Flags::SEND_RAW | Flags::RES_ACK_RAW | Flags::RES_ACK_FMT
        ))
    );
}
#[test]
fn tx_and_rx_header_wrap_keep_byte_order() {
    let (s, mut c) = small(35, 35);
    for n in 0..39_u8 {
        let body = [n; 4];
        assert!(c.send(&s, 240, &body).unwrap());
        assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 1);
        deliver(&s, Lane::Raw, 239, &body);
        let expected = c.peek(&s, Lane::Raw).unwrap().unwrap();
        assert_eq!(expected.payload_len(), 4);
        assert_eq!(
            c.receive_frame(&s, Lane::Raw, &mut [0; 3]),
            Err(Invalid::Buffer(4).into())
        );
        assert_eq!(c.peek(&s, Lane::Raw).unwrap(), Some(expected));
        let mut dst = [0; 4];
        assert_eq!(c.receive_frame(&s, Lane::Raw, &mut dst), Ok(Some(expected)));
        assert_eq!(dst, body);
        s.with_device(|m, _| assert_eq!(m.packets.last().unwrap().body, body));
    }
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().received, 0);
}
#[test]
fn crossing_frames_on_streaming_transfer() {
    let (s, mut c) = small(49, 49);
    let body = b"abcdefghijklmnopqr";
    assert_eq!(
        c.send_with(&s, 41, body, false, Some(16)),
        Err(Invalid::Length(80).into())
    );
    let mut tx = c.transfer(41, body, false, Some(16)).unwrap();
    assert_eq!(tx.frames(), 5);
    assert_eq!(c.advance(&s, &mut tx, 1), Ok(1));
    assert_eq!(c.partial(Lane::Raw), Some(41));
    assert!(!c.send(&s, 94, b"later").unwrap());
    assert!(!c.send_with(&s, 41, b"later", true, None).unwrap());
    assert_eq!(c.advance(&s, &mut tx, 4), Ok(2));
    assert_eq!(tx.sent(), 3);
    assert_eq!(c.advance(&s, &mut tx, 1), Ok(0));
    assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 3);
    assert_eq!(c.advance(&s, &mut tx, 2), Ok(2));
    assert!(tx.complete());
    assert_eq!(tx.lane(), Lane::Raw);
    assert_eq!(c.partial(Lane::Raw), None);
    assert_eq!(c.advance(&s, &mut tx, 1), Err(Invalid::Stale.into()));
    assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 2);
    s.with_device(|m, _| {
        let mut storage = [0; 20];
        let mut joined = cpif::Assembler::new(&mut storage);
        for p in &m.packets {
            joined.push(p.header.frame(&p.body).unwrap()).unwrap();
        }
        assert_eq!(joined.completed(), Some(body.as_slice()));
    });
}
#[test]
fn stale_plans_are_rejected() {
    let (s, mut c) = small(49, 49);
    let mut first = c.transfer(41, b"abcde", false, Some(16)).unwrap();
    let mut second = c.transfer(41, b"12345", false, Some(16)).unwrap();
    assert_eq!(c.advance(&s, &mut first, 1), Ok(1));
    assert_eq!(c.advance(&s, &mut second, 1), Err(Invalid::Stale.into()));
    assert_eq!(c.discard_partial(Lane::Raw), Some(41));
    assert_eq!(c.advance(&s, &mut first, 1), Err(Invalid::Stale.into()));
    c.stop(&s);
    c.prepare(&s, Mode::Boot, 0).unwrap();
    assert_eq!(c.advance(&s, &mut second, 1), Err(Invalid::Stale.into()));
}
#[test]
fn interleaved_slots_and_channel_filter() {
    let (s, mut c) = up();
    let plan = Plan::new(Layout::SIT, 240, Sequence::default(), 6, 16).unwrap();
    let mut buffer = [0; 32];
    plan.write(b"abcdef", &mut buffer).unwrap();
    s.with_device(|m, cx| m.inject_bytes(cx, Lane::Raw, &buffer[..16]))
        .unwrap();
    deliver(&s, Lane::Raw, 239, b"first");
    s.with_device(|m, cx| m.inject_bytes(cx, Lane::Raw, &buffer[16..]))
        .unwrap();
    let (mut a, mut b, mut tmp) = ([0; 8], [0; 8], [0; 8]);
    let mut slots = [Slot::new(&mut a), Slot::new(&mut b)];
    let mut inbox = Inbox::new(&mut slots, &mut tmp).unwrap();
    assert_eq!(c.pump(&s, &mut inbox, 2), Ok(2));
    assert_eq!(inbox.queued(), 1);
    assert_eq!(
        inbox.partial().collect::<Vec<_>>(),
        [(cpif::Protocol::Sit, 240, 1)]
    );
    assert_eq!(c.pump(&s, &mut inbox, 2), Ok(1));
    assert_eq!(inbox.peek(None), Some((239, b"first".as_slice())));
    assert_eq!(inbox.peek(Some(240)), Some((240, b"abcdef".as_slice())));
    let mut out = [0; 8];
    {
        let mut channel = c.channel(&s, &mut inbox, 240).unwrap();
        assert_eq!(
            channel.try_recv(&mut out[..5]),
            Err(Invalid::Buffer(6).into())
        );
        assert_eq!(channel.try_recv(&mut out), Ok(Some(6)));
        assert_eq!(&out[..6], b"abcdef");
        assert_eq!(channel.try_recv(&mut out), Ok(None));
        assert!(channel.try_send(b"reply").unwrap());
    }
    let mut port = c.port(&s, &mut inbox).unwrap();
    assert_eq!(
        port.try_recv_from(&mut out[..2]),
        Err(Invalid::Buffer(5).into())
    );
    assert_eq!(port.try_recv_from(&mut out), Ok(Some((239, 5))));
    assert_eq!(&out[..5], b"first");
    assert_eq!(port.try_recv_from(&mut out), Ok(None));
    assert!(port.try_send_to(245, b"radio").unwrap());
}
#[test]
fn full_pool_keeps_data_and_resets_at_epoch_boundary() {
    let (s, mut c) = up();
    deliver(&s, Lane::Raw, 240, b"a");
    deliver(&s, Lane::Raw, 240, b"b");
    let (mut store, mut tmp) = ([0; 1], [0; 1]);
    let mut slots = [Slot::new(&mut store)];
    let mut inbox = Inbox::new(&mut slots, &mut tmp).unwrap();
    assert_eq!(c.pump(&s, &mut inbox, 5), Ok(1));
    assert_eq!(inbox.peek(None), Some((240, b"a".as_slice())));
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().received, 16);
    assert_eq!(inbox.receive(None, &mut [0]), Ok(Some((240, 1))));
    assert_eq!(c.pump(&s, &mut inbox, 2), Ok(1));
    assert_eq!(inbox.peek(None), Some((240, b"b".as_slice())));
    let mut binding = ipc::Binding::new();
    let before = c.epoch();
    assert!(binding.bind(c.port(&s, &mut inbox).unwrap().generation()));
    assert_eq!(
        c.channel(&s, &mut inbox, 240).unwrap().generation(),
        Some(before)
    );
    c.stop(&s);
    c.prepare(&s, Mode::Boot, 0).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.pump(&s, &mut inbox, 1), Err(Invalid::Stale.into()));
    inbox.reset();
    assert_eq!(c.pump(&s, &mut inbox, 1), Ok(0));
    assert!(!binding.accepts(c.port(&s, &mut inbox).unwrap().generation()));
    handshake(&s, &mut c);
    // In-band transitions do not change the transport generation. Inbox
    // assembly remains mode-specific, even after resetting for a new boot.
    assert!(matches!(
        c.port(&s, &mut inbox),
        Err(Error::Invalid(Invalid::Stale))
    ));
    inbox.reset();
    let current = c.channel(&s, &mut inbox, 240).unwrap().generation();
    assert_eq!(current, Some(c.epoch()));
    assert!(!binding.accepts(current));
    deliver(&s, Lane::Raw, 240, b"c");
    assert_eq!(c.pump(&s, &mut inbox, 1), Ok(1));
    assert_eq!(inbox.peek(None), Some((240, b"c".as_slice())));
}
#[test]
fn partial_errors_preserve_queue_and_prior_fragments() {
    let (s, mut c) = up();
    let plan = Plan::new(Layout::SIT, 240, Sequence::default(), 7, 16).unwrap();
    let mut frames = [0; 32];
    plan.write(b"abcdefg", &mut frames).unwrap();
    let (mut store, mut tmp) = ([0; 6], [0; 4]);
    let mut slots = [Slot::new(&mut store)];
    let mut inbox = Inbox::new(&mut slots, &mut tmp).unwrap();
    s.with_device(|m, cx| m.inject_bytes(cx, Lane::Raw, &frames))
        .unwrap();
    assert_eq!(c.pump_one(&s, &mut inbox, Lane::Raw), Ok(true));
    assert_eq!(
        c.pump_one(&s, &mut inbox, Lane::Raw),
        Err(Invalid::Buffer(7).into())
    );
    assert_eq!(c.occupancy(&s, Lane::Raw).unwrap().received, 16);
    assert!(inbox.discard(240, 1));
    assert_eq!(
        c.pump_one(&s, &mut inbox, Lane::Raw),
        Err(Fault::Wire(cpif::Error::Fragment).into())
    );
    assert_eq!(c.discard_queue(&s, Lane::Raw), Ok(16));
    deliver(&s, Lane::Raw, 240, b"longer");
    assert_eq!(
        c.pump_one(&s, &mut inbox, Lane::Raw),
        Err(Invalid::Buffer(6).into())
    );
    assert_eq!(c.peek(&s, Lane::Raw).unwrap().unwrap().payload_len(), 6);
}
#[test]
fn malformed_frame_resynchronization() {
    let (s, mut c) = up();
    s.with_device(|m, _| m.inject(Inject::Sync));
    deliver(&s, Lane::Raw, 94, b"a");
    deliver(&s, Lane::Raw, 94, b"b");
    assert_eq!(
        c.peek(&s, Lane::Raw),
        Err(Fault::Wire(cpif::Error::Sync).into())
    );
    assert_eq!(c.discard_queue(&s, Lane::Raw), Ok(32));
    s.with_device(|m, cx| {
        m.inject_bytes(
            cx,
            Lane::Raw,
            &[0xcd, 0xab, 1, 0, 0, 0xc0, 100, 0, 94, 1, 0, 0],
        )
    })
    .unwrap();
    assert_eq!(
        c.peek(&s, Lane::Raw),
        Err(Fault::Wire(cpif::Error::Length).into())
    );
    assert_eq!(c.discard_queue(&s, Lane::Raw), Ok(12));
    deliver(&s, Lane::Raw, 94, b"c");
    assert!(c.discard_frame(&s, Lane::Raw).unwrap().is_some());
}
#[test]
fn peer_cursor_and_generation_faults() {
    let (s, mut c) = small(33, 33);
    assert!(c.send(&s, 94, b"a").unwrap());
    let base = BASE.offset(40);
    for invalid in [17, 32, 33, 34] {
        s.with_bus(|b| b.write_u32_le(base.offset(4), invalid));
        assert_eq!(
            c.occupancy(&s, Lane::Raw),
            Err(Fault::Cursor(invalid).into())
        );
    }
    s.with_bus(|b| b.write_u32_le(base.offset(4), 0));
    deliver(&s, Lane::Raw, 94, b"b");
    assert!(c.peek(&s, Lane::Raw).unwrap().is_some());
    s.with_bus(|b| b.write_u32_le(base.offset(8), 15));
    assert_eq!(c.peek(&s, Lane::Raw), Err(Fault::Cursor(15).into()));
    s.with_bus(|b| b.write_u32_le(base.offset(8), u32::MAX));
    assert_eq!(c.peek(&s, Lane::Raw), Err(Error::Gone));
    s.with_bus(|b| b.write_u32_le(base, 31));
    assert_eq!(c.occupancy(&s, Lane::Raw), Err(Fault::Control(40).into()));
    s.with_bus(|b| b.write_u32_le(BASE, 2));
    assert_eq!(c.occupancy(&s, Lane::Raw), Err(Fault::Control(0).into()));
}
#[test]
fn sipc5_padding_and_no_capability_boot() {
    let mut cfg = config();
    cfg.rx = Layout::SIPC5;
    cfg.map.capabilities = None;
    cfg.map.priority = None;
    let (s, mut c) = world(cfg, ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    c.start(&s).unwrap();
    command(&s, cpif::Command::PhoneStart);
    assert_eq!(msg(&s, &mut c), Event::Phone([0; 2]));
    c.activate(&s).unwrap();
    c.announce(&s).unwrap();
    assert!(bell(&s, &mut c).message().is_some());
    s.run(c.wait_online(&s)).unwrap();
    assert!(c.send_with(&s, 235, b"abcdef", false, Some(8)).unwrap());
    assert_eq!(collect(&s, Lane::Formatted, Mode::Ipc), 2);
    s.with_device(|m, cx| m.deliver(cx, Lane::Formatted, 235, b"xyzabc", 8))
        .unwrap();
    let (mut store, mut tmp) = ([0; 6], [0; 3]);
    let mut slots = [Slot::new(&mut store)];
    let mut inbox = Inbox::new(&mut slots, &mut tmp).unwrap();
    assert_eq!(c.pump(&s, &mut inbox, 6), Ok(2));
    assert_eq!(inbox.peek(None), Some((235, b"xyzabc".as_slice())));
    assert_eq!(
        c.send_with(&s, 27, b"x", true, None),
        Err(Invalid::Missing.into())
    );
}

proptest! {
    #[test]
    fn arbitrary_ring_lengths_round_trip(cap in 33..100_u32,body in proptest::collection::vec(any::<u8>(),1..20),repeat in 1..15_u8){
        let(s,mut c)=small(cap,cap);
        for _ in 0..repeat{
            prop_assert!(c.send(&s,94,&body).unwrap());
            prop_assert_eq!(collect(&s,Lane::Raw,Mode::Ipc),1);
            deliver(&s,Lane::Raw,94,&body);
            let mut dst=[0;20];
            let h=c.receive_frame(&s,Lane::Raw,&mut dst).unwrap().unwrap();
            prop_assert_eq!(&dst[..h.payload_len()],body.as_slice());
            let observed=s.with_device(|m,_|m.packets.last().unwrap().body.clone());
            prop_assert_eq!(observed.as_slice(),body.as_slice());
        }
    }
}
