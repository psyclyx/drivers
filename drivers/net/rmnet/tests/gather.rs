//! Nonlinear uplink and packet-page downlink integration.
mod common;
use common::{Banks, KEY, MUX, config, format, ip, udp, world};
use hw::{ByteSource, Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::{Part, Slot};
use qcom_ipa::{
    Buffer, Data, Fragment,
    data::pages::{Mode as Delivery, Pages, Step},
};
use qcom_ipa_model::fixture as f;
use qcom_qrtr_model::fixture::kind;
use qmap::Mode;
use rmnet::{Checksum, Config, Control, Inbound, Invalid, Route};
use rmnet_model::{Model, ModelConfig};

struct HeaderOnly<'a>(&'a [u8], usize);
impl ByteSource for HeaderOnly<'_> {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read_into(&self, at: usize, dst: &mut [u8]) {
        assert!(at + dst.len() <= self.1, "payload accessed at {at}");
        dst.copy_from_slice(&self.0[at..at + dst.len()]);
    }
}
#[test]
fn offload_does_not_touch_the_transport_payload() {
    let h = world();
    for mode in [Mode::UplinkV4, Mode::V5] {
        for (v6, tcp) in [(true, true), (true, false), (false, true), (false, false)] {
            let src = ip(v6, tcp, b"keep these bytes in place");
            let hlen = raw_ip::Headers::parse(src.as_slice()).unwrap().header_len();
            let view = HeaderOnly(&src, hlen);
            let mut banks = Banks::default();
            let mut net = banks.start(&h, Config::LINUX, format(mode));
            let mut tx = net.gather(4096).unwrap();
            let mut prefix = [0; 80];
            for checksum in [Checksum::Complete, Checksum::Offload] {
                let route = Route {
                    checksum,
                    ..Route::new(MUX)
                };
                let split = tx.push(h.now(), route, &view, &mut prefix).unwrap();
                let copied = if checksum == Checksum::Complete {
                    0
                } else {
                    hlen
                };
                assert_eq!(split.prefix(), 8 + copied);
                assert_eq!(split.range(), copied..src.len());
                assert_eq!(split.size(), (8 + src.len()).next_multiple_of(4));
            }
        }
    }
}
#[test]
fn admission_and_abort_cover_short_prefix_and_queue_credit() {
    let h = world();
    let mut banks = Banks::default();
    let mut net = banks.bearer(
        &h,
        Config {
            initial: 32,
            ..config(Control::Qmi)
        },
    );
    let src = udp(b"body");
    let route = Route {
        checksum: Checksum::Offload,
        ..Route::new(MUX)
    };
    let mut prefix = [0xa5; 48];
    assert!(net.gather(3).is_err());
    assert!(net.gather(64).unwrap().commit(h.now()).is_err());
    {
        let mut tx = net.gather(128).unwrap();
        assert_eq!(
            tx.push(h.now(), route, src.as_slice(), &mut prefix[..35]),
            Err(Invalid::Space.into())
        );
        assert_eq!(prefix, [0xa5; 48]);
        assert_eq!((tx.size(), tx.count(), tx.remaining()), (0, 0, 128));
        let split = tx
            .push(h.now(), route, src.as_slice(), &mut prefix)
            .unwrap();
        assert_eq!(split.range(), 28..32);
        assert_eq!((tx.size(), tx.count(), tx.remaining()), (40, 1, 88));
        assert_eq!(
            tx.push(h.now(), route, src.as_slice(), &mut prefix),
            Err(Invalid::Blocked.into())
        );
    }
    assert_eq!(net.credit(KEY).unwrap().remaining, 32);
    let mut tx = net.gather(40).unwrap();
    tx.push(h.now(), route, src.as_slice(), &mut prefix)
        .unwrap();
    assert!(tx.ready(h.now()));
    assert_eq!(
        tx.push(h.now(), route, src.as_slice(), &mut prefix),
        Err(Invalid::Flush.into())
    );
    tx.commit(h.now()).unwrap();
    assert_eq!(net.credit(KEY).unwrap().remaining, 0);
}
#[test]
fn no_payload_and_maximum_padding_are_explicit() {
    let h = world();
    let mut banks = Banks::default();
    let mut settings = format(Mode::Plain);
    settings.alignment = 64;
    let mut net = banks.start(&h, Config::LINUX, settings);
    let mut head = [0; 64];
    let route = Route {
        checksum: Checksum::Software,
        ..Route::new(MUX)
    };
    let empty = udp(&[]);
    let mut tx = net.gather(4096).unwrap();
    let split = tx
        .push(h.now(), route, empty.as_slice(), &mut head)
        .unwrap();
    assert!(split.range().is_empty());
    assert_eq!(split.padding(), [0; 36]);
    assert_eq!(split.size(), 68);
    let padded = udp(&[1; 37]);
    let cut = tx
        .push(h.now(), Route::new(MUX), padded.as_slice(), &mut head)
        .unwrap();
    assert_eq!(cut.padding(), [0; 63]);
    assert_eq!(cut.size(), 132);
}
proptest::proptest! {
 #[test]
 fn split_headers_and_payload_match_the_contiguous_encoder(
   data in proptest::collection::vec(proptest::num::u8::ANY,0..920),v6 in proptest::bool::ANY,tcp in proptest::bool::ANY,
   check in 0usize..3,version in 0usize..3,alignment in 0u8..=6
 ){
    let h=world();
    let mode=[Mode::Plain,Mode::UplinkV4,Mode::V5][version];
    let mut settings=format(mode);
    settings.alignment=1<<alignment;
    let mut banks=Banks::default();
    let mut net=banks.start(&h,Config::LINUX,settings);
    let route=Route{checksum:[Checksum::Complete,Checksum::Software,Checksum::Offload][check],..Route::new(MUX)};
    let src=ip(v6,tcp,&data);
    let mut head=[0;80];
    let mut bytes=Vec::<u8>::new();
    {
     let mut tx=net.gather(2048).unwrap();
     let split=tx.push(h.now(),route,src.as_slice(),&mut head).unwrap();
     bytes.extend(&head[..split.prefix()]);
     bytes.extend(&src[split.range()]);
     bytes.extend(split.padding());
     proptest::prop_assert_eq!(bytes.len(),tx.size());
    }
    let mut buffer=[0;2048];
    let mut batch=net.batch(&mut buffer).unwrap();
    batch.push(h.now(),route,src.as_slice()).unwrap();
    proptest::prop_assert_eq!(batch.wire(),bytes.as_slice());
    let mut peer=Model::new(ModelConfig{format:settings,..ModelConfig::default()});
    peer.process(&bytes).unwrap();
    proptest::prop_assert_eq!(peer.packets.pop_front().unwrap().bytes,src);
 }
}

fn datapath(plan: &Removal) -> (f::System, Result<(), Kind>) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut ipa, mut gsi) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut ipa, &mut gsi, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut ipa, &mut gsi, &mut slots, &mut pool);
    let mut banks = Banks::default();
    let mut net = banks.bearer(&s, config(Control::Qmi));
    let result = s
        .run_within(ms(100), async {
            let mut slots = [Slot::new(); 32];
            let mut rx_slots = [Slot::new(); 16];
            let mut uplink = f::group(
                &s,
                Faulty::new(s.mmio(), plan),
                5,
                [f::ring(&s, pipes[2], &mut slots)],
            );
            let mut downlink = f::group(
                &s,
                Faulty::new(s.mmio(), plan),
                6,
                [f::ring(&s, pipes[4], &mut rx_slots)],
            );
            for queue in [&mut uplink, &mut downlink] {
                gsi.setup(&s, queue).await.map_err(kind)?;
                gsi.start(&s, queue).await.map_err(kind)?;
            }
            let mut up: [_; 6] = core::array::from_fn(|_| Buffer::new(s.alloc(128, 64)));
            let mut down: [_; 8] = core::array::from_fn(|_| Buffer::new(s.alloc(64, 64)));
            let mut tx = Data::new(uplink, [pipes[2]], &mut up).map_err(kind)?;
            let mode = Delivery::Pages {
                bytes: 23,
                limit: 512,
            };
            let mut rx = Pages::new(downlink, [pipes[4]], &mut down, [mode]).map_err(kind)?;
            let mut modem = Model::new(ModelConfig {
                loopback: true,
                ..ModelConfig::default()
            });
            let first = udp(b"query!");
            let second = ip(true, true, b"another packet!");
            let credit = net.credit(KEY).unwrap().remaining;
            let mut aggregate = net.gather(4096).map_err(kind)?;
            let mut ranges = Vec::new();
            for packet in [&first, &second] {
                let mut head = [0; 96];
                let route = Route {
                    checksum: Checksum::Offload,
                    ..Route::new(MUX)
                };
                let split = aggregate
                    .push(s.now(), route, packet.as_slice(), &mut head)
                    .map_err(kind)?;
                for piece in [
                    &head[..split.prefix()],
                    &packet[split.range()],
                    split.padding(),
                ] {
                    if !piece.is_empty() {
                        let slot = ranges.len();
                        tx.write(slot, 5, piece).map_err(kind)?;
                        ranges.push(Fragment::new(slot, 5, piece.len() as u16));
                    }
                }
            }
            assert_eq!(ranges.len(), 6);
            tx.send_gather(&s, 0, &ranges, &mut [Part::Nop; 6])
                .map_err(kind)?;
            let length = aggregate.size();
            aggregate.commit(s.now()).map_err(kind)?;
            let done = tx.poll(&s).map_err(kind)?.unwrap();
            assert_eq!((done.fragments, usize::from(done.length)), (6, length));
            assert_eq!(
                net.credit(KEY).unwrap().remaining,
                credit - first.len() as u32
            );
            s.with_device(|model, _| modem.process(&model.output.pop_front().unwrap().bytes))
                .unwrap();
            let response = modem.queue.pop_front().unwrap();
            let n = response.len().div_ceil(23);
            for slot in 0..n {
                rx.post(&s, 0, slot).map_err(kind)?;
            }
            assert!(rx.poll(&s).map_err(kind)?.is_none());
            for (i, chunk) in response.chunks(23).enumerate() {
                s.with_device(|model, cx| assert!(model.gsi.page(cx, 8, 0, chunk, 2, i + 1 == n)));
            }
            for _ in 1..n {
                assert!(matches!(rx.poll(&s).map_err(kind)?, Some(Step::More(_))));
            }
            assert!(matches!(rx.poll(&s).map_err(kind)?, Some(Step::Ready(_))));
            let packet = rx.packet().map_err(kind)?;
            let mut incoming = net.receive(&packet).map_err(kind)?;
            for expected in [&first, &second] {
                let Some(Inbound::Packet(received)) =
                    incoming.next(&mut net, s.now()).map_err(kind)?
                else {
                    panic!()
                };
                let mut bytes = vec![0; expected.len()];
                received.bytes.copy(&mut bytes).unwrap();
                assert_eq!(&bytes, expected);
            }
            assert_eq!(incoming.remaining(), 0);
            rx.release(|_| {}).map_err(kind)?;
            net.stop(&s).map_err(kind)?;
            gsi.release(&s, tx.queue_mut()).await.map_err(kind)?;
            gsi.release(&s, rx.queue_mut()).await.map_err(kind)?;
            ipa.quiesce(&s).await.map_err(kind)?;
            gsi.release(&s, lan.queue_mut()).await.map_err(kind)?;
            while lan.cancelled().map_err(kind)?.is_some() {}
            gsi.release(&s, cmd.queue_mut()).await.map_err(kind)?;
            gsi.shutdown(&s).map_err(kind)?;
            ipa.shutdown(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        net.lost(&s);
    }
    (s, result)
}
#[test]
fn dual_stack_aggregate_and_pages_at_all_access_boundaries() {
    let baseline = Removal::after(u64::MAX);
    let (s, result) = datapath(&baseline);
    result.unwrap();
    let records = s.records();
    assert_eq!(
        audit::sync(&records, f::MAP)
            .publishing(|io| f::publication(io.offset, io.value))
            .next(),
        None
    );
    assert_eq!(audit::fences(&records, f::MAP).next(), None);
    s.with_device(|m, _| assert_eq!(m.violations, Vec::<&str>::new()));
    println!("RMNET gather/pages GSI MMIO {}", baseline.accesses());
    assert!(baseline.accesses() > 8);
    for i in 0..=baseline.accesses() {
        let plan = Removal::after(i);
        match datapath(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {i}"),
            Err(kind) => assert_eq!(kind, Kind::Gone, "at {i}"),
        }
    }
}
