//! Production QRTR, GLINK, SMEM, IPCC and IPA/GSI removal sweeps.
mod common;
use common::{Banks, EP, KEY, MUX, client, config, format, grant, ip, udp, world};
use hw::{ByteSource, Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::Slot;
use qcom_ipa::{Buffer, Data};
use qcom_ipa_model::fixture as f;
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qmap::Mode;
use qmi::{dfc, wda};
use rmnet::{
    Checksum, Completion, Control, Controller, Format, Inbound, Request, Route, Service, State,
};
use rmnet_model::{Grant, Model, ModelConfig};

#[test]
fn wda_over_qrtr() {
    let total = sweep(&async |s, plan| {
        let mut modem = Model::service(Service::Admin);
        let requested = modem.current.format;
        fixture::exercise(
            s,
            plan,
            Service::Admin.address(0).unwrap(),
            move |bytes| {
                modem.process(bytes).unwrap();
                modem.queue.pop_front()
            },
            async |port| {
                let mut banks = Banks::default();
                let mut c =
                    Controller::new(banks.tables(), config(Control::Legacy)).map_err(kind)?;
                let mut wda = client(Service::Admin);
                let req = Request::Admin(wda::Request::Set(requested, Some(EP)));
                let Completion::Admin(wda::Reply::Format(current)) =
                    wda.execute(port, s, &mut c, req).await.map_err(kind)?
                else {
                    panic!()
                };
                let link = Format::negotiated(current, 4).map_err(kind)?;
                assert_eq!(link, format(Mode::V5));
                c.start(s, link).map_err(kind)?;
                c.bind(MUX, 1500, Some(2)).map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("WDA QRTR {total}");
    assert!(total > 40);
}
#[test]
fn dfc_over_qrtr() {
    let total = sweep(&async |s, plan| {
        let mut modem = Model::service(Service::Flow);
        modem.grants.push(Grant {
            key: KEY,
            subscription: 2,
            sequence: 71,
            value: grant(1500),
        });
        fixture::exercise(
            s,
            plan,
            Service::Flow.address(1).unwrap(),
            move |bytes| {
                modem.process(bytes).unwrap();
                modem.queue.pop_front()
            },
            async |port| {
                let mut banks = Banks::default();
                let mut c = banks.bearer(s, config(Control::Qmi));
                let mut dfc = client(Service::Flow);
                let req = Request::Flow(dfc::Request::Query(Some(&[KEY.bearer])));
                let done = dfc.execute(port, s, &mut c, req).await.map_err(kind)?;
                assert_eq!(done, Completion::Queried(1));
                assert_eq!(c.credit(KEY).unwrap().remaining, 1500);
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("DFC QRTR {total}");
    assert!(total > 40);
}
fn packet_endpoint(removal: usize) -> (usize, Result<(), Kind>) {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let mut peer = Model::service(Service::Flow);
    peer.vanish_at(removal);
    peer.busy = 1;
    let mut client = client(Service::Flow);
    let result = s
        .run_within(ms(15), async {
            for request in [
                dfc::Request::Bind(Some(EP)),
                dfc::Request::Register(dfc::Registration {
                    flow: Some(true),
                    link: Some(true),
                }),
                dfc::Request::Query(None),
            ] {
                client
                    .execute(&mut peer, &s, &mut c, Request::Flow(request))
                    .await
                    .map_err(kind)?;
            }
            c.stop(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        client.reset(&s);
        c.lost(&s);
        assert_eq!(c.state(), State::Failed);
    }
    (peer.accesses, result)
}
#[test]
fn direct_packet_removal() {
    let (count, ok) = packet_endpoint(usize::MAX);
    ok.unwrap();
    assert_eq!(count, 8);
    for n in 1..=count {
        assert_eq!(packet_endpoint(n), (n, Err(Kind::Gone)));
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
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let result = s
        .run_within(ms(100), async {
            let mut up = [Slot::new(); 8];
            let mut down = [Slot::new(); 8];
            let mut q = f::group(
                &s,
                Faulty::new(s.mmio(), plan),
                5,
                [
                    f::ring(&s, pipes[2], &mut up),
                    f::ring(&s, pipes[3], &mut down),
                ],
            );
            gsi.setup(&s, &mut q).await.map_err(kind)?;
            gsi.start(&s, &mut q).await.map_err(kind)?;
            let mut pool: [_; 2] = core::array::from_fn(|_| Buffer::new(s.alloc(2048, 64)));
            let mut io = Data::new(q, [pipes[2], pipes[3]], &mut pool).map_err(kind)?;
            let mut peer = Model::new(ModelConfig {
                loopback: true,
                ..ModelConfig::default()
            });
            let first = udp(b"request");
            let second = ip(true, true, b"response");
            let mut buf = [0; 512];
            let mut tx = c.batch(&mut buf).map_err(kind)?;
            for msg in [&first, &second] {
                tx.push(
                    s.now(),
                    Route {
                        checksum: Checksum::Offload,
                        ..Route::new(MUX)
                    },
                    msg.as_slice(),
                )
                .map_err(kind)?;
            }
            io.send(&s, 0, 0, tx.wire()).map_err(kind)?;
            tx.commit(s.now()).map_err(kind)?;
            let sent = io.poll(&s).map_err(kind)?.unwrap();
            assert_eq!(sent.endpoint, f::UP);
            assert_eq!(sent.slot, 0);
            s.with_device(|model, _| {
                let frame = model.output.pop_front().unwrap();
                peer.process(&frame.bytes).unwrap();
            });
            let response = peer.queue.pop_front().unwrap();
            io.post(&s, 1, 1).map_err(kind)?;
            assert!(io.poll(&s).map_err(kind)?.is_none());
            s.with_device(|model, cx| assert!(model.raw(cx, f::DOWN, &response)));
            let done = io.poll(&s).map_err(kind)?.unwrap();
            assert_eq!(done.endpoint, f::DOWN);
            let frame = io.frame(done.slot).map_err(kind)?;
            let mut rx = c.receive(&frame).map_err(kind)?;
            for msg in [&first, &second] {
                let Some(Inbound::Packet(packet)) = rx.next(&mut c, s.now()).map_err(kind)? else {
                    panic!()
                };
                assert_eq!(packet.bytes.len(), msg.len());
                let mut out = vec![0; msg.len()];
                packet.bytes.copy(&mut out).unwrap();
                assert_eq!(&out, msg);
            }
            assert!(io.poll(&s).map_err(kind)?.is_none());
            gsi.release(&s, io.queue_mut()).await.map_err(kind)?;
            c.stop(&s).map_err(kind)?;
            ipa.quiesce(&s).await.map_err(kind)?;
            gsi.release(&s, lan.queue_mut()).await.map_err(kind)?;
            while lan.cancelled().map_err(kind)?.is_some() {}
            gsi.release(&s, cmd.queue_mut()).await.map_err(kind)?;
            gsi.shutdown(&s).map_err(kind)?;
            ipa.shutdown(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        c.lost(&s);
        assert!(c.credit(KEY).is_none());
    }
    (s, result)
}
#[test]
fn dma_aggregate_over_real_ipa_and_gsi() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = datapath(&plan);
    result.unwrap();
    let records = s.records();
    assert_eq!(audit::sync(&records, f::MAP).next(), None);
    assert_eq!(audit::fences(&records, f::MAP).next(), None);
    s.with_device(|m, _| assert_eq!(m.violations, Vec::<&str>::new()));
    let total = plan.accesses();
    println!("RMNET GSI MMIO {total}");
    assert!(total >= 8);
    for count in 0..=total {
        let plan = Removal::after(count);
        let (_, result) = datapath(&plan);
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "after {count}"),
            Err(e) => assert_eq!(e, Kind::Gone, "after {count}"),
        }
    }
}
