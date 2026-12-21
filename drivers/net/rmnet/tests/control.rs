//! Dedicated DFC link through both low-latency IPA control queues.
mod common;
use common::{Banks, EP, KEY, MARK, MUX, config, format, grant};
use hw::{Kind, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use qcom_gsi::Slot;
use qcom_ipa::{Buffer, Data, data::control::Link};
use qcom_ipa_model::{fixture as f, modem as handshake};
use qcom_qrtr_model::fixture::kind;
use rmnet::{Command, Control, Path};
use rmnet_model::{Grant, Model};
fn session(removal: &Removal) -> (f::System, Result<(), Kind>) {
    let pipes = f::low_latency();
    let s = f::system(&pipes);
    let (mut ipa, mut gsi) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut ipa, &mut gsi, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut ipa, &mut gsi, &mut slots, &mut pool);
    let mut banks = Banks::default();
    let mut net = banks.bearer(&s, config(Control::Map(EP)));
    let result = s
        .run_within(ms(100), async {
            let mut peer = handshake::connect(handshake::PEER.node);
            for boot in 0..2 {
                let mut out = [Slot::new(); 8];
                let mut input = [Slot::new(); 8];
                let mut up = f::group(
                    &s,
                    Faulty::new(s.mmio(), removal),
                    4,
                    [f::ring(&s, pipes[2], &mut out)],
                );
                let mut down = f::group(
                    &s,
                    Faulty::new(s.mmio(), removal),
                    5,
                    [f::ring(&s, pipes[3], &mut input)],
                );
                for queue in [&mut up, &mut down] {
                    gsi.setup(&s, queue).await.map_err(kind)?;
                    gsi.start(&s, queue).await.map_err(kind)?;
                }
                let mut outgoing = [Buffer::new(s.alloc(128, 64))];
                let mut incoming = [Buffer::new(s.alloc(128, 64))];
                let mut tx = Data::new(up, [pipes[2]], &mut outgoing).map_err(kind)?;
                let mut rx = Data::new(down, [pipes[3]], &mut incoming).map_err(kind)?;
                {
                    let before = removal.accesses();
                    if boot != 0 {
                        assert!(matches!(
                            Link::for_modem(&s, &mut tx, &mut rx, &peer),
                            Err(qcom_ipa::Error::Gone)
                        ));
                        peer.reset(&s, handshake::PEER.node, false).map_err(kind)?;
                    }
                    assert!(matches!(
                        Link::for_modem(&s, &mut tx, &mut rx, &peer),
                        Err(qcom_ipa::Error::Invalid(qcom_ipa::Invalid::State))
                    ));
                    assert_eq!(removal.accesses(), before);
                    let _ports = handshake::initialize(&s, &mut peer).await;
                    let mut port = Link::for_modem(&s, &mut tx, &mut rx, &peer).map_err(kind)?;
                    assert_eq!(port.generation(), Some(boot));
                    if boot != 0 {
                        let before = removal.accesses();
                        let retry = net.feedback().map_err(kind)?.unwrap();
                        assert_eq!(retry.try_send(&s, &mut port), Err(rmnet::Error::Gone));
                        assert_eq!(removal.accesses(), before);
                        assert_eq!(port.outstanding(), 0);
                        assert!(net.credit(KEY).is_none());
                        net.stop(&s).map_err(kind)?;
                        net.start(&s, format(qmap::Mode::V5)).map_err(kind)?;
                        net.bind(MUX, 1500, Some(2)).map_err(kind)?;
                        net.activate(KEY).map_err(kind)?;
                        net.map(MARK, KEY.bearer).map_err(kind)?;
                    }
                    let mut modem = Model::control();
                    modem.grants.push(Grant {
                        key: KEY,
                        subscription: 2,
                        sequence: 0,
                        value: grant(512),
                    });
                    let mut buf = [0; 128];
                    for setup in [true, false] {
                        if !setup {
                            net.query(KEY).map_err(kind)?;
                        }
                        let request = net.feedback().map_err(kind)?.unwrap();
                        assert_eq!(request.path(), Path::Control);
                        assert!(request.try_send(&s, &mut port).map_err(kind)?);
                        assert!(port.reap().map_err(kind)?.is_some());
                        assert!(
                            net.try_control(&s, &mut port, &mut buf)
                                .map_err(kind)?
                                .is_none()
                        );
                        s.with_device(|m, cx| {
                            let frame = m.output.pop_front().unwrap();
                            assert_eq!(frame.destination, Some(f::REMOTE_RX));
                            modem.process(&frame.bytes).unwrap();
                            assert!(m.raw(cx, f::DOWN, &modem.queue.pop_front().unwrap()));
                        });
                        let e = net.try_control(&s, &mut port, &mut buf[..2]).unwrap_err();
                        if e != rmnet::Error::Invalid(rmnet::Invalid::Receive) {
                            return Err(kind(e));
                        }
                        assert!(port.retained().is_some());
                        assert!(matches!(
                            net.try_control(&s, &mut port, &mut buf)
                                .map_err(kind)?
                                .unwrap(),
                            Command::Dfc(_)
                        ));
                        assert_eq!(modem.bound, Some(EP));
                        assert!(net.configured());
                    }
                    assert_eq!(net.credit(KEY).unwrap().remaining, 512);
                    assert!(!net.outstanding());
                    assert_eq!(port.outstanding(), 0);
                    for group in port.groups() {
                        assert!(group.quiet().map_err(kind)?);
                    }
                }
                if boot == 0 {
                    net.query(KEY).map_err(kind)?;
                    peer.disconnect(&s);
                } else {
                    net.stop(&s).map_err(kind)?;
                }
                gsi.release(&s, tx.queue_mut()).await.map_err(kind)?;
                gsi.release(&s, rx.queue_mut()).await.map_err(kind)?;
                while rx.cancelled().map_err(kind)?.is_some() {}
            }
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
fn configure_and_read_grants_through_ipa_dma() {
    let baseline = Removal::after(u64::MAX);
    let (s, result) = session(&baseline);
    result.unwrap();
    let records = s.records();
    assert_eq!(audit::sync(&records, f::MAP).next(), None);
    assert_eq!(audit::fences(&records, f::MAP).next(), None);
    println!("QMAP control GSI MMIO {}", baseline.accesses());
    assert!(baseline.accesses() > 8);
    for i in 0..=baseline.accesses() {
        let removal = Removal::after(i);
        match session(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "at {i}"),
            Err(kind) => assert_eq!(kind, Kind::Gone, "at {i}"),
        }
    }
}
