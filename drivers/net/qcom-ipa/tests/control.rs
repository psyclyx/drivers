//! Low-latency producer and consumer endpoint lifecycle.
mod common;
use common::{deliver, stop};
use hw::Window;
use ipc::Packet;
use qcom_gsi::{Code, Slot};
use qcom_ipa::{Buffer, Data, Fault, Invalid, data::control::Link};
use qcom_ipa_model::fixture::{self as f, Dma, Map, System};
use qmap::control::Header;

fn command(id: u32) -> Vec<u8> {
    let mut b = [0; 64];
    let n = Header::request(56, id)
        .write(7, b"control", &mut b)
        .unwrap();
    b[..n].to_vec()
}
type Wire<'a, 'q, 'b> = Link<'a, 'q, 'b, System, Window<Map>, Dma>;
fn exercise(run: impl FnOnce(&System, &mut Wire<'_, '_, '_>)) {
    let pipes = f::low_latency();
    let s = f::system(&pipes);
    let (mut ipa, mut gsi) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut ipa, &mut gsi, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut ipa, &mut gsi, &mut slots, &mut pool);
    let mut up = [Slot::new(); 8];
    let mut down = [Slot::new(); 8];
    let mut producer = f::group(&s, s.mmio(), 4, [f::ring(&s, pipes[2], &mut up)]);
    let mut consumer = f::group(&s, s.mmio(), 5, [f::ring(&s, pipes[3], &mut down)]);
    for q in [&mut producer, &mut consumer] {
        s.run(gsi.setup(&s, q)).unwrap();
        s.run(gsi.start(&s, q)).unwrap();
    }
    let mut txpool = [Buffer::new(s.alloc(64, 64))];
    let mut rxpool: [_; 4] = core::array::from_fn(|_| Buffer::new(s.alloc(96, 64)));
    let mut tx = Data::new(producer, [pipes[2]], &mut txpool).unwrap();
    let mut rx = Data::new(consumer, [pipes[3]], &mut rxpool).unwrap();
    {
        let mut channel = Link::new(&s, &mut tx, &mut rx).unwrap();
        assert_eq!(channel.limits(), (64, 96));
        run(&s, &mut channel);
    }
    s.run(gsi.release(&s, tx.queue_mut())).unwrap();
    s.run(gsi.release(&s, rx.queue_mut())).unwrap();
    while tx.cancelled().unwrap().is_some() {}
    while rx.cancelled().unwrap().is_some() {}
    stop(&s, &mut ipa, &mut gsi, &mut cmd, &mut lan);
    let records = s.records();
    assert_eq!(probe::audit::sync(&records, f::MAP).next(), None);
    assert_eq!(probe::audit::fences(&records, f::MAP).next(), None);
}
fn receive(s: &System, bytes: &[u8]) {
    s.with_device(|m, cx| assert!(m.raw(cx, f::DOWN, bytes)));
}
#[test]
fn direct_modem_route_and_short_destination_retain_one_response() {
    exercise(|s, link| {
        let mut bytes = [0xcc; 64];
        for n in 0..17 {
            let request = command(n);
            assert_eq!(link.try_send(&request), Ok(true));
            assert_eq!(link.outstanding(), 1);
            s.with_device(|m, _| {
                let msg = m.output.pop_front().unwrap();
                assert_eq!((msg.source, msg.destination), (f::UP, Some(f::REMOTE_RX)));
                assert_eq!(msg.bytes, request);
            });
            assert_eq!(link.reap().unwrap().unwrap().slot, 0);
            assert_eq!(link.outstanding(), 0);
            receive(s, &request);
            let before = bytes;
            assert_eq!(
                link.try_recv(&mut bytes[..4]),
                Err(Invalid::Capacity.into())
            );
            assert_eq!(link.retained(), Some(request.len()));
            assert_eq!(before, bytes);
            assert_eq!(link.try_recv(&mut bytes), Ok(Some(request.len())));
            assert_eq!(&bytes[..request.len()], request);
            assert_eq!(link.retained(), None);
            assert_eq!(link.try_recv(&mut bytes), Ok(None));
        }
        for group in link.groups() {
            assert_eq!(group.quiet(), Ok(true));
        }
    });
}
#[test]
fn ring_backpressure_does_not_reorder_or_overwrite() {
    exercise(|s, link| {
        s.with_device(|m, _| m.gsi.defer = true);
        assert_eq!(link.try_send(&command(1)), Ok(true));
        assert_eq!(link.try_send(&command(2)), Ok(false));
        assert_eq!(link.outstanding(), 1);
        deliver(s, 0);
        assert_eq!(link.try_send(&command(2)), Ok(true));
        s.with_device(|m, _| {
            assert_eq!(m.output.pop_front().unwrap().bytes, command(1));
            assert_eq!(m.output.pop_front().unwrap().bytes, command(2));
            assert_eq!(m.output.len(), 0);
        });
        deliver(s, 0);
        link.reap().unwrap().unwrap();
        s.with_device(|m, _| m.gsi.defer = false);
    });
}
#[test]
fn only_whole_commands_can_cross_the_control_channel() {
    exercise(|s, link| {
        let good = command(11);
        let mut data = good.clone();
        data[0] &= 0x7f;
        let mut out = [0; 96];
        for bad in [&data[..], &good[..good.len() - 1], &[0; 8], &[0; 1]] {
            assert_eq!(link.try_send(bad), Err(Invalid::Message.into()));
            receive(s, bad);
            assert_eq!(link.try_recv(&mut out), Err(Fault::Report.into()));
        }
        assert_eq!(link.try_send(&[0; 65]), Err(Invalid::Capacity.into()));
        assert_eq!(link.outstanding(), 0);
        s.with_device(|m, cx| assert!(m.gsi.page(cx, 7, 0, &good, 0, false)));
        receive(s, &good);
        receive(s, &command(12));
        assert_eq!(
            link.try_recv(&mut out),
            Err(Fault::Completion(Code::Buffer as u8).into())
        );
        let n = link.try_recv(&mut out).unwrap().unwrap();
        assert_eq!(&out[..n], command(12));
        receive(s, &[0; 97]);
        assert_eq!(
            link.try_recv(&mut out),
            Err(Fault::Completion(Code::Overflow as u8).into())
        );
        assert_eq!(out[..n], command(12));
    });
}
#[test]
fn refuse_non_low_latency_bindings_before_posting() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (_, mut gsi) = f::boot(&s, &pipes);
    let mut up = [Slot::new(); 8];
    let mut down = [Slot::new(); 8];
    let producer = f::group(&s, s.mmio(), 4, [f::ring(&s, pipes[2], &mut up)]);
    let consumer = f::group(&s, s.mmio(), 5, [f::ring(&s, pipes[3], &mut down)]);
    let mut txpool = [Buffer::new(s.alloc(64, 64))];
    let mut rxpool = [Buffer::new(s.alloc(64, 64))];
    let mut tx = Data::new(producer, [pipes[2]], &mut txpool).unwrap();
    let mut rx = Data::new(consumer, [pipes[3]], &mut rxpool).unwrap();
    assert!(Link::new(&s, &mut tx, &mut rx).is_err());
    assert!(Link::new(&s, &mut rx, &mut tx).is_err());
    assert_eq!(rx.queue().pending(), 0);
    gsi.shutdown(&s).unwrap();
}
