//! Packet and stream contracts.
use hw::{Bound, Kind, time::ms};
use ipc::{Error, Fault, Occupancy, Packet, Stream, Wait, recv, send, spans, translate};
use ipc_model::{Queue, Ring};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const BOUND: Bound = Bound::new(ms(5), ms(1));

#[test]
fn only_removal_is_not_a_fault_of_the_client() {
    let client = |kind: Kind| -> Error { translate(kind, Fault::Transport) };
    assert_eq!(client(Kind::Gone), Error::Gone);
    for kind in [
        Kind::Timeout,
        Kind::Invalid,
        Kind::Unsupported,
        Kind::Device,
    ] {
        assert_eq!(client(kind), Error::Device(Fault::Transport(kind)));
    }
}
#[test]
fn backpressure() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Queue::new(1, 3);
    s.run(send(&mut port, &s, b"abc", BOUND)).unwrap();
    assert!(matches!(
        s.run(send(&mut port, &s, b"def", BOUND)),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    assert_eq!(port.outgoing.len(), 1);
    port.incoming.append(&mut port.outgoing);
    assert_eq!(port.try_recv(&mut [0; 2]), Err(Kind::Invalid));
    let mut out = [0; 8];
    assert_eq!(s.run(recv(&mut port, &s, &mut out, BOUND)), Ok(3));
    assert_eq!(&out[..3], b"abc");
    assert_eq!(port.try_recv(&mut out), Ok(None));
    port.fault = Some(Kind::Gone);
    assert_eq!(
        s.run(recv(&mut port, &s, &mut out, BOUND)),
        Err(Error::Gone)
    );
}
#[test]
fn streams() {
    let mut s = Ring::new(4);
    s.produce(&[1, 2, 3, 4, 5]);
    assert_eq!(s.try_write(&[0; 8]), Ok(4));
    assert_eq!(
        s.occupancy(),
        Ok(Occupancy {
            readable: 4,
            writable: 0,
            lost: 1
        })
    );
    assert_eq!(s.try_write(&[1]), Ok(0));
    let mut out = [0; 3];
    assert_eq!(s.try_read(&mut out), Ok(3));
    assert_eq!(out, [2, 3, 4]);
    assert_eq!(s.occupancy().unwrap().lost, 0);
}
#[test]
fn boundary() {
    assert_eq!(spans(0, 0, 0), None);
    assert_eq!(spans(8, 6, 3), Some([6..8, 0..1]));
    assert_eq!(
        spans(usize::MAX, usize::MAX - 1, 2),
        Some([usize::MAX - 1..usize::MAX, 0..1])
    );
}
proptest! {
#[test]
fn circular(cap in 1usize..512,offset in 0usize..512,n in 0usize..512){
if let Some([a,b])=spans(cap,offset,n){
prop_assert!(a.chain(b).eq((0..n).map(|i|(offset+i)%cap)));
}else{prop_assert!(offset>=cap||n>cap);}
}
}
#[test]
fn futures() {
    let mut port = Queue::new(1, 3);
    let h = hw::NopHal;
    let mut rx = [0; 4];
    {
        let f = send(&mut port, &h, b"ab", BOUND);
        hw::testing::assert_send(&f);
        println!("send {}", size_of_val(&f));
    }
    {
        let f = recv(&mut port, &h, &mut rx, BOUND);
        hw::testing::assert_send(&f);
        println!("recv {}", size_of_val(&f));
    }
}

#[test]
fn datagram_peers() {
    use ipc::Datagram;
    let mut endpoint = ipc_model::Socket::new(2, 4);
    assert_eq!(endpoint.generation(), None);
    let mut p = ipc_model::Boot::new(&mut endpoint, 5);
    assert_eq!(Datagram::generation(&&mut p), Some(5));
    assert_eq!(p.port.post(1, b"test"), Ok(true));
    assert_eq!(p.port.post(3, b""), Ok(true));
    assert_eq!(p.port.post(7, b"more"), Ok(false));
    assert_eq!(p.try_recv_from(&mut [0; 2]), Err(Kind::Invalid));
    let mut bytes = [0; 4];
    assert_eq!(p.try_recv_from(&mut bytes), Ok(Some((1, 4))));
    assert_eq!(&bytes, b"test");
    assert_eq!(p.try_recv_from(&mut bytes), Ok(Some((3, 0))));
    assert_eq!(p.try_recv_from(&mut bytes), Ok(None));
    assert!(p.try_send_to(2, b"yes").unwrap());
    assert_eq!(p.port.outgoing.pop_front(), Some((2, b"yes".to_vec())));
    assert_eq!(p.port.post(4, b"invalid"), Err(Kind::Invalid));
}
#[test]
fn datagram_faults() {
    use ipc::Datagram;
    let mut p = ipc_model::Socket::new(1, 4);
    p.busy = 1;
    assert_eq!(p.try_send_to(2, b"xyz"), Ok(false));
    assert_eq!(p.try_send_to(2, b"xyz"), Ok(true));
    assert_eq!(p.try_send_to(4, b"new"), Ok(false));
    assert_eq!(p.outgoing.pop_front(), Some((2, b"xyz".to_vec())));
    p.fault = Some(Kind::Timeout);
    assert_eq!(p.try_send_to(2, b"x"), Err(Kind::Timeout));
    p.vanish_at(5);
    assert_eq!(p.try_recv_from(&mut []), Err(Kind::Gone));
    assert_eq!(p.try_send_to(2, b"x"), Err(Kind::Gone));
}

#[test]
fn endpoint_generation_and_legacy_fallback() {
    let mut binding = ipc::Binding::new();
    let mut queue = Queue::new(1, 4);
    let mut ring = Ring::new(4);
    assert!(!binding.bound());
    assert!(binding.bind(Packet::generation(&&mut queue)));
    assert!(binding.bound());
    assert_eq!(binding.generation(), None);
    assert!(binding.bind(Stream::generation(&&mut ring)));
    assert!(!binding.bind(Some(0)));
    assert!(binding.accepts(None));
    binding.reset();
    assert!(binding.bind(Some(0)));
    assert!(!binding.bind(queue.generation()));
    assert!(!binding.bind(ring.generation()));
    assert!(!binding.bind(Some(u64::MAX)));
    assert_eq!(binding.generation(), Some(0));
    binding.reset();
    assert!(binding.bind(Some(u64::MAX)));
    assert!(binding.bind(Some(u64::MAX)));
    assert!(!binding.accepts(Some(0)));
}

#[test]
fn rpc_boundaries_are_shared_across_message_widths() {
    use core::{pin::pin, task::Poll};
    use hw::{NopHal, exec::step};
    use ipc::Rpc;
    use ipc_model::{Interrupted, Loopback};
    for at in 1..=4 {
        let mut interruption = sim::Interruption::new(at);
        let mut port = Interrupted {
            plugin: &mut Loopback,
            interruption: &mut interruption,
        };
        {
            let mut transaction = pin!(async {
                assert_eq!(port.call(&NopHal, [7; 4]).await, Ok([7; 4]));
                assert_eq!(port.call(&NopHal, [5; 8]).await, Ok([5; 8]));
            });
            assert_eq!(step(transaction.as_mut()), Poll::Pending);
            assert_eq!(step(transaction.as_mut()), Poll::Pending);
        }
        assert!(port.interruption.hit());
        assert_eq!(port.interruption.count(), at);
        assert_eq!(
            step(pin!(port.call(&NopHal, [11; 4]))),
            Poll::Ready(Ok([11; 4]))
        );
    }
}
