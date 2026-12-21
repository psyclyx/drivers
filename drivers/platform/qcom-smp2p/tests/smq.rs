//! Independent SMQ peer on the real SMEM directory and SMP2P doorbell.
mod common;
use proptest::prelude::*;
use qcom_smem::{Item, Target};
use qcom_smp2p::{
    Error, Fault, Invalid, Result,
    smq::{BLOCK, Queue, Receive, SendResult, Slot, slots},
};
use qcom_smp2p_model::{Peer, fixture::World, smq::Endpoint};

const SIZE: usize = 2048;
const N: usize = 7;
struct Pair {
    w: World,
    item: Item,
    peer: Endpoint,
}

impl Pair {
    fn new() -> Self {
        let mut w = common::world();
        let mut edge = w.peer();
        edge.set("state", 0);
        w.signal(&edge);
        w.s.run(w.c.connect(&w.s, &mut w.mem)).unwrap();
        let item =
            w.s.run(w.mem.ensure(&w.s, Target::Global, 470, SIZE))
                .unwrap();
        Self {
            w,
            item,
            peer: Endpoint::new(item),
        }
    }
    fn offer(&self, epoch: u32) {
        self.w.s.with_bus(|b| self.peer.offer(b, epoch));
    }
    fn open<'a>(&mut self, scratch: &'a mut [Slot]) -> Result<Queue<'a>> {
        Queue::open(
            &self.w.c,
            &self.w.s,
            self.w.mem.memory().unwrap(),
            0,
            self.item,
            scratch,
        )
    }
    fn send(&mut self, q: &mut Queue<'_>, msg: &[u8]) -> Result<SendResult> {
        q.send(&self.w.c, &self.w.s, self.w.mem.memory().unwrap(), msg)
    }
    fn receive(&mut self, q: &mut Queue<'_>, msg: &mut [u8]) -> Result<Receive> {
        q.receive(&self.w.c, &self.w.s, self.w.mem.memory().unwrap(), msg)
    }
    fn word(&self) -> u32 {
        self.w
            .s
            .with_bus(|b| Peer::output(b, self.w.c.items().0.unwrap(), 0))
    }
}

#[test]
fn handshake_before_first_write() {
    assert_eq!(slots(SIZE), Ok(N));
    assert_eq!(slots(16 * 1024), Ok(59));
    for size in [0, 32, 608, 2049, usize::MAX] {
        assert!(slots(size).is_err());
    }
    let mut p = Pair::new();
    let mut slots = [Slot::EMPTY; N];
    assert!(matches!(
        p.open(&mut slots),
        Err(Error::Device(Fault::Offline))
    ));
    p.offer(1);
    assert!(matches!(
        p.open(&mut slots[..N - 1]),
        Err(Error::Invalid(Invalid::Config))
    ));
    let out = p.w.c.items().0.unwrap();
    assert!(matches!(
        Queue::open(
            &p.w.c,
            &p.w.s,
            p.w.mem.memory().unwrap(),
            0,
            out,
            &mut slots
        ),
        Err(Error::Device(Fault::Alias))
    ));
    assert!(matches!(
        Queue::open(
            &p.w.c,
            &p.w.s,
            p.w.mem.memory().unwrap(),
            1,
            p.item,
            &mut slots
        ),
        Err(Error::Invalid(Invalid::Index))
    ));
    assert_eq!(p.w.s.with_bus(|b| p.peer.local(b)), [(0, 0), (0, 0)]);
    let q = p.open(&mut slots).unwrap();
    assert_eq!(
        p.w.s.with_bus(|b| p.peer.local(b)),
        [(0xff00_ff01, 1), (0xff00_ff02, 1)]
    );
    q.close(&p.w.s, p.w.mem.memory().unwrap()).unwrap();
    assert_eq!(p.w.s.with_bus(|b| p.peer.local(b)), [(0, 1), (0, 1)]);
}

#[test]
fn tx_rounds_up_clears_old_bytes_and_rotates_edges() {
    let mut p = Pair::new();
    p.offer(1);
    let mut slots = [Slot::EMPTY; N];
    let mut q = p.open(&mut slots).unwrap();
    let mut expected = p.word();
    assert_eq!(p.send(&mut q, &[]), Err(Error::Invalid(Invalid::Count)));
    assert_eq!(
        p.send(&mut q, &[8; (N - 1) * BLOCK + 1]),
        Err(Error::Invalid(Invalid::Count))
    );
    for i in 0..67 {
        let len = if i == 0 {
            (N - 1) * BLOCK
        } else {
            (i * 41) % ((N - 1) * BLOCK) + 1
        };
        let src = vec![0xc9; len];
        assert_eq!(p.send(&mut q, &src), Ok(SendResult::Sent));
        expected ^= 1 << (i % 32);
        assert_eq!(p.word(), expected);
        p.w.s.with_bus(|b| {
            let (block, frame) = p.peer.take(b).unwrap();
            assert_eq!(&frame[..len], src);
            assert!(frame[len..].iter().all(|&v| v == 0));
            p.peer.release(b, block);
        });
    }
}

#[test]
fn rx_does_not_consume_short_reads_or_lose_releases() {
    let mut p = Pair::new();
    p.offer(1);
    let mut slots = [Slot::EMPTY; N];
    let mut q = p.open(&mut slots).unwrap();
    let mut buf = [0xa8; BLOCK * 2 + 1];
    assert_eq!(p.receive(&mut q, &mut buf), Ok(Receive::Empty));
    for i in 0u8..20 {
        p.w.s.with_bus(|b| p.peer.post(b, 5, &[i; BLOCK * 2]));
        assert_eq!(
            p.receive(&mut q, &mut buf[..15]),
            Ok(Receive::Need(BLOCK * 2))
        );
        assert!(p.w.s.with_bus(|b| p.peer.returned(b)).is_none());
        assert_eq!(p.receive(&mut q, &mut buf), Ok(Receive::Message(BLOCK * 2)));
        assert_eq!(&buf[..BLOCK * 2], &[i; BLOCK * 2]);
        assert_eq!(buf[BLOCK * 2], 0xa8);
        assert_eq!(p.w.s.with_bus(|b| p.peer.returned(b)), Some(5));
    }
}

#[test]
fn wrap_never_obscures_a_full_send_or_return_ring() {
    let mut p = Pair::new();
    p.offer(1);
    let mut slots = [Slot::EMPTY; N];
    let mut q = p.open(&mut slots).unwrap();
    for i in 0..N - 1 {
        assert_eq!(p.send(&mut q, &[i as u8]), Ok(SendResult::Sent));
        p.w.s.with_bus(|b| p.peer.post(b, i as u16, &[1; BLOCK]));
        assert_eq!(
            p.receive(&mut q, &mut [0; BLOCK]),
            Ok(Receive::Message(BLOCK))
        );
    }
    let before = p.word();
    p.w.s.with_bus(|b| p.peer.post(b, 6, &[2; BLOCK]));
    assert_eq!(p.send(&mut q, &[9]), Ok(SendResult::Blocked));
    assert_eq!(p.word(), before);
    assert_eq!(p.receive(&mut q, &mut [0; BLOCK]), Ok(Receive::Blocked));
    p.w.s.with_bus(|b| {
        for i in 0..N - 1 {
            assert_eq!(p.peer.take(b).unwrap().1[0], i as u8);
            assert_eq!(p.peer.returned(b), Some(i as u16));
        }
        // Non-FIFO release, leaving the first two blocks held.
        for i in [4, 2, 5, 3] {
            p.peer.release(b, i);
        }
    });
    assert_eq!(p.send(&mut q, &[0; 5 * BLOCK]), Ok(SendResult::Blocked));
    assert_eq!(p.send(&mut q, &[0; 3 * BLOCK]), Ok(SendResult::Sent));
    assert_eq!(p.w.s.with_bus(|b| p.peer.take(b)).unwrap().0, 2);
    assert_eq!(
        p.receive(&mut q, &mut [0; BLOCK]),
        Ok(Receive::Message(BLOCK))
    );
}

#[test]
fn duplicate_interior_and_unconsumed_releases_fail() {
    for (take, block, repeat) in [
        (false, 0, false),
        (true, 1, false),
        (true, 0, true),
        (true, 7, false),
    ] {
        let mut p = Pair::new();
        p.offer(1);
        let mut slots = [Slot::EMPTY; N];
        let mut q = p.open(&mut slots).unwrap();
        assert_eq!(p.send(&mut q, &[8; 200]), Ok(SendResult::Sent));
        p.w.s.with_bus(|b| {
            if take {
                assert_eq!(p.peer.take(b).unwrap().0, 0);
            }
            p.peer.release(b, block);
            if repeat {
                p.peer.release(b, block);
            }
        });
        let before = p.word();
        assert_eq!(p.send(&mut q, &[5]), Err(Error::Device(Fault::Queue)));
        assert_eq!(p.word(), before);
    }
}

#[test]
fn peer_reset_drops_previous_grants_and_ignores_stale_returns() {
    let mut p = Pair::new();
    p.offer(0);
    let mut slots = [Slot::EMPTY; N];
    let mut q = p.open(&mut slots).unwrap();
    assert_eq!(p.send(&mut q, &[4]), Ok(SendResult::Sent));
    assert_eq!(p.send(&mut q, &[5]), Ok(SendResult::Blocked));
    p.w.s.with_bus(|b| {
        p.peer.acknowledge(b);
        let (first, _) = p.peer.take(b).unwrap();
        p.peer.release(b, first);
    });
    assert_eq!(p.send(&mut q, &[1; (N - 1) * BLOCK]), Ok(SendResult::Sent));
    p.offer(9);
    assert_eq!(p.send(&mut q, &[2]), Ok(SendResult::Reset));
    assert_eq!(
        p.w.s.with_bus(|b| p.peer.local(b)),
        [(0xff00_ff01, 9), (0xff00_ff02, 9)]
    );
    assert_eq!(p.send(&mut q, &[3; (N - 1) * BLOCK]), Ok(SendResult::Sent));
    p.offer(10);
    assert_eq!(p.receive(&mut q, &mut []), Ok(Receive::Reset));
    assert_eq!(p.receive(&mut q, &mut []), Ok(Receive::Empty));
    p.w.c.stop(&p.w.s, p.w.mem.memory().unwrap()).unwrap();
    assert_eq!(p.send(&mut q, &[4]), Err(Error::Invalid(Invalid::State)));
    q.close(&p.w.s, p.w.mem.memory().unwrap()).unwrap();
}

proptest! {
    #[test]
    fn malformed_frames_never_cross_the_payload(first in prop_oneof![0u16..10,any::<u16>()],count in prop_oneof![0u16..10,any::<u16>()]){
        let mut p=Pair::new();p.offer(1);
        let mut slots=[Slot::EMPTY;N];
        let mut q=p.open(&mut slots).unwrap();
        p.w.s.with_bus(|b|p.peer.inject(b,first,count));
        let mut dst=[0x55;N*BLOCK];
        let expected=if count!=0&& usize::from(first)+usize::from(count)<=N{
            Ok(Receive::Message(usize::from(count)*BLOCK))
        }else{Err(Error::Device(Fault::Queue))};
        prop_assert_eq!(p.receive(&mut q,&mut dst),expected);
        if expected.is_err(){
            prop_assert_eq!(dst,[0x55;N*BLOCK]);
            prop_assert!(p.w.s.with_bus(|b|p.peer.returned(b)).is_none());
        }
    }
}

#[test]
fn wrong_version_and_malformed_cursors_fail_closed() {
    let mut p = Pair::new();
    p.offer(1);
    let addr = p.item.bus_addr();
    let mut scratch = [Slot::EMPTY; N];
    p.w.s.with_bus(|b| b.write(addr.offset(1), &[2]));
    assert!(matches!(
        p.open(&mut scratch),
        Err(Error::Device(Fault::Queue))
    ));
    p.offer(1);
    let mut q = p.open(&mut scratch).unwrap();
    let consumer = addr.offset((8 + N * BLOCK + 16 + N * 4) as u64);
    let producer = addr.offset((SIZE / 2 + 8 + N * BLOCK) as u64);
    let before = p.word();
    for index in [N as u32, u32::MAX] {
        for at in [8, 12] {
            p.w.s
                .with_bus(|b| b.write_u32_le(consumer.offset(at), index));
            assert_eq!(p.send(&mut q, &[1]), Err(Error::Device(Fault::Queue)));
            assert_eq!(p.word(), before);
            p.w.s.with_bus(|b| b.write_u32_le(consumer.offset(at), 0));
        }
        p.w.s
            .with_bus(|b| b.write_u32_le(producer.offset(8), index));
        assert_eq!(p.receive(&mut q, &mut []), Err(Error::Device(Fault::Queue)));
    }
    p.w.s.with_bus(|b| b.write_u32_le(consumer, 0));
    assert_eq!(p.send(&mut q, &[2]), Err(Error::Device(Fault::Offline)));
    assert_eq!(p.word(), before);
}

#[test]
fn stale_owner_cannot_close_a_reopened_queue() {
    let mut p = Pair::new();
    p.offer(1);
    let mut slots = [Slot::EMPTY; N];
    let mut other = [Slot::EMPTY; N];
    let mut stale = p.open(&mut slots).unwrap();
    let mut current = p.open(&mut other).unwrap();
    assert_eq!(p.send(&mut stale, &[4]), Err(Error::Device(Fault::Queue)));
    assert_eq!(
        stale.close(&p.w.s, p.w.mem.memory().unwrap()),
        Err(Error::Device(Fault::Queue))
    );
    p.w.s.with_bus(|b| p.peer.acknowledge(b));
    assert_eq!(p.send(&mut current, &[5]), Ok(SendResult::Sent));
    assert_eq!(p.w.s.with_bus(|b| p.peer.take(b)).unwrap().1[0], 5);
}
