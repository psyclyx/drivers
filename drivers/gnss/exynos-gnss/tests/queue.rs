//! Queue backpressure, retained input, cancellation and replay control.
mod common;
use common::*;
use exynos_gnss::{BLOCK, Error, Fault, Invalid, Pump, Queue, State, Tx};
use exynos_gnss_model::Fault as Inject;
use hw::{
    Diag, Kind, Sleep,
    time::{ms, us},
    wait,
};
use ipc::{Packet, Stream};
use proptest::prelude::*;
use spi::{Client, Spi, Transfer, Word, Words};
use spi_model::SimSpi;

macro_rules! queue {
    ($q:ident,$size:expr,$slots:expr) => {
        let mut tx = [0; $size];
        let mut rx = [0; $size * $slots];
        let mut lengths = [0xffff; $slots];
        let mut $q = Queue::new(&mut tx, &mut rx, &mut lengths).unwrap();
    };
}
#[test]
fn reserve_before_exchange() {
    let (h, mut s, mut g, mut c) = up();
    queue!(queue, BLOCK, 2);
    g.deliver(&[12; BLOCK]);
    g.reply(&[9, 8, 7, 6]);
    assert!(queue.try_send(&[33, 1]).unwrap());
    assert!(!queue.try_send(&[7]).unwrap());
    assert_eq!(queue.occupancy().unwrap().writable, 0);
    assert_eq!(
        h.run(queue.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Exchange {
            sent: 2,
            received: 4
        })
    );
    assert_eq!(
        h.run(queue.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Received(BLOCK))
    );
    assert!(queue.try_send(&[99]).unwrap());
    assert_eq!(
        h.run(queue.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Full)
    );
    assert_eq!(s.bus.messages.len(), 2);
    assert_eq!(queue.queued(), 2);
    assert_eq!(queue.next_len(), Some(4));
    assert_eq!(queue.try_recv(&mut [0; 3]), Err(Invalid::Buffer(4).into()));
    assert_eq!(queue.occupancy().unwrap().readable, BLOCK + 4);
    assert_eq!(queue.try_read(&mut []), Ok(0));
    let mut bytes = [0; 7];
    assert_eq!(queue.try_read(&mut bytes), Ok(7));
    assert_eq!(bytes, [9, 8, 7, 6, 12, 12, 12]);
    assert_eq!(queue.queued(), 1);
    assert_eq!(queue.next_len(), Some(BLOCK - 3));
    assert_eq!(
        h.run(queue.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Exchange {
            sent: 1,
            received: 4
        })
    );
    let mut packet = [0xff; BLOCK];
    assert_eq!(queue.try_recv(&mut packet), Ok(Some(BLOCK - 3)));
    assert_eq!(packet[..BLOCK - 3], [12; BLOCK - 3]);
    assert_eq!(packet[BLOCK - 3..], [0xff; 3]);
    assert_eq!(queue.try_recv(&mut packet), Ok(Some(4)));
    assert_eq!(packet[..4], [0; 4]);
    assert_eq!(queue.try_recv(&mut packet), Ok(None));
    assert_eq!(
        h.run(queue.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Idle)
    );
    assert_eq!(g.errors(), 0);
}
#[test]
fn timeout_is_retryable_partial_spi_requires_resolution() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, BLOCK, 1);
    assert!(q.try_send(&[3; 5]).unwrap());
    g.inject(Inject::Ready(Some(false)));
    assert!(matches!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Error::Timeout { .. })
    ));
    assert!(!q.uncertain());
    assert_eq!(q.queued(), 0);
    g.inject(Inject::Ready(None));
    s.inject(spi_model::Fault::FailAfter(2));
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Fault::Spi(Kind::Device).into())
    );
    assert!(q.uncertain());
    assert_eq!(q.reset(), Err(Invalid::Uncertain.into()));
    assert_eq!(q.pending_tx(), &[3; 5]);
    c.recover(&mut g, &h).unwrap();
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Invalid::Uncertain.into())
    );
    assert_eq!(s.bus.messages.len(), 1);
    q.resolve_tx(true).unwrap();
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Exchange {
            sent: 5,
            received: 8
        })
    );
    assert_eq!(q.pending_tx().len(), 0);
    assert_eq!(q.resolve_tx(false), Err(Invalid::State.into()));
}
#[test]
fn failure_after_tx_publishes_reply() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, BLOCK, 2);
    assert!(q.try_send(&[1]).unwrap());
    g.reply(&[4; 4]);
    g.inject(Inject::Release);
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Fault::Gpio(Kind::Device).into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.progress().tx, Tx::Complete);
    assert!(g.host());
    c.recover(&mut g, &h).unwrap();
    assert!(!q.uncertain());
    assert_eq!(q.pending_tx().len(), 0);
    assert_eq!(q.queued(), 1);
    assert_eq!(h.run(q.pump(&mut c, &mut s, &mut g, &h)), Ok(Pump::Idle));
    let mut reply = [0; 4];
    assert_eq!(q.try_recv(&mut reply), Ok(Some(4)));
    assert_eq!(reply, [4; 4]);
}
struct Delayed {
    bus: SimSpi,
    after: usize,
}
impl Spi for Delayed {
    type Error = Kind;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Kind>> {
        self.bus.transfer(h, client, ops)
    }
}
impl Words for Delayed {
    async fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        if self.after == 0 {
            wait::delay(h, ms(2)).await;
        } else {
            self.after -= 1;
        }
        self.bus.transfer_words(h, client, word, ops).await
    }
}
#[test]
fn cancelled_worker_retains_only_complete_blocks() {
    let (h, bus, mut g, mut c) = up();
    let mut s = Delayed { bus, after: 1 };
    queue!(q, 2 * BLOCK, 2);
    g.deliver(&[0x54; 2 * BLOCK]);
    assert_eq!(
        h.run_within(us(400), q.pump(&mut c, &mut s, &mut g, &h)),
        None
    );
    assert_eq!(c.state(), State::Receiving);
    assert_eq!(q.next_len(), Some(BLOCK));
    let mut bytes = [0; 2 * BLOCK];
    assert_eq!(q.try_read(&mut bytes), Ok(BLOCK));
    assert_eq!(bytes[..BLOCK], [0x54; BLOCK]);
    assert!(c.recover(&mut g, &h).unwrap());
    assert_eq!(q.try_write(&[1, 2, 3]), Ok(3));
    assert_eq!(
        h.run_within(us(400), q.pump(&mut c, &mut s, &mut g, &h)),
        None
    );
    assert_eq!(c.state(), State::Transmitting);
    assert!(q.uncertain());
    assert_eq!(q.queued(), 0);
    c.recover(&mut g, &h).unwrap();
    q.resolve_tx(false).unwrap();
    assert_eq!(q.pending_tx().len(), 0);
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Received(BLOCK))
    );
    assert_eq!(q.next_len(), Some(BLOCK));
}
#[test]
fn queue_capacity_checks() {
    for (tx, rx, slots) in [
        (0, 64, 1),
        (1, 63, 1),
        (65, 131, 2),
        (256, 256, 0),
        (4097, 8192, 1),
        (1, 65536, 1025),
    ] {
        assert!(matches!(
            Queue::new(&mut vec![0; tx], &mut vec![0; rx], &mut vec![0; slots]),
            Err(Error::Invalid(Invalid::Queue))
        ));
    }
    queue!(q, BLOCK, 1);
    assert_eq!(q.try_send(&[]), Err(Invalid::Length(0).into()));
    assert_eq!(q.try_send(&[0; 65]), Err(Invalid::Length(65).into()));
    assert_eq!(q.try_write(&[77; 80]), Ok(BLOCK));
    assert_eq!(q.pending_tx(), [77; BLOCK]);
    assert_eq!(q.try_write(&[11; 20]), Ok(0));
    assert_eq!(q.pending_tx(), [77; BLOCK]);
}
proptest! {
    #[test]
    fn short_reads_keep_the_suffix(cuts in proptest::collection::vec(1usize..=130,1..=24)){
        let(h,mut s,mut g,mut c)=up();
        queue!(q,BLOCK,3);
        let expected:[u8;BLOCK*3]=core::array::from_fn(|i|i as u8);
        g.deliver(&expected);
        for _ in 0..3{
            prop_assert_eq!(h.run(q.pump(&mut c,&mut s,&mut g,&h)),Ok(Pump::Received(BLOCK)));
        }
        let mut got=Vec::new();
        for n in cuts.into_iter().chain([expected.len()]){
            let mut dst=vec![0;n];
            let bytes=q.try_read(&mut dst).unwrap();
            got.extend_from_slice(&dst[..bytes]);
            prop_assert_eq!(q.occupancy().unwrap().readable,expected.len()-got.len());
        }
        prop_assert_eq!(got.as_slice(),expected);
        prop_assert_eq!(q.queued(),0);
    }
}

#[test]
fn split_writer_early_irq_and_cancel() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, BLOCK, 1);
    let handle = c.irq_handle();
    assert!(matches!(
        q.request(&mut c, &mut g, &h),
        Err(Error::Invalid(Invalid::State))
    ));
    assert!(q.try_send(&[18, 53]).unwrap());
    assert_eq!(q.suspend(&mut c, &g, &h), Err(Invalid::Pending.into()));
    let request = q.request(&mut c, &mut g, &h).unwrap();
    assert_eq!(request.deadline(), Some(h.now().saturating_add(ms(2))));
    assert!(g.host());
    assert_eq!(request.cancel(&mut g, &h), Ok(false));
    assert!(!g.host());
    assert_eq!(q.pending_tx(), [18, 53]);
    g.reply(&[4, 3, 2, 1]);
    let mut request = q.request(&mut c, &mut g, &h).unwrap();
    let irq = handle.take_irq(&g).unwrap().unwrap().at(h.now());
    g.inject(Inject::Ready(Some(false)));
    h.advance(ms(3));
    request.on_irq(irq);
    assert_eq!(
        h.run(request.finish(&mut s, &mut g, &h)),
        Ok(Pump::Exchange {
            sent: 2,
            received: 4
        })
    );
    assert_eq!(s.bus.messages, [(SPI.cs, vec![18, 53, 0, 0])]);
    assert!(!q.uncertain());
    assert!(matches!(
        q.request(&mut c, &mut g, &h),
        Err(Error::Invalid(Invalid::Full))
    ));
    assert_eq!(c.state(), State::Running);
    assert!(!g.host());
    assert_eq!(q.suspend(&mut c, &g, &h), Err(Invalid::Pending.into()));
    let mut got = [0; BLOCK];
    assert_eq!(q.try_recv(&mut got), Ok(Some(4)));
    assert_eq!(got[..4], [4, 3, 2, 1]);
    assert_eq!(q.suspend(&mut c, &g, &h), Err(Invalid::Pending.into()));
    assert!(c.wake_active(h.now()));
    h.advance(ms(500));
    assert!(!c.wake_active(h.now()));
    q.suspend(&mut c, &g, &h).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert!(!c.resume(&g, &h).unwrap());
}

#[test]
fn rejected_stale_irq_and_late_level() {
    for late in [false, true] {
        let (h, mut s, mut g, mut c) = up();
        queue!(q, BLOCK, 1);
        assert!(q.try_send(&[1, 2, 3]).unwrap());
        let irqs = c.irq_handle();
        let initial = h.now();
        h.advance(us(100));
        let mut request = q.request(&mut c, &mut g, &h).unwrap();
        h.advance(ms(3));
        let when = if late { h.now() } else { initial };
        request.on_irq(irqs.take_irq(&g).unwrap().unwrap().at(when));
        // The physical level is high but was first sampled outside the window.
        let outcome = h.run(request.finish(&mut s, &mut g, &h));
        assert!(matches!(outcome, Err(Error::Timeout { .. })));
        assert_eq!(s.bus.messages.len(), 0);
        assert!(!g.host());
        assert_eq!(q.pending_tx(), [1, 2, 3]);
        assert!(!q.uncertain());
        assert_eq!(q.queued(), 0);
    }
}

#[test]
fn abandoned_split_write_is_not_a_delivery() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, BLOCK, 2);
    assert!(q.try_send(&[5]).unwrap());
    {
        let request = q.request(&mut c, &mut g, &h).unwrap();
        assert!(request.deadline().is_some());
    }
    assert!(g.host());
    assert_eq!(c.state(), State::Requesting);
    assert!(!q.uncertain());
    assert_eq!(q.queued(), 0);
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Invalid::State.into())
    );
    assert!(!c.recover(&mut g, &h).unwrap());
    let request = q.request(&mut c, &mut g, &h).unwrap();
    s.inject(spi_model::Fault::FailAfter(2));
    assert!(h.run(request.finish(&mut s, &mut g, &h)).is_err());
    assert!(q.uncertain());
    assert_eq!(q.pending_tx(), [5]);
    assert_eq!(q.queued(), 0);
    assert!(!c.recover(&mut g, &h).unwrap());
    q.resolve_tx(false).unwrap();
    assert_eq!(h.run(q.pump(&mut c, &mut s, &mut g, &h)), Ok(Pump::Idle));
    assert_eq!(s.bus.messages.len(), 1);
}

#[test]
fn preempt_at_complete_blocks_and_resume() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, 4 * BLOCK, 3);
    let rx: [u8; 4 * BLOCK] = core::array::from_fn(|i| i as u8);
    g.deliver(&rx);
    let mut checks = Vec::new();
    assert_eq!(
        h.run(q.pump_while(&mut c, &mut s, &mut g, &h, |done| {
            checks.push(done);
            done < 2 * BLOCK
        })),
        Ok(Pump::Received(2 * BLOCK))
    );
    assert_eq!(checks, [BLOCK, 2 * BLOCK]);
    assert!(c.available(&g).unwrap());
    assert!(q.try_send(&[0xe3]).unwrap());
    g.reply(&[1, 4, 5, 8]);
    assert_eq!(
        h.run(q.pump_while(&mut c, &mut s, &mut g, &h, |_| panic!())),
        Ok(Pump::Exchange {
            sent: 1,
            received: 4
        })
    );
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Received(2 * BLOCK))
    );
    assert_eq!(g.pulses(), 2);
    let mut got = [0; 4 * BLOCK + 4];
    assert_eq!(q.try_read(&mut got), Ok(got.len()));
    assert_eq!(got[..2 * BLOCK], rx[..2 * BLOCK]);
    assert_eq!(got[2 * BLOCK..2 * BLOCK + 4], [1, 4, 5, 8]);
    assert_eq!(got[2 * BLOCK + 4..], rx[2 * BLOCK..]);
    assert_eq!(g.errors(), 0);
}

#[test]
fn stale_queue_cannot_replay_to_restarted_receiver() {
    let (h, mut s, mut g, mut c) = up();
    queue!(q, BLOCK, 2);
    assert_eq!(Packet::generation(&q), None);
    q.bind(&c).unwrap();
    assert_eq!(Stream::generation(&q), Some(c.generation()));
    let mut client = ipc::Binding::new();
    assert!(client.bind(Packet::generation(&q)));
    g.deliver(&[7; BLOCK]);
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Received(BLOCK))
    );
    assert_eq!(q.try_read(&mut [0; 3]), Ok(3));
    assert_eq!(q.try_write(&[1, 2]), Ok(2));
    c.stop(&mut g, &h).unwrap();
    assert_eq!(q.bind(&c), Err(Invalid::State.into()));
    c.start(&mut g, &h).unwrap();
    assert!(!client.accepts(Some(c.generation())));
    assert_eq!(q.bind(&c), Err(Invalid::Stale.into()));
    assert_eq!(q.suspend(&mut c, &g, &h), Err(Invalid::Stale.into()));
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Err(Invalid::Stale.into())
    );
    assert!(matches!(
        q.request(&mut c, &mut g, &h),
        Err(Error::Invalid(Invalid::Stale))
    ));
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.bus.messages.len(), 1);
    assert_eq!(q.pending_tx(), &[1, 2]);
    assert_eq!(q.next_len(), Some(BLOCK - 3));
    assert!(client.accepts(q.generation()));
    q.reset().unwrap();
    assert_eq!(q.generation(), None);
    q.bind(&c).unwrap();
    assert_eq!(q.next_len(), None);
    assert_eq!(q.occupancy().unwrap().readable, 0);
    assert_eq!(q.pending_tx().len(), 0);
    assert!(!client.accepts(Stream::generation(&q)));
    assert_eq!(q.try_send(&[3]), Ok(true));
    g.reply(&[5, 4, 3, 2]);
    assert_eq!(
        h.run(q.pump(&mut c, &mut s, &mut g, &h)),
        Ok(Pump::Exchange {
            sent: 1,
            received: 4
        })
    );
    let mut reply = [0; 4];
    assert_eq!(q.try_recv(&mut reply), Ok(Some(4)));
    assert_eq!(reply, [5, 4, 3, 2]);
}
