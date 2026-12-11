//! Virtqueues against the model's device side: split and packed, wrap,
//! indirect descriptors, event-index suppression and interrupt
//! suppression under random kick/poll/tick interleavings, kick counting
//! against the device's policy.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};

use proptest::prelude::*;
use sim::trace::fences;
use virtio::blk::wire::OutHdr;
use virtio::blk::{ReqBuf, Request};
use virtio::features::Features;
use virtio::ring::{AddError, QueueOptions, Virtqueue};
use virtio_model::{Backend, KickPolicy, ModelConfig};

/// A blk world where the test owns the queue type: a flush request is one
/// out header and one in status byte, so every chain is two descriptors
/// (or one indirect).
struct Ring<Q: Virtqueue<u32>> {
    sim: S,
    ctrl: Ctrl,
    vq: Q,
    hdrs: Dma,
}

fn flush_segments(hdrs: &mut Dma, token: u32) -> (Segment, Segment) {
    let area = ReqBuf {
        offset: (token as usize % 128) * ReqBuf::LEN,
    };
    area.stage(hdrs, &Request::Flush.header(0)).unwrap()
}

impl<Q: Virtqueue<u32>> Ring<Q> {
    fn add(&mut self, token: u32) -> Result<(), AddError> {
        let (h, s) = flush_segments(&mut self.hdrs, token);
        self.vq.add(&self.sim, &[h], &[s], token).map(|_| ())
    }
    fn drain(&mut self) -> Vec<u32> {
        let mut v = Vec::new();
        while let Some(u) = self.vq.poll_used(&self.sim) {
            assert_eq!(u.len, 1, "flush writes the status byte");
            v.push(u.token);
        }
        v
    }
    fn notifies(&self) -> usize {
        count_writes(&self.sim.trace(), self.vq_notify_offset())
    }
    fn vq_notify_offset(&self) -> usize {
        virtio_model::NOTIFY_OFF + virtio_model::NOTIFY_MULT as usize * self.vq.index() as usize
    }
}

fn split_world(cfg: ModelConfig, size: u16, indirect: bool) -> Ring<SplitQ> {
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let mut opts = QueueOptions::from_features(ctrl.features());
    opts.indirect = indirect;
    let mut vq = split_queue_with(&sim, &ctrl, 0, size, opts);
    if indirect {
        let pool = sim.alloc(virtio::ring::split::IndirectPool::<Dma>::size(size, 4), 16);
        vq.set_indirect(pool, 4).unwrap();
    }
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let hdrs = sim.alloc(128 * ReqBuf::LEN, 64);
    sim.clear_trace();
    Ring {
        sim,
        ctrl,
        vq,
        hdrs,
    }
}

fn packed_world(cfg: ModelConfig, size: u16, indirect: bool) -> Ring<PackedQ> {
    let (sim, mut ctrl) = world_packed(cfg);
    let f = bring_up(&sim, &mut ctrl, Backend::Blk);
    assert!(f.contains(Features::RING_PACKED));
    let mut opts = QueueOptions::from_features(ctrl.features());
    opts.indirect = indirect;
    let mut vq = packed_queue_with(&sim, &ctrl, 0, size, opts);
    if indirect {
        let pool = sim.alloc(virtio::ring::packed::IndirectPool::<Dma>::size(size, 4), 16);
        vq.set_indirect(pool, 4).unwrap();
    }
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let hdrs = sim.alloc(128 * ReqBuf::LEN, 64);
    assert!(sim.with_device(|m, _| m.packed()));
    sim.clear_trace();
    Ring {
        sim,
        ctrl,
        vq,
        hdrs,
    }
}

fn roundtrips_many_times<Q: Virtqueue<u32>>(
    r: &mut Ring<Q>,
    size: u16,
    batches: u32,
    indirect: bool,
) {
    let per_chain = if indirect { 1 } else { 2 };
    let mut next = 0u32;
    for _ in 0..batches {
        let mut added = Vec::new();
        while r.vq.free() >= per_chain {
            match r.add(next) {
                Ok(()) => {
                    added.push(next);
                    next += 1;
                }
                Err(AddError::Full { .. }) => break,
                Err(e) => panic!("{e:?}"),
            }
        }
        assert_ne!(added.len(), 0);
        r.vq.kick(&r.sim);
        r.sim.tick();
        let got = r.drain();
        assert_eq!(got, added, "used in order, once each");
        assert_eq!(r.vq.free(), size);
    }
    assert!(
        next >= 2 * u32::from(size),
        "the ring wrapped several times: {next} chains"
    );
}

#[test]
fn split_wraps_and_stays_in_order() {
    let mut r = split_world(ModelConfig::blk(), 8, false);
    roundtrips_many_times(&mut r, 8, 40, false);
    assert_eq!(r.sim.with_device(|m, _| m.queue(0)).completed, 40 * 4);
}

#[test]
fn split_indirect_wraps() {
    let mut r = split_world(ModelConfig::blk(), 8, true);
    assert!(r.vq.has_indirect());
    roundtrips_many_times(&mut r, 8, 20, true);
    // Every chain was one descriptor (indirect): 8 per batch.
    assert_eq!(r.sim.with_device(|m, _| m.queue(0)).completed, 20 * 8);
}

#[test]
fn packed_wraps_and_stays_in_order() {
    let mut r = packed_world(ModelConfig::blk(), 8, false);
    roundtrips_many_times(&mut r, 8, 40, false);
    assert_eq!(r.sim.with_device(|m, _| m.queue(0)).completed, 40 * 4);
}

#[test]
fn packed_indirect_wraps() {
    let mut r = packed_world(ModelConfig::blk(), 8, true);
    roundtrips_many_times(&mut r, 8, 20, true);
    assert_eq!(r.sim.with_device(|m, _| m.queue(0)).completed, 20 * 8);
}

#[test]
fn odd_size_chains_cross_the_packed_wrap_boundary() {
    // Three-descriptor chains on an 8-slot ring land on every boundary.
    let mut r = packed_world(ModelConfig::blk(), 8, false);
    let mut next = 0u32;
    for round in 0..30 {
        let mut added = Vec::new();
        while r.vq.free() >= 3 {
            let area = ReqBuf {
                offset: (next as usize % 128) * ReqBuf::LEN,
            };
            let (h, s) = area
                .stage(
                    &mut r.hdrs,
                    &OutHdr {
                        type_: 4,
                        ioprio: 0,
                        sector: 0,
                    },
                )
                .unwrap();
            // Flush with an extra (ignored by the model: it is an in-buffer
            // the device may fill) chunk: 3 descriptors.
            let extra = Segment::new(h.addr, 1);
            r.vq.add(&r.sim, &[h], &[extra, s], next).unwrap();
            added.push(next);
            next += 1;
        }
        r.vq.kick(&r.sim);
        r.sim.tick();
        let got: Vec<u32> =
            core::iter::from_fn(|| r.vq.poll_used(&r.sim).map(|u| u.token)).collect();
        assert_eq!(got, added, "round {round}");
    }
}

#[test]
fn kick_suppression_follows_the_device_split_and_packed() {
    for packed in [false, true] {
        // Notify policy: the device wants every kick.
        let mut cfg = ModelConfig::blk();
        cfg.kick_policy = KickPolicy::Notify;
        let (n_notify, n_poll, n_batch) = if packed {
            let mut r = packed_world(cfg.clone(), 16, false);
            for t in 0..5 {
                r.add(t).unwrap();
                assert!(r.vq.kick(&r.sim), "device asks for every kick");
                r.sim.tick();
                r.drain();
            }
            let a = r.notifies();
            // Poll policy: the device never wants a kick once it said so.
            cfg.kick_policy = KickPolicy::Poll;
            let mut r = packed_world(cfg.clone(), 16, false);
            r.add(0).unwrap();
            r.vq.kick(&r.sim); // first: device has not published DISABLE yet
            r.sim.tick();
            r.drain();
            let before = r.notifies();
            for t in 1..6 {
                r.add(t).unwrap();
                assert!(!r.vq.kick(&r.sim), "device said DISABLE");
                r.sim.tick();
                assert_eq!(r.drain(), [t]);
            }
            let b = r.notifies() - before;
            // Batch(4) with EVENT_IDX: one kick per four chains.
            cfg.kick_policy = KickPolicy::Batch(4);
            let mut r = packed_world(cfg, 32, false);
            r.add(0).unwrap();
            r.vq.kick(&r.sim);
            r.sim.tick();
            r.drain();
            let before = r.notifies();
            let mut kicks = 0;
            // No ticks in between: a polling device would run ahead of the
            // event index; this measures the kicks the index alone demands.
            for t in 1..=12 {
                r.add(t).unwrap();
                if r.vq.kick(&r.sim) {
                    kicks += 1;
                }
            }
            r.sim.tick();
            assert_eq!(r.drain(), (1..=12).collect::<Vec<u32>>());
            (a, b, (r.notifies() - before, kicks))
        } else {
            let mut r = split_world(cfg.clone(), 16, false);
            for t in 0..5 {
                r.add(t).unwrap();
                assert!(r.vq.kick(&r.sim));
                r.sim.tick();
                r.drain();
            }
            let a = r.notifies();
            cfg.kick_policy = KickPolicy::Poll;
            let mut r = split_world(cfg.clone(), 16, false);
            r.add(0).unwrap();
            r.vq.kick(&r.sim);
            r.sim.tick();
            r.drain();
            let before = r.notifies();
            for t in 1..6 {
                r.add(t).unwrap();
                assert!(!r.vq.kick(&r.sim), "avail_event points away");
                r.sim.tick();
                assert_eq!(r.drain(), [t]);
            }
            let b = r.notifies() - before;
            cfg.kick_policy = KickPolicy::Batch(4);
            let mut r = split_world(cfg, 32, false);
            r.add(0).unwrap();
            r.vq.kick(&r.sim);
            r.sim.tick();
            r.drain();
            let before = r.notifies();
            let mut kicks = 0;
            // No ticks in between: a polling device would run ahead of the
            // event index; this measures the kicks the index alone demands.
            for t in 1..=12 {
                r.add(t).unwrap();
                if r.vq.kick(&r.sim) {
                    kicks += 1;
                }
            }
            r.sim.tick();
            assert_eq!(r.drain(), (1..=12).collect::<Vec<u32>>());
            (a, b, (r.notifies() - before, kicks))
        };
        assert_eq!(n_notify, 5, "packed={packed}");
        assert_eq!(n_poll, 0, "packed={packed}");
        assert_eq!(n_batch.0, n_batch.1, "every true kick is one store");
        // Split counts chains (avail entries), packed counts descriptors:
        // two per chain here, so the batch of 4 is two chains.
        assert_eq!(
            n_batch.1,
            if packed { 6 } else { 3 },
            "12 chains in batches of 4 (packed={packed})"
        );
    }
}

#[test]
fn interrupt_suppression_split_and_packed() {
    for packed in [false, true] {
        let cfg = ModelConfig::blk();
        if packed {
            let mut r = packed_world(cfg, 8, false);
            interrupt_suppression(&mut r);
        } else {
            let mut r = split_world(cfg, 8, false);
            interrupt_suppression(&mut r);
        }
    }
}

fn interrupt_suppression<Q: Virtqueue<u32>>(r: &mut Ring<Q>) {
    let irq = |r: &Ring<Q>| {
        !r.sim.asserted_vectors().is_empty() || r.sim.with_device(|m, _| m.isr().0 & 1 != 0)
    };
    let ack = |r: &Ring<Q>| {
        r.ctrl.irq_handle().take_irq();
        r.sim.with_device(|m, _| m.clear_vectors());
    };
    // A first disable/enable cycle puts the suppression structures in the
    // EVENT_IDX form (DESC / used_event), as a NAPI driver reaches after its
    // first interrupt. Before it a packed queue advertises plain ENABLE, and
    // Linux's event_triggered shortcut skips the first disable write, so one
    // spurious interrupt is possible there (and accepted).
    r.vq.disable_callbacks();
    assert!(r.vq.enable_callbacks(&r.sim));
    r.add(1).unwrap();
    r.vq.kick(&r.sim);
    r.sim.tick();
    assert!(irq(r));
    assert!(r.vq.on_interrupt());
    ack(r);
    // What a NAPI poll does: disable first, then drain. (Disabling after
    // draining leaves a stale used_event behind, which Linux accepts as a
    // possible spurious interrupt.)
    r.vq.disable_callbacks();
    assert_eq!(r.drain(), [1]);
    // Disabled: no interrupt for the next completion.
    r.add(2).unwrap();
    r.vq.kick(&r.sim);
    r.sim.tick();
    assert!(!irq(r), "callbacks disabled");
    // enable_callbacks sees the pending completion: returns false.
    assert!(!r.vq.enable_callbacks(&r.sim));
    assert_eq!(r.drain(), [2]);
    assert!(r.vq.enable_callbacks(&r.sim), "nothing pending now");
    // Delayed: with 4 in flight, the event is 3 chains ahead.
    r.vq.disable_callbacks();
    for t in 3..7 {
        r.add(t).unwrap();
    }
    assert!(r.vq.enable_callbacks_delayed(&r.sim));
    r.vq.kick(&r.sim);
    r.sim.tick();
    // The device completes all four at once; the event index was crossed.
    assert!(irq(r));
    ack(r);
    assert_eq!(r.drain(), [3, 4, 5, 6]);
}

#[derive(Debug, Clone)]
enum Op {
    Add,
    Kick,
    Tick,
    Poll,
    Disable,
    Enable,
}

fn ops() -> impl Strategy<Value = Vec<Op>> {
    prop::collection::vec(
        prop_oneof![
            4 => Just(Op::Add),
            2 => Just(Op::Kick),
            2 => Just(Op::Tick),
            3 => Just(Op::Poll),
            1 => Just(Op::Disable),
            1 => Just(Op::Enable),
        ],
        1..120,
    )
}

fn random_interleaving<Q: Virtqueue<u32>>(
    r: &mut Ring<Q>,
    ops: &[Op],
    size: u16,
) -> Result<(), TestCaseError> {
    let mut next = 0u32;
    let mut outstanding: std::collections::VecDeque<u32> = std::collections::VecDeque::new();
    for op in ops {
        match op {
            Op::Add => match r.add(next) {
                Ok(()) => {
                    outstanding.push_back(next);
                    next += 1;
                }
                Err(AddError::Full { .. }) => {}
                Err(e) => return Err(TestCaseError::fail(format!("{e:?}"))),
            },
            Op::Kick => {
                r.vq.kick(&r.sim);
            }
            Op::Tick => r.sim.tick(),
            Op::Poll => {
                if let Some(u) = r.vq.poll_used(&r.sim) {
                    prop_assert_eq!(Some(u.token), outstanding.pop_front());
                }
            }
            Op::Disable => r.vq.disable_callbacks(),
            Op::Enable => {
                let _ = r.vq.enable_callbacks(&r.sim);
            }
        }
        prop_assert!(r.vq.fault().is_none());
        prop_assert!(r.vq.free() <= size);
    }
    // Settle: kick, tick, drain everything.
    r.vq.kick(&r.sim);
    r.sim.tick();
    while let Some(u) = r.vq.poll_used(&r.sim) {
        prop_assert_eq!(Some(u.token), outstanding.pop_front());
    }
    prop_assert!(outstanding.is_empty(), "every added chain came back");
    prop_assert_eq!(r.vq.free(), size);
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

    /// Split ring with EVENT_IDX under the batching device: no chain is
    /// lost or duplicated, order is kept, whatever the interleaving of
    /// adds, kicks, ticks, polls and callback toggles.
    #[test]
    fn split_event_idx_random_interleavings(ops in ops(), size_log in 2u32..5, batch in 1u16..5) {
        let size = 1u16 << size_log;
        let mut cfg = ModelConfig::blk();
        cfg.kick_policy = KickPolicy::Batch(batch);
        let mut r = split_world(cfg, size, false);
        random_interleaving(&mut r, &ops, size)?;
    }

    #[test]
    fn packed_event_idx_random_interleavings(ops in ops(), size_log in 2u32..5, batch in 1u16..5) {
        let size = 1u16 << size_log;
        let mut cfg = ModelConfig::blk();
        cfg.kick_policy = KickPolicy::Batch(batch);
        let mut r = packed_world(cfg, size, false);
        random_interleaving(&mut r, &ops, size)?;
    }

    /// Without EVENT_IDX (flags only), split and packed, indirect or not.
    #[test]
    fn flags_only_random_interleavings(ops in ops(), size_log in 2u32..5, packed: bool, indirect: bool) {
        let size = 1u16 << size_log;
        let mut cfg = ModelConfig::blk();
        cfg.device_features = cfg.device_features.without(Features::RING_EVENT_IDX);
        if packed {
            let mut r = packed_world(cfg, size, indirect);
            prop_assert!(!r.vq.options().event_idx);
            random_interleaving(&mut r, &ops, size)?;
        } else {
            let mut r = split_world(cfg, size, indirect);
            prop_assert!(!r.vq.options().event_idx);
            random_interleaving(&mut r, &ops, size)?;
        }
    }
}

#[test]
fn notification_data_and_order_platform() {
    // The model offers NOTIFICATION_DATA: notifies are 32-bit stores.
    let r = {
        let mut r = split_world(ModelConfig::blk(), 8, false);
        assert!(r.ctrl.features().contains(Features::NOTIFICATION_DATA));
        r.add(1).unwrap();
        r.vq.kick(&r.sim);
        r
    };
    let off = r.vq_notify_offset();
    let writes = sim::trace::writes(&r.sim.trace(), off);
    assert_eq!(writes[0], (sim::Width::W32, 1 << 16), "{writes:?}");
    // ORDER_PLATFORM makes every barrier Full.
    let mut cfg = ModelConfig::blk();
    cfg.device_features |= Features::ORDER_PLATFORM;
    let mut r = split_world(cfg, 8, false);
    assert!(r.vq.options().order_platform);
    r.add(1).unwrap();
    r.vq.kick(&r.sim);
    r.sim.tick();
    r.drain();
    let t = r.sim.trace();
    let fences: Vec<_> = fences(&t).map(|(_, f)| f).collect();
    assert_ne!(fences.len(), 0);
    assert!(fences.iter().all(|f| *f == hw::Fence::Full), "{fences:?}");
}

#[test]
fn ring_memory_is_zeroed_and_reset_restores() {
    let mut r = split_world(ModelConfig::blk(), 8, false);
    r.add(1).unwrap();
    r.vq.kick(&r.sim);
    r.sim.tick();
    assert!(r.vq.has_used());
    r.vq.reset();
    assert!(!r.vq.has_used());
    assert_eq!(r.vq.free(), 8);
    let total = r.vq.layout().total;
    let mut b = vec![0xffu8; total];
    r.vq.buffer().read_bytes(0, &mut b);
    assert!(b.iter().all(|x| *x == 0));
}

/// Batches with the interrupt-suppression calls a driver makes around
/// them (`virtqueue_disable_cb`, `virtqueue_enable_cb`,
/// `virtqueue_enable_cb_delayed`), wrapping the ring several times.
fn suppression_rounds<Q: Virtqueue<u32>>(r: &mut Ring<Q>, per_chain: u16) {
    let mut next = 0u32;
    for round in 0..12 {
        r.vq.disable_callbacks();
        while r.vq.free() >= per_chain {
            r.add(next).unwrap();
            next += 1;
        }
        r.vq.kick(&r.sim);
        r.sim.tick();
        let _ = r.vq.has_used();
        if round % 2 == 0 {
            while !r.vq.enable_callbacks(&r.sim) {
                r.drain();
            }
        } else {
            r.vq.enable_callbacks_delayed(&r.sim);
        }
        r.drain();
        let _ = r.vq.on_interrupt();
    }
}

/// `probe`'s auditors over the data path of both ring formats, with and
/// without indirect descriptors and event indices: every avail publish is
/// fenced before its notify, every used entry is read after a read fence
/// and synced, every suppression write is ordered where it must be.
#[test]
fn ring_data_paths_pass_the_fence_and_sync_audits() {
    for event_idx in [true, false] {
        let mut cfg = ModelConfig::blk();
        if !event_idx {
            cfg.device_features = cfg.device_features.without(Features::RING_EVENT_IDX);
        }
        for indirect in [false, true] {
            let per = if indirect { 1 } else { 2 };
            let mut r = split_world(cfg.clone(), 8, indirect);
            assert_eq!(r.vq.options().event_idx, event_idx);
            suppression_rounds(&mut r, per);
            assert_audits_clean(&r.sim, modern_map(&r.sim));
            let mut r = packed_world(cfg.clone(), 8, indirect);
            suppression_rounds(&mut r, per);
            assert_audits_clean(&r.sim, modern_map(&r.sim));
        }
    }
}
