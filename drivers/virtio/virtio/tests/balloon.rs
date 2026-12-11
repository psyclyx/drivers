//! virtio-balloon scenarios against the model: the `num_pages` target and
//! `towards_target()`, inflating and deflating through `tell_host()` the
//! way `fill_balloon()`/`leak_balloon()` loop, `actual`, the statistics
//! queue conversation, and faults.

mod common;

use common::*;
use proptest::prelude::*;
use virtio::balloon::wire::{
    ARRAY_PFNS_MAX, S_MEMFREE, S_MEMTOT, S_SWAP_IN, Stat, balloon_pfn, pages_per_page,
    set_page_pfns,
};
use virtio::balloon::{
    self, BalloonDevice, BalloonFeatures, DEFLATE_QUEUE, INFLATE_QUEUE, PFN_BUF_LEN, STATS_QUEUE,
    stats, tell_host,
};
use virtio::error::{Invalid, Wait};
use virtio::ring::{AddError, Virtqueue};
use virtio::{Config, Error, Isr};
use virtio_model::{Backend, Fault, ModelConfig};

/// Where the fake guest memory the balloon hands out starts.
const GUEST_BASE: u64 = 0x4000_0000;

/// A live balloon with inflate, deflate and (when negotiated) a primed
/// statistics queue.
struct BalloonWorld {
    sim: S,
    ctrl: Ctrl,
    dev: BalloonDevice,
    infl: SplitQ,
    defl: SplitQ,
    stq: Option<SplitQ>,
    pfn_buf: Dma,
    stat_buf: Dma,
    next: u32,
    /// Guest pages currently in the balloon, as bus addresses (the
    /// caller's `vb_dev_info` page list).
    pages: Vec<u64>,
    /// Next fresh guest page.
    next_page: u64,
}

fn sample_stats(round: u64) -> Vec<Stat> {
    vec![
        Stat::new(S_SWAP_IN, round),
        Stat::new(S_MEMFREE, 256 << 20),
        Stat::new(S_MEMTOT, 512 << 20),
    ]
}

impl BalloonWorld {
    fn new(cfg: ModelConfig, config: Option<&Config>, page_shift: u32) -> Self {
        let (sim, mut ctrl) = match config {
            Some(c) => world_with(cfg, *c),
            None => world(cfg),
        };
        bring_up(&sim, &mut ctrl, Backend::Balloon);
        let dev = BalloonDevice::identify(&ctrl, page_shift).expect("probe");
        let infl = split_queue(&sim, &ctrl, INFLATE_QUEUE, 16);
        let defl = split_queue(&sim, &ctrl, DEFLATE_QUEUE, 16);
        setup(&sim, &mut ctrl, &infl).unwrap();
        setup(&sim, &mut ctrl, &defl).unwrap();
        let mut live = vec![INFLATE_QUEUE, DEFLATE_QUEUE];
        let mut stat_buf = sim.alloc(stats::LEN, 64);
        let stq = dev.stats_queue().map(|i| {
            let mut q = split_queue(&sim, &ctrl, i, 4);
            setup(&sim, &mut ctrl, &q).unwrap();
            // init_vqs(): prime the stats queue before DRIVER_OK.
            stats::post(&mut q, &sim, &mut stat_buf, 0, &sample_stats(0), 0).unwrap();
            q.kick(&sim);
            live.push(i);
            q
        });
        go_live(&sim, &mut ctrl, &live);
        let pfn_buf = sim.alloc(PFN_BUF_LEN, 64);
        Self {
            sim,
            ctrl,
            dev,
            infl,
            defl,
            stq,
            pfn_buf,
            stat_buf,
            next: 1,
            pages: Vec::new(),
            next_page: GUEST_BASE,
        }
    }

    fn token(&mut self) -> u32 {
        self.next += 1;
        self.next
    }

    /// `fill_balloon(diff)`: up to one array of balloon PFNs per call.
    fn fill(&mut self, diff: u64) -> Result<u32, Error> {
        let shift = self.dev.page_shift();
        let per = pages_per_page(shift) as u64;
        let mut pfns = Vec::new();
        let mut added = Vec::new();
        while (pfns.len() as u64) < diff.min(ARRAY_PFNS_MAX as u64)
            && pfns.len() + per as usize <= ARRAY_PFNS_MAX
        {
            let addr = self.next_page;
            self.next_page += 1 << shift;
            let mut out = vec![0u32; per as usize];
            set_page_pfns(addr, shift, &mut out).unwrap();
            pfns.extend(out);
            added.push(addr);
        }
        let t = *self.ctrl.timeouts();
        let tok = self.token();
        self.sim.run(self.dev.inflate(
            &self.sim,
            &mut self.infl,
            &mut self.pfn_buf,
            &pfns,
            tok,
            &t,
        ))?;
        self.pages.extend(added);
        Ok(pfns.len() as u32)
    }

    /// `leak_balloon(diff)`.
    fn leak(&mut self, diff: u64) -> Result<u32, Error> {
        let shift = self.dev.page_shift();
        let per = pages_per_page(shift) as u64;
        let mut pfns = Vec::new();
        let mut taken = 0;
        while (pfns.len() as u64) < diff.min(ARRAY_PFNS_MAX as u64)
            && pfns.len() + per as usize <= ARRAY_PFNS_MAX
            && taken < self.pages.len()
        {
            let addr = self.pages[self.pages.len() - 1 - taken];
            let mut out = vec![0u32; per as usize];
            set_page_pfns(addr, shift, &mut out).unwrap();
            pfns.extend(out);
            taken += 1;
        }
        if pfns.is_empty() {
            return Ok(0);
        }
        let t = *self.ctrl.timeouts();
        let tok = self.token();
        self.sim.run(self.dev.deflate(
            &self.sim,
            &mut self.defl,
            &mut self.pfn_buf,
            &pfns,
            tok,
            &t,
        ))?;
        self.pages.truncate(self.pages.len() - taken);
        Ok(pfns.len() as u32)
    }

    /// `update_balloon_size_func()`: move towards the target, one array
    /// at a time, then report `actual`.
    fn converge(&mut self) {
        loop {
            let diff = self.dev.towards_target(&self.ctrl).unwrap();
            let moved = match diff.cmp(&0) {
                core::cmp::Ordering::Greater => self.fill(diff.unsigned_abs()).unwrap(),
                core::cmp::Ordering::Less => self.leak(diff.unsigned_abs()).unwrap(),
                core::cmp::Ordering::Equal => 0,
            };
            self.dev.update_actual(&self.ctrl);
            if moved == 0 {
                break;
            }
        }
    }
}

#[test]
fn probe_and_queue_layout() {
    let w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    assert!(w.dev.features().contains(BalloonFeatures::SUPPORTED));
    assert_eq!(w.dev.stats_queue(), Some(STATS_QUEUE));
    assert_eq!(w.dev.num_queues(), 3);
    assert_eq!(w.dev.num_pages(), 0);
    assert_eq!(w.dev.target(&w.ctrl), Ok(0));
    assert_eq!(w.dev.actual(&w.ctrl), Ok(0));
    assert_eq!(
        BalloonDevice::identify(&w.ctrl, 11),
        Err(Error::Invalid(Invalid::Length(11)))
    );
}

#[test]
fn target_change_raises_config_interrupt_and_inflates() {
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    w.sim.with_device(|m, _| m.set_balloon_target(600));
    assert!(w.ctrl.irq_handle().take_irq().0.is_set(Isr::CONFIG));
    assert_eq!(w.dev.towards_target(&w.ctrl), Ok(600));
    w.converge();
    assert_eq!(w.dev.num_pages(), 600);
    assert_eq!(w.dev.actual(&w.ctrl), Ok(600));
    let st = w.sim.with_device(|m, _| m.balloon().clone());
    assert_eq!(st.actual, 600);
    assert_eq!(st.inflated.len(), 600);
    assert_eq!(st.inflates, 3, "256 + 256 + 88");
    assert_eq!(
        *st.inflated.iter().next().unwrap(),
        balloon_pfn(GUEST_BASE, 12)
    );
    // Shrink back.
    w.sim.with_device(|m, _| m.set_balloon_target(100));
    assert_eq!(w.dev.towards_target(&w.ctrl), Ok(-500));
    w.converge();
    let st = w.sim.with_device(|m, _| m.balloon().clone());
    assert_eq!(
        (w.dev.num_pages(), st.actual, st.inflated.len()),
        (100, 100, 100)
    );
    assert_eq!(st.bad_deflates, 0, "only inflated pages were returned");
    assert_eq!(st.deflates, 2);
}

#[test]
fn large_guest_pages_round_the_target_up() {
    // 64 KiB guest pages: 16 balloon pages each.
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 16);
    w.sim.with_device(|m, _| m.set_balloon_target(17));
    assert_eq!(
        w.dev.towards_target(&w.ctrl),
        Ok(32),
        "rounded up to a guest page"
    );
    w.converge();
    assert_eq!(w.dev.num_pages(), 32);
    assert_eq!(w.pages.len(), 2);
    let st = w.sim.with_device(|m, _| m.balloon().clone());
    assert_eq!(st.inflated.len(), 32);
    // Each guest page is 16 consecutive balloon PFNs.
    let first = balloon_pfn(GUEST_BASE, 16);
    assert!((first..first + 32).all(|p| st.inflated.contains(&p)));
}

#[test]
fn tell_host_validates_before_touching_the_ring() {
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    let t = *w.ctrl.timeouts();
    let too_many = vec![1u32; ARRAY_PFNS_MAX + 1];
    let mut big = w.sim.alloc(too_many.len() * 4, 64);
    let r = w.sim.run(tell_host(
        &w.sim,
        &mut w.infl,
        &mut big,
        &too_many,
        1u32,
        &t,
    ));
    assert_eq!(
        r,
        Err(Error::Invalid(Invalid::Length(ARRAY_PFNS_MAX as u32 + 1)))
    );
    let mut small = w.sim.alloc(8, 8);
    let r = w.sim.run(tell_host(
        &w.sim,
        &mut w.infl,
        &mut small,
        &[1, 2, 3],
        2u32,
        &t,
    ));
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::BufferTooSmall {
            need: 12,
            have: 8
        }))
    ));
    let r = w.sim.run(tell_host(
        &w.sim,
        &mut w.infl,
        &mut w.pfn_buf,
        &[],
        3u32,
        &t,
    ));
    assert_eq!(r, Err(Error::Invalid(Invalid::EmptyChain)));
    assert_eq!(w.infl.free(), 16);
    assert_eq!(w.sim.with_device(|m, _| m.balloon().inflates), 0);
}

#[test]
fn statistics_conversation() {
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    for round in 1..=5u64 {
        assert!(
            w.sim
                .with_device(|m, cx| virtio_model::VirtioModel::request_balloon_stats(m, cx))
        );
        let st = w.sim.with_device(|m, _| m.balloon().clone());
        assert_eq!(st.stats_collected, round);
        assert_eq!(st.stats, sample_stats(round - 1));
        // stats_handle_request(): the buffer came back; refill it.
        let stq = w.stq.as_mut().unwrap();
        let u = stq.poll_used(&w.sim).expect("stats buffer used");
        assert_eq!(u.token, (round - 1) as u32);
        assert!(stq.poll_used(&w.sim).is_none());
        // Nothing posted: a host request finds nothing.
        assert!(
            !w.sim
                .with_device(|m, cx| virtio_model::VirtioModel::request_balloon_stats(m, cx))
        );
        stats::post(
            stq,
            &w.sim,
            &mut w.stat_buf,
            0,
            &sample_stats(round),
            round as u32,
        )
        .unwrap();
        stq.kick(&w.sim);
    }
    // Every defined statistic fits; an empty set is refused.
    let all: Vec<Stat> = (0..16u16)
        .map(|t| Stat::new(t, u64::from(t) << 40))
        .collect();
    let stq = w.stq.as_mut().unwrap();
    assert!(matches!(
        stats::post(stq, &w.sim, &mut w.stat_buf, 0, &[], 9),
        Err(AddError::Invalid(Invalid::EmptyChain))
    ));
    assert!(matches!(
        stats::post(stq, &w.sim, &mut w.stat_buf, 8, &all, 9),
        Err(AddError::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    assert!(
        w.sim
            .with_device(|m, cx| virtio_model::VirtioModel::request_balloon_stats(m, cx))
    );
}

#[test]
fn without_stats_vq_there_are_two_queues() {
    let mut cfg = ModelConfig::balloon();
    cfg.device_features = cfg
        .device_features
        .without(BalloonFeatures::STATS_VQ.into());
    let mut w = BalloonWorld::new(cfg, None, 12);
    assert_eq!(w.dev.stats_queue(), None);
    assert_eq!(w.dev.num_queues(), 2);
    assert!(w.stq.is_none());
    assert!(
        !w.sim
            .with_device(|m, cx| virtio_model::VirtioModel::request_balloon_stats(m, cx))
    );
    w.sim.with_device(|m, _| m.set_balloon_target(10));
    w.converge();
    assert_eq!(w.sim.with_device(|m, _| m.balloon().actual), 10);
}

#[test]
fn dropped_kick_times_out_and_does_not_count() {
    let cfg = ModelConfig::balloon();
    let c = fast_config(&cfg);
    let mut w = BalloonWorld::new(cfg, Some(&c), 12);
    w.sim.with_device(|m, _| m.inject(Fault::DropKick));
    let t0 = w.sim.now();
    let r = w.fill(4);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Request,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = w.sim.now() - t0;
    assert!(
        waited >= fast().request.limit && waited < fast().request.limit + ms(5),
        "{waited:?}"
    );
    assert_eq!(
        w.dev.num_pages(),
        0,
        "the host was not told: nothing counted"
    );
}

#[test]
fn broken_queue_and_vanished_device() {
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    w.sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    assert!(matches!(
        w.fill(4),
        Err(Error::Device(virtio::error::Fault::QueueBroken(_)))
    ));
    assert_eq!(w.dev.num_pages(), 0);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.sim.run(w.ctrl.reset(&w.sim)), Err(Error::Gone));
}

#[test]
fn config_storm_is_reported() {
    let w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    w.sim
        .with_device(|m, _| m.inject(Fault::ConfigChangeStorm(1000)));
    assert_eq!(
        w.dev.target(&w.ctrl),
        Err(Error::Device(virtio::error::Fault::ConfigUnstable))
    );
}

#[test]
fn legacy_transport_balloon() {
    let (sim, mut ctrl) = legacy_world(ModelConfig::balloon().legacy());
    bring_up(&sim, &mut ctrl, Backend::Balloon);
    let mut dev = BalloonDevice::identify(&ctrl, 12).unwrap();
    let mut infl = legacy_queue(&sim, &ctrl, INFLATE_QUEUE);
    setup(&sim, &mut ctrl, &infl).unwrap();
    go_live(&sim, &mut ctrl, &[INFLATE_QUEUE]);
    sim.with_device(|m, _| m.set_balloon_target(3));
    assert_eq!(dev.towards_target(&ctrl), Ok(3));
    let mut buf = sim.alloc(PFN_BUF_LEN, 64);
    let t = *ctrl.timeouts();
    sim.run(dev.inflate(&sim, &mut infl, &mut buf, &[7, 8, 9], 1u32, &t))
        .unwrap();
    dev.update_actual(&ctrl);
    assert_eq!(dev.actual(&ctrl), Ok(3));
    assert_eq!(
        balloon::wanted(ctrl.kind()),
        BalloonFeatures::SUPPORTED.into()
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(16))]

    /// Whatever the host asks for, in whatever order, Linux's loop
    /// converges to the target rounded up to a guest page, and the driver's
    /// count, `actual` and the host's PFN set all agree.
    #[test]
    fn converges_to_any_target(targets in prop::collection::vec(0u32..900, 1..6), big in any::<bool>()) {
        let shift = if big { 14 } else { 12 };
        let mut w = BalloonWorld::new(ModelConfig::balloon(), None, shift);
        let per = pages_per_page(shift);
        for t in targets {
            w.sim.with_device(|m, _| m.set_balloon_target(t));
            w.converge();
            let want = t.div_ceil(per) * per;
            let st = w.sim.with_device(|m, _| m.balloon().clone());
            prop_assert_eq!(w.dev.num_pages(), want);
            prop_assert_eq!(st.actual, want);
            prop_assert_eq!(st.inflated.len() as u32, want);
            prop_assert_eq!(st.bad_deflates, 0);
            prop_assert_eq!(w.dev.towards_target(&w.ctrl), Ok(0));
        }
    }
}

/// `probe`'s auditors over the balloon's bring-up (the statistics queue
/// primed before `DRIVER_OK`), inflate and deflate to a moving target, and
/// three statistics rounds.
#[test]
fn balloon_bring_up_and_conversations_pass_the_fence_and_sync_audits() {
    let mut w = BalloonWorld::new(ModelConfig::balloon(), None, 12);
    w.sim.with_device(|m, _| m.set_balloon_target(600));
    w.converge();
    w.sim.with_device(|m, _| m.set_balloon_target(100));
    w.converge();
    for round in 1..=3u64 {
        assert!(
            w.sim
                .with_device(|m, cx| virtio_model::VirtioModel::request_balloon_stats(m, cx))
        );
        let stq = w.stq.as_mut().unwrap();
        stq.poll_used(&w.sim).expect("stats buffer used");
        stats::post(
            stq,
            &w.sim,
            &mut w.stat_buf,
            0,
            &sample_stats(round),
            round as u32,
        )
        .unwrap();
        stq.kick(&w.sim);
    }
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
