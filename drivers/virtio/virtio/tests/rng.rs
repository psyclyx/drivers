//! virtio-rng scenarios against the model: bring-up, entropy requests
//! through `rng::read` and the synchronous `request`/`poll_used` pair,
//! `copy_data()`'s clamp of a short or lying used length, timeouts and a
//! vanished device.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use sim::trace::count_writes;
use virtio::error::Wait;
use virtio::ring::Virtqueue;
use virtio::{Error, rng};
use virtio_model::{Backend, Fault, ModelConfig};

/// Queue 0's notification address in the model's BAR.
const NOTIFY_Q0: usize = virtio_model::NOTIFY_OFF;

/// A live virtio-rng with its one queue of `size`.
fn rng_world(cfg: ModelConfig, config: Option<&virtio::Config>, size: u16) -> (S, Ctrl, SplitQ) {
    let (sim, mut ctrl) = match config {
        Some(c) => world_with(cfg, *c),
        None => world(cfg),
    };
    let f = bring_up(&sim, &mut ctrl, Backend::Rng);
    assert_eq!(f.device().0, 0, "virtio-rng has no device features");
    assert_eq!(ctrl.num_queues(), Some(rng::NUM_QUEUES));
    let vq = split_queue(&sim, &ctrl, rng::QUEUE, size);
    setup(&sim, &mut ctrl, &vq).expect("setup");
    go_live(&sim, &mut ctrl, &[rng::QUEUE]);
    (sim, ctrl, vq)
}

fn read(
    sim: &S,
    ctrl: &Ctrl,
    vq: &mut SplitQ,
    buf: &Dma,
    len: u32,
    token: u32,
) -> Result<u32, Error> {
    let t = *ctrl.timeouts();
    sim.run(rng::read(
        sim,
        vq,
        Segment::new(buf.bus_addr(), len),
        token,
        &t,
    ))
}

#[test]
fn read_fills_the_buffer_with_entropy() {
    let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(rng::LINUX_REQUEST_LEN as usize, 64);
    let mut seen = Vec::new();
    for token in 1..=40u32 {
        let n = read(&sim, &ctrl, &mut vq, &buf, rng::LINUX_REQUEST_LEN, token).unwrap();
        assert_eq!(n, rng::LINUX_REQUEST_LEN);
        let mut b = vec![0u8; n as usize];
        buf.read_bytes(0, &mut b);
        assert!(b.iter().any(|&x| x != 0), "entropy is not all zero");
        assert!(!seen.contains(&b), "every request is fresh");
        seen.push(b);
    }
    // 40 requests through a 16-entry ring: the ring wrapped twice.
    assert_eq!(vq.free(), 16);
    let st = sim.with_device(|m, _| m.rng().clone());
    assert_eq!(st.requests, 40);
    assert_eq!(st.served, 40 * u64::from(rng::LINUX_REQUEST_LEN));
}

#[test]
fn one_pending_request_like_linux() {
    let (sim, _ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(256, 64);
    let kicks0 = count_writes(&sim.trace(), NOTIFY_Q0);
    rng::request(&mut vq, &sim, Segment::new(buf.bus_addr(), 32), 9).unwrap();
    assert!(vq.poll_used(&sim).is_none(), "nothing until the kick");
    vq.kick(&sim);
    let kicks = count_writes(&sim.trace(), NOTIFY_Q0) - kicks0;
    assert_eq!(kicks, 1, "one notify write to queue 0");
    let u = vq.poll_used(&sim).expect("used");
    assert_eq!((u.token, rng::received(u.len, 32)), (9, 32));
    assert!(vq.poll_used(&sim).is_none());
}

#[test]
fn short_answer_is_reported_as_is() {
    let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(64, 64);
    sim.with_device(|m, _| m.inject(Fault::RngShort(5)));
    assert_eq!(read(&sim, &ctrl, &mut vq, &buf, 64, 1), Ok(5));
    assert_eq!(
        read(&sim, &ctrl, &mut vq, &buf, 64, 2),
        Ok(64),
        "one-shot fault"
    );
}

#[test]
fn lying_used_length_is_clamped_to_the_buffer() {
    let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(64, 64);
    sim.with_device(|m, _| m.inject(Fault::UsedLenLie));
    assert_eq!(
        read(&sim, &ctrl, &mut vq, &buf, 48, 1),
        Ok(48),
        "u32::MAX clamped"
    );
}

#[test]
fn dropped_kick_times_out_in_bound() {
    let cfg = ModelConfig::rng();
    let c = fast_config(&cfg);
    let (sim, ctrl, mut vq) = rng_world(cfg, Some(&c), 16);
    let buf = sim.alloc(64, 64);
    sim.with_device(|m, _| m.inject(Fault::DropKick));
    let t0 = sim.now();
    let r = read(&sim, &ctrl, &mut vq, &buf, 64, 1);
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
    let waited = sim.now() - t0;
    assert!(
        waited >= fast().request.limit && waited < fast().request.limit + ms(5),
        "{waited:?}"
    );
}

#[test]
fn bad_used_id_breaks_the_queue() {
    let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(64, 64);
    sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    let r = read(&sim, &ctrl, &mut vq, &buf, 64, 1);
    assert!(
        matches!(r, Err(Error::Device(virtio::error::Fault::QueueBroken(_)))),
        "{r:?}"
    );
    // A broken queue refuses new work rather than corrupting state.
    assert!(matches!(
        read(&sim, &ctrl, &mut vq, &buf, 64, 2),
        Err(Error::Device(virtio::error::Fault::QueueBroken(_)))
    ));
}

#[test]
fn vanished_device_is_gone() {
    let (sim, mut ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.reset(&sim)), Err(Error::Gone));
    assert!(vq.poll_used(&sim).is_none());
}

#[test]
fn legacy_transport_serves_entropy() {
    let (sim, mut ctrl) = legacy_world(ModelConfig::rng().legacy());
    bring_up(&sim, &mut ctrl, Backend::Rng);
    let mut vq = legacy_queue(&sim, &ctrl, rng::QUEUE);
    setup(&sim, &mut ctrl, &vq).unwrap();
    go_live(&sim, &mut ctrl, &[rng::QUEUE]);
    let buf = sim.alloc(64, 64);
    let t = *ctrl.timeouts();
    let n = sim
        .run(rng::read(
            &sim,
            &mut vq,
            Segment::new(buf.bus_addr(), 64),
            1u32,
            &t,
        ))
        .unwrap();
    assert_eq!(n, 64);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(32))]

    /// Whatever the device claims, the bytes reported never exceed the
    /// buffer and equal what the device really wrote when it is honest.
    #[test]
    fn delivered_never_exceeds_the_buffer(lens in prop::collection::vec((1u32..=512, prop::option::of(0u32..=600)), 1..12)) {
        let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 8);
        let buf = sim.alloc(512, 64);
        for (i, (len, short)) in lens.into_iter().enumerate() {
            if let Some(s) = short {
                sim.with_device(|m, _| m.inject(Fault::RngShort(s)));
            }
            let n = read(&sim, &ctrl, &mut vq, &buf, len, i as u32).unwrap();
            prop_assert!(n <= len);
            prop_assert_eq!(n, short.map_or(len, |s| s.min(len)));
            prop_assert_eq!(rng::received(u32::MAX, len), len);
        }
    }
}

/// `probe`'s auditors over virtio-rng bring-up and 40 entropy requests
/// (the ring wraps twice), the buffer synced back as `copy_data()`'s
/// caller would.
#[test]
fn rng_bring_up_and_reads_pass_the_fence_and_sync_audits() {
    let (sim, ctrl, mut vq) = rng_world(ModelConfig::rng(), None, 16);
    let buf = sim.alloc(rng::LINUX_REQUEST_LEN as usize, 64);
    for token in 1..=40u32 {
        let n = read(&sim, &ctrl, &mut vq, &buf, rng::LINUX_REQUEST_LEN, token).unwrap();
        buf.sync_for_cpu(0, n as usize);
        let mut b = vec![0u8; n as usize];
        buf.read_bytes(0, &mut b);
    }
    assert_audits_clean(&sim, modern_map(&sim));
}
