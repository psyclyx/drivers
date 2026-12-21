//! Real list DMA, pixel results, slot manager and recovery.
mod common;
#[path = "device/performance.rs"]
mod performance;
#[path = "device/security.rs"]
mod security;
use common::{Core, cfg, open, world_with};
use exynos_g2d::{Family, Job};
use exynos_g2d_model::{Frame, Model, ModelConfig, Power};
use sim::{Sim, SimMmio};
type Device<const N: usize, const S: usize> = Core<SimMmio<Model>, N, S>;

fn setup<const N: usize, const S: usize>(
    family: Family,
    bytes: usize,
) -> (Sim<Model>, Device<N, S>, Power) {
    let s = world_with(ModelConfig {
        family,
        pixels: 128,
        ..ModelConfig::default()
    });
    let mut cfg = cfg();
    cfg.family = family;
    let mut c = open(&s, s.mmio(), cfg, bytes).unwrap();
    let mut p = Power::default();
    s.run(c.start(&s, &mut p)).unwrap();
    (s, c, p)
}
fn compose<const N: usize, const S: usize>(
    s: &Sim<Model>,
    c: &mut Device<N, S>,
    p: &mut Power,
    job: &Job<'_>,
) -> Frame {
    let count = job.commands(c.config().family).unwrap();
    let ticket = s.run(c.run(s, p, job)).unwrap_or_else(|e| {
        panic!(
            "{e:?} for {job:?}, {:?}",
            s.with_device(|d, _| d.errors().to_vec())
        )
    });
    s.with_device(|m, _| {
        assert!(m.errors().is_empty(), "{:?}", m.errors());
        let frame = m.frames().last().unwrap();
        assert_eq!(ticket.index(), frame.slot as usize);
        assert_eq!(count, frame.pairs.len());
        assert_eq!(count % 8, 0);
        frame.clone()
    })
}
#[path = "device/color.rs"]
mod color;
#[path = "device/frames.rs"]
mod frames;
#[path = "device/queue.rs"]
mod queue;
#[path = "device/recovery.rs"]
mod recovery;
