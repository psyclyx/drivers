//! Track a one-pixel translation over a pair of synthetic luma frames.
use blit::Engine;
use exynos_lme::{Config, Controller, Events, Job, Metrics, Vector};
use exynos_lme_model::{Model, ModelConfig, Power};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(
        Model::new(ModelConfig {
            radius: 1,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let frames = [256, 256, 32, 16, 32, 32].map(|n| s.alloc(n, 64));
    s.with_device(|m, _| m.map(&frames).unwrap());
    let mut ctl = Controller::new(s.mmio(), Config::LINUX, frames).unwrap();
    let mut power = Power::default();
    s.run(ctl.start(&s, &mut power)).unwrap();
    let mut job = Job::new(16, 16);
    job.tuning.metrics = Metrics::SAD;
    let previous: [u8; 256] = core::array::from_fn(|i| i as u8);
    let current: [u8; 256] =
        core::array::from_fn(|i| previous[if i % 16 == 15 { i } else { i + 1 }]);
    ctl.buffers().write(job.previous, &previous).unwrap();
    ctl.buffers().write(job.current, &current).unwrap();
    let ticket = ctl.submit(&s, job).unwrap();
    let done = s.run(ctl.wait(&s)).unwrap();
    assert_eq!(ticket, done.ticket);
    assert!(done.events.contains(Events::MOTION));
    let mut results = [0; 32];
    ctl.buffers().read(job.vectors, &mut results).unwrap();
    for value in results.as_chunks::<4>().0 {
        assert_eq!(Vector::from_bytes(*value), Vector { x: 1, y: 0 });
    }
    s.run(ctl.stop(&s, &mut power)).unwrap();
    println!("Frame {} matched all eight tiles at (+1, 0)", done.counter);
}
