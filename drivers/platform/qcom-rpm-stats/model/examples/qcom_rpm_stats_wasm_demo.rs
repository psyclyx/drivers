//! Read a sleep mode and sample its residency during sleep.
use hw::Mmio;
use qcom_rpm_stats::{Config, Controller, Layout};
use qcom_rpm_stats_model::{Model, SLEEP_BASE};
use sim::{DMA_BASE, Sim};
fn main() {
    let mut device = Model::default();
    assert!(device.load(
        SLEEP_BASE,
        &[u32::from_le_bytes(*b"XO  "), 3, 150, 0, 130, 0, 40, 0, 0x14]
    ));
    let s = Sim::new(device, DMA_BASE);
    let m = s.mmio();
    let c = Controller::new(
        m.window(SLEEP_BASE),
        Config {
            layout: Layout::Rpm,
            span: 96,
        },
    )
    .unwrap();
    let record = c.read(0).unwrap();
    let sample = record.counters.observe(170).unwrap();
    assert_eq!(sample.asleep, 60);
    println!(
        "{} sleep entries, {} resident ticks, client votes {:#x}",
        sample.count,
        sample.asleep,
        record.votes.unwrap()
    );
}
