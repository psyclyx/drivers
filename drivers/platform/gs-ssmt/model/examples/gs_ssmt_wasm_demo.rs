//! Map a transaction and restore the boot policy.
use gs_ssmt::{Config, Controller, Field, Mode, Policy, Rule, Setting, prefix, stream};
use gs_ssmt_model::{Model, ModelConfig, Signals};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(
        Model::new(ModelConfig {
            mode: Mode::Client,
            ..Default::default()
        }),
        DMA_BASE,
    );
    let mut c =
        Controller::<_, 16>::new(s.mmio(), Config::full(prefix(16), prefix(8), 1 << 6)).unwrap();
    let cache = Policy {
        axcache: Setting::Fixed(14),
        read_allocate: Setting::Pass,
        write_allocate: Setting::Pass,
        ..Policy::partition(Setting::Fixed(6))
    };
    c.start(&s, &[Rule::new(stream(4), cache)]).unwrap();
    c.context(&s, 4, true).unwrap();
    let signals = s
        .with_device(|m, _| {
            m.resolve(
                4,
                true,
                Signals {
                    allocate: 2,
                    ..Default::default()
                },
            )
        })
        .unwrap();
    assert_eq!(
        signals,
        Signals {
            vid: 4,
            pid: 6,
            cache: 14,
            allocate: 2
        }
    );
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(Field::WritePid, 4)), Some(0));
    println!("SSMT stream 4 mapped and restored {signals:?}");
}
