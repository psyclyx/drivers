//! IRQ reporting and traffic aggregation.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::ArrayMmio;
use qcom_cpas::{Bandwidth, Config, Controller, Merge, Node, Path, Policy, Votes, regs};
fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<1024>::new();
    let irq = Controller::new(&mmio, &mmio, Config::default())
        .unwrap()
        .irq_handle();
    mmio.set_word(regs::SBM_STATUS.offset, 1);
    c.bench_function("cpas_slave_fault", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
    let mut votes = Votes::new(
        [
            Node::Leaf {
                client: 0,
                parent: 2,
                factor: 0,
            },
            Node::Leaf {
                client: 1,
                parent: 2,
                factor: 0,
            },
            Node::Port {
                merge: Merge::Sum,
                factor: 1,
                peak: true,
            },
        ],
        Policy::LINUX,
    )
    .unwrap();
    let path = Path {
        node: 0,
        rate: Bandwidth {
            camera: 12_000_000,
            average: 0,
            peak: 16_000_000,
        },
    };
    c.bench_function("cpas_vote", |b| {
        b.iter(|| {
            black_box(&mut votes)
                .change(0, Some(1), black_box(&[path]))
                .unwrap()
                .commit();
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
