//! Check of a pair of mailboxes.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_tme::wire::Mailbox;
fn bench(c: &mut Criterion) {
    let (a, b) = (
        Mailbox {
            offset: 64,
            size: 1040,
        },
        Mailbox {
            offset: 1104,
            size: 1040,
        },
    );
    c.bench_function("qcom-tme/mailboxes", |x| {
        x.iter(|| black_box(a).fits(4096) && black_box(b).fits(4096) && a.apart(b));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
