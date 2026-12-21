//! Live offset refresh and counter pairing.
mod common;
use aoc_command::clock::Stamp;
use common::{layout, running, update, world};
use google_aoc::{Error, Fault, Invalid, regs::REQUEST};
use probe::audit;

#[test]
fn paired_boot_clock_refreshes_unaligned_offset() {
    let (s, c) = running(&layout());
    let before = c.info().unwrap().clock_offset;
    assert_eq!(c.clock(&s, 4).unwrap().raw_offset(), before);
    update(&s, |memory| {
        memory[132..140].copy_from_slice(&(-8_i64).to_le_bytes());
    });
    assert_eq!(c.info().unwrap().clock_offset, before);
    let clock = c.clock(&s, 4).unwrap();
    assert_eq!(clock.signed_offset(), -8);
    assert_eq!(
        c.correlate(&s, 4, || (43, 70_000)),
        Ok(Stamp {
            ticks: 12,
            host_ns: 70_000
        })
    );
    assert_eq!(
        c.correlate(&s, 4, || (u64::MAX, 0)),
        Err(Error::Device(Fault::Clock))
    );
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
}

#[test]
fn changes_during_sampling_and_reset() {
    let (s, c) = world();
    assert_eq!(c.clock(&s, 1), Err(Error::Invalid(Invalid::State)));
    let (s, mut c) = running(&layout());
    assert_eq!(
        c.correlate(&s, 0, || panic!()),
        Err(Error::Invalid(Invalid::Timing))
    );
    let changed = c.correlate(&s, 2, || {
        update(&s, |data| {
            data[132..140].copy_from_slice(&20_u64.to_le_bytes());
        });
        (100, 50)
    });
    assert_eq!(changed, Err(Error::Device(Fault::Clock)));
    assert_eq!(
        c.correlate(&s, 2, || (12, 40)),
        Err(Error::Device(Fault::Clock))
    );
    assert_eq!(c.clock(&s, 2).unwrap().wrapping(12), u64::MAX / 2 - 3);
    let reset = c.correlate(&s, 2, || {
        update(&s, |data| data[..4].fill(0));
        (400, 150)
    });
    assert_eq!(reset, Err(Error::Device(Fault::Boot)));
    c.watchdog(&s);
    assert_eq!(c.clock(&s, 1), Err(Error::Invalid(Invalid::State)));
}
