//! The driver against the model: attach writes nothing, every Linux
//! sequence hits the ports in Linux's order and width, the latch read
//! protocol, the read-back, the bounds.

mod common;

use common::*;
use pit::regs::PIT_TICK_RATE;
use pit::wire::{Access, Channel, Mode};
use pit::{Config, Error, Invalid, Unsupported};
use pit_model::ModelConfig;
use sim::{Access as Trace, Device, Width};

fn byte_writes(trace: &[Trace], offset: usize) -> Vec<u64> {
    writes(trace, offset)
        .into_iter()
        .map(|(w, v)| {
            assert_eq!(w, Width::W8, "PIT accesses are bytes");
            v
        })
        .collect()
}

#[test]
fn attach_touches_nothing_and_counting_check_latches() {
    let (sim, pit) = world(ModelConfig::default());
    assert!(
        sim.trace().is_empty(),
        "Controller::new wrote: {:?}",
        sim.trace()
    );
    assert!(pit.config().is_8254);
    let t0 = sim.now();
    let first = bring_up(&sim, &pit);
    assert!(sim.now().since(t0) < ms(1));
    let trace = sim.trace();
    // Latch command 0x00 to PIT_MODE, then two reads of PIT_CH0, repeated.
    let latches = byte_writes(&trace, 3);
    assert!(latches.len() >= 2);
    assert!(latches.iter().all(|&v| v == 0));
    let reads = trace
        .iter()
        .filter(|a| matches!(a, Trace::Read { offset: 0, .. }))
        .count();
    assert_eq!(reads, 2 * latches.len());
    // Firmware left channel 0 in mode 3 from 65536 at t = 0: a square wave
    // counts down by two, so the first latch is even (65536 reads as 0).
    assert_eq!(first % 2, 0, "{first}");
}

#[test]
fn set_periodic_is_pit_set_periodic() {
    let (sim, pit) = world(ModelConfig::default());
    let latch = pit.set_periodic(100).unwrap();
    assert_eq!(latch, 11932);
    let trace = sim.trace();
    assert_eq!(byte_writes(&trace, 3), [0x34]);
    assert_eq!(byte_writes(&trace, 0), [0x9c, 0x2e]);
    let ctl = find_write(&trace, 3, |v| v == 0x34).unwrap();
    let lo = find_write(&trace, 0, |v| v == 0x9c).unwrap();
    let hi = find_write(&trace, 0, |v| v == 0x2e).unwrap();
    assert!(ctl < lo && lo < hi, "control word, LSB, MSB");
    sim.tick();
    sim.with_device(|m, _| {
        assert_eq!(m.mode(Channel::Ch0), Mode::RateGenerator);
        assert_eq!(m.reload(Channel::Ch0), 11932);
        assert!(m.armed(Channel::Ch0));
    });
    assert_eq!(pit.set_periodic(1000).unwrap(), 1193);
    assert_eq!(pit.set_periodic(PIT_TICK_RATE).unwrap(), 1);
    assert_eq!(
        pit.set_periodic(18),
        Err(Error::Invalid(Invalid::Frequency(18)))
    );
    assert_eq!(
        pit.set_periodic(0),
        Err(Error::Invalid(Invalid::Frequency(0)))
    );
}

#[test]
fn oneshot_arm_and_bounds() {
    let (sim, pit) = world(ModelConfig::default());
    pit.set_oneshot();
    assert_eq!(byte_writes(&sim.trace(), 3), [0x38]);
    sim.clear_trace();
    pit.set_next_event(0x1234).unwrap();
    assert_eq!(byte_writes(&sim.trace(), 0), [0x34, 0x12]);
    assert!(
        byte_writes(&sim.trace(), 3).is_empty(),
        "no control word per event"
    );
    sim.tick();
    sim.with_device(|m, _| {
        assert_eq!(m.mode(Channel::Ch0), Mode::SoftwareStrobe);
        assert_eq!(m.reload(Channel::Ch0), 0x1234);
    });
    assert_eq!(
        pit.set_next_event(0xe),
        Err(Error::Invalid(Invalid::Delta(0xe)))
    );
    assert_eq!(
        pit.set_next_event(0x8000),
        Err(Error::Invalid(Invalid::Delta(0x8000)))
    );
    assert!(pit.set_next_event(0xf).is_ok());
    assert!(pit.set_next_event(0x7fff).is_ok());
}

#[test]
fn disable_is_clockevent_i8253_disable() {
    let (sim, pit) = world(ModelConfig::default());
    pit.disable();
    let trace = sim.trace();
    assert_eq!(byte_writes(&trace, 3), [0x30, 0x30]);
    assert_eq!(byte_writes(&trace, 0), [0, 0]);
    let first_ctl = find_write(&trace, 3, |v| v == 0x30).unwrap();
    let lo = find_write(&trace, 0, |_| true).unwrap();
    assert!(first_ctl < lo);
    assert_eq!(trace.len(), 4);
    sim.tick();
    sim.with_device(|m, _| {
        assert_eq!(m.mode(Channel::Ch0), Mode::InterruptOnTerminalCount);
        // The second control word stops the counter.
        assert!(!m.armed(Channel::Ch0));
        assert!(!m.irq_asserted());
    });
}

#[test]
fn read_count_latches_then_reads_lsb_msb() {
    let (sim, pit) = world(ModelConfig::default());
    pit.set_periodic(100).unwrap();
    sim.advance(ms(5));
    sim.clear_trace();
    let c = pit.read_count(Channel::Ch0);
    let trace = sim.trace();
    assert_eq!(trace.len(), 3);
    assert!(matches!(
        trace[0],
        Trace::Write {
            offset: 3,
            width: Width::W8,
            value: 0
        }
    ));
    assert!(matches!(
        trace[1],
        Trace::Read {
            offset: 0,
            width: Width::W8,
            ..
        }
    ));
    assert!(matches!(
        trace[2],
        Trace::Read {
            offset: 0,
            width: Width::W8,
            ..
        }
    ));
    // 5 ms into a 10 ms period: 11932 - 5966.
    assert!((5960..=5970).contains(&c), "{c}");
    // Channel 2's latch command selects channel 2.
    sim.clear_trace();
    pit.read_count(Channel::Ch2);
    assert_eq!(byte_writes(&sim.trace(), 3), [0x80]);
    assert!(matches!(sim.trace()[1], Trace::Read { offset: 2, .. }));
}

#[test]
fn read_back_decodes_the_status_byte() {
    let (sim, pit) = world(ModelConfig::default());
    let s = pit.read_back(Channel::Ch0).unwrap();
    assert_eq!(s.mode, Mode::SquareWave, "firmware's mode 3");
    assert_eq!(s.access, Access::LsbMsb);
    assert!(!s.bcd);
    assert!(!s.null_count);
    assert_eq!(byte_writes(&sim.trace(), 3), [0xe2]);
    pit.set_periodic(250).unwrap();
    let s = pit.read_back(Channel::Ch0).unwrap();
    assert_eq!(s.mode, Mode::RateGenerator);
    assert!(s.out, "mode 2 OUT is high except at the end of a period");
    // A status read-back does not disturb a following count read.
    sim.advance(ms(1));
    let c = pit.read_count(Channel::Ch0);
    assert!((4773 - 1200..=4773 - 1190).contains(&c), "{c}");
    // An 8253 has no read-back.
    let (_, pit) = world_with(
        ModelConfig {
            is_8254: false,
            ..ModelConfig::default()
        },
        Config {
            is_8254: false,
            ..Config::pc()
        },
    );
    assert_eq!(
        pit.read_back(Channel::Ch0),
        Err(Error::Unsupported(Unsupported::ReadBack))
    );
}

#[test]
fn channel2_oneshot_programs_0xb0() {
    let (sim, pit) = world(ModelConfig::default());
    let latch = pit.channel2_oneshot_ms(50).unwrap();
    assert_eq!(latch, 59659);
    let trace = sim.trace();
    assert_eq!(byte_writes(&trace, 3), [0xb0]);
    assert_eq!(byte_writes(&trace, 2), [0x0b, 0xe9]);
    assert_eq!(pit.channel2_oneshot_ms(55), None);
    pit.channel2_oneshot(0);
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.reload(Channel::Ch2)), 0x10000);
}

/// Registers that are `Sync` (unlike `ArrayMmio`): `verify_counting`
/// borrows the controller, so its future is `Send` iff `M: Sync`.
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, _: usize) -> u32 {
        0
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

#[test]
fn control_future_is_send() {
    let pit = pit::Controller::new(SyncRegs, Config::pc());
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let fut = pit.verify_counting(&hal, Channel::Ch0);
    hw::testing::assert_send(&fut);
    // The README records this (256 bytes in a debug build).
    assert!(size_of_val(&fut) <= 512, "{}", size_of_val(&fut));
}
