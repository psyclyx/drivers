//! Fault injection: a PIT whose clock the chipset gated off, a chip that
//! left the ports, a bogus read-back, an 8253 behind an 8254 config, and
//! channel 2 with its gate low. Each is reported as the right error within
//! the `Timeouts` bound, and nothing the driver does afterwards panics.

mod common;

use common::*;
use pit::error::Wait;
use pit::regs::PIT_MODE;
use pit::wire::{Access, Channel, Mode};
use pit::{Config, Error, Timeouts};
use pit_model::{Fault, ModelConfig};

#[test]
fn stuck_counter_times_out_within_the_bound() {
    let (sim, pit) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::CounterStuck));
    let t0 = sim.now();
    let r = sim.run(pit.verify_counting(&sim, Channel::Ch0));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Counting,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    let bound = Timeouts::LINUX.counting.limit;
    assert!(waited >= bound, "{waited:?}");
    assert!(
        waited <= bound + Timeouts::LINUX.counting.poll * 2,
        "{waited:?}"
    );
    // The wait reports itself: no log line in the driver.
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.starts_with("pit: wait Counting timed out")),
        "{ev:?}"
    );
    // Every poll was a latch command plus two reads, nothing else.
    let trace = sim.trace();
    let latches = count_writes(&trace, PIT_MODE.offset);
    assert!(latches >= 2, "{latches}");
    assert_eq!(trace.len(), 3 * latches);
}

#[test]
fn stuck_counter_recovers_when_the_clock_returns() {
    let (sim, pit) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::CounterStuck));
    assert!(sim.run(pit.verify_counting(&sim, Channel::Ch0)).is_err());
    sim.with_device(|m, _| m.clear_faults());
    bring_up(&sim, &pit);
}

#[test]
fn vanished_chip_is_gone() {
    let (sim, pit) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(pit.read_count(Channel::Ch0), 0xffff);
    let r = sim.run(pit.verify_counting(&sim, Channel::Ch0));
    assert_eq!(r, Err(Error::Gone));
    // Programming a vanished chip is harmless and still validates arguments.
    assert_eq!(pit.set_periodic(100), Ok(11932));
    pit.disable();
    assert!(pit.set_next_event(1).is_err());
}

#[test]
fn all_ones_read_back_is_gone() {
    // 0xff would decode as OUT, NULL COUNT, LSB/MSB, mode 7, BCD: nothing
    // anyone programs, and what an empty port reads (fault sweep finding).
    let (sim, pit) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::BogusReadBack));
    assert_eq!(pit.read_back(Channel::Ch0), Err(Error::Gone));
    // The decoder itself still takes any byte.
    let s = pit::wire::StatusInfo::decode(pit::regs::Status(0xff));
    assert!(s.out && s.null_count && s.bcd);
    assert_eq!(s.access, Access::LsbMsb);
    assert_eq!(s.mode, Mode::SquareWave);
}

#[test]
fn read_back_on_an_8253_is_refused_without_touching_the_chip() {
    let (sim, pit) = world_with(
        ModelConfig {
            is_8254: false,
            ..ModelConfig::default()
        },
        Config {
            is_8254: false,
            ..Config::pc()
        },
    );
    assert!(pit.read_back(Channel::Ch2).is_err());
    assert!(
        sim.trace().is_empty(),
        "refused before any access: {:?}",
        sim.trace()
    );
}

#[test]
fn read_back_sent_to_an_8253_is_a_bad_write_in_the_model() {
    // A caller that claims an 8254 on an 8253: the chip ignores the
    // command; the model counts it so the mismatch is visible.
    let (sim, pit) = world(ModelConfig {
        is_8254: false,
        ..ModelConfig::default()
    });
    let _ = pit.read_back(Channel::Ch0);
    assert_eq!(sim.with_device(|m, _| m.stats().bad_writes), 1);
}

#[test]
fn channel2_with_gate_low_does_not_count() {
    let (sim, pit) = world(ModelConfig::default());
    // Not 0xffff: a count frozen at all ones reads like an empty port.
    pit.channel2_oneshot(0x1234);
    sim.tick();
    let r = sim.run(pit.verify_counting(&sim, Channel::Ch2));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Counting,
                ..
            })
        ),
        "gate low freezes channel 2: {r:?}"
    );
    // tsc.c raises the gate on port 0x61 bit 0; then it counts.
    sim.with_device(|m, cx| m.set_gate2(cx.now(), true));
    assert!(sim.run(pit.verify_counting(&sim, Channel::Ch2)).is_ok());
}

#[test]
fn channel2_out_rises_at_terminal_count() {
    let (sim, pit) = world(ModelConfig {
        gate2_high: true,
        ..ModelConfig::default()
    });
    let latch = pit.channel2_oneshot_ms(10).unwrap();
    sim.tick();
    assert!(!sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch2)));
    assert_eq!(sim.with_device(|m, cx| m.nmi_sc(cx.now())) & 0x20, 0);
    sim.advance(ms(11));
    assert!(sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch2)));
    assert_eq!(sim.with_device(|m, cx| m.nmi_sc(cx.now())) & 0x20, 0x20);
    assert_eq!(latch, 11931);
}

#[test]
fn every_access_is_a_byte() {
    let (sim, pit) = world(ModelConfig::default());
    bring_up(&sim, &pit);
    pit.set_periodic(1000).unwrap();
    pit.set_oneshot();
    pit.set_next_event(0x100).unwrap();
    let _ = pit.read_back(Channel::Ch1);
    pit.channel2_oneshot(5);
    let _ = pit.read_ch2_byte();
    pit.disable();
    let st = sim.with_device(|m, _| m.stats());
    assert_eq!(st.bad_width, 0);
    assert_eq!(st.bad_writes, 0);
}

#[test]
fn chip_leaving_after_the_first_latch_is_gone_within_two_polls() {
    // Fault sweep finding: a count that changed to 0xffff used to count as
    // progress, so a chip that vanished after the first latch passed.
    let (sim, pit) = world(ModelConfig::default());
    let m = probe::fault::Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 3 });
    let pit2 = pit::Controller::new(&m, *pit.config());
    let t0 = sim.now();
    assert_eq!(
        sim.run(pit2.verify_counting(&sim, Channel::Ch0)),
        Err(Error::Gone)
    );
    assert!(sim.now().since(t0) <= Timeouts::LINUX.counting.poll * 2);
}
