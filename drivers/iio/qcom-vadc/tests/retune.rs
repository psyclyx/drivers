//! TM7 status survives replacing a trip. Keep enabled samples and
//! acknowledge stale directions without touching other owners' slots.
use qcom_vadc::{Generation::Adc7, Invalid, Irq, Monitor, Window};
use qcom_vadc_model::{self as model, Fault, Page, WINDOW, channel, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{PauseAfter, TargetBus};

fn setup() -> (Sim<FlatRegs>, TargetBus, Monitor) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = model::bus();
    let cfg = config(Adc7, true);
    let mut tm = Monitor::new(cfg);
    h.run(tm.start(&mut b, &h, None)).unwrap();
    for (slot, value, window) in [
        (
            1,
            1000,
            Window {
                low: None,
                ..WINDOW
            },
        ),
        (
            4,
            3000,
            Window {
                high: None,
                ..WINDOW
            },
        ),
    ] {
        h.run(tm.arm(&mut b, &h, slot, channel(Adc7), WINDOW))
            .unwrap();
        b.target::<Page>(cfg.page).unwrap().sample(slot, value);
        h.run(tm.arm(&mut b, &h, slot, channel(Adc7), window))
            .unwrap();
    }
    assert_ne!(b.pending(cfg.page), 0);
    b.log.clear();
    (h, b, tm)
}

#[test]
fn replaced_directions_do_not_pin_the_interrupt() {
    let (h, mut b, mut tm) = setup();
    let p = config(Adc7, true).page;
    let page = b.target::<Page>(p).unwrap();
    // A disabled direction needs no sample. The other owner still needs its IRQ.
    page.inject(Some(Fault::Data));
    page.regs[10] |= 0x80;
    page.regs[12] |= 0x20;
    assert_eq!(h.run(tm.take_irq(&mut b, &h)).unwrap(), Irq::default());
    let page = b.target::<Page>(p).unwrap();
    assert_eq!((page.regs[10], page.regs[12]), (0x80, 0x20));
    assert!(!tm.pending());
}

#[test]
fn replaced_directions_retry_after_each_transfer() {
    let (h, mut b, mut tm) = setup();
    let p = config(Adc7, true).page;
    assert_eq!(h.run(tm.take_irq(&mut b, &h)).unwrap(), Irq::default());
    assert_eq!(b.pending(p), 0);
    for after in 1..=b.log.len() {
        let (h, mut b, mut tm) = setup();
        {
            let mut stalled = PauseAfter::new(&mut b, after);
            let mut drain = core::pin::pin!(tm.take_irq(&mut stalled, &h));
            assert!(hw::exec::step(drain.as_mut()).is_pending());
        }
        assert_eq!(h.run(tm.take_irq(&mut b, &h)).unwrap(), Irq::default());
        assert_eq!(b.pending(p), 0);
        assert!(!tm.pending());
    }
}

#[test]
fn valid_sample_survives_stale_ack_failure() {
    let (h, mut b, mut tm) = setup();
    let p = config(Adc7, true).page;
    let page = b.target::<Page>(p).unwrap();
    page.sample(4, 900);
    page.inject(Some(Fault::Write(12)));
    assert!(h.run(tm.take_irq(&mut b, &h)).is_err());
    assert!(tm.pending());
    assert_eq!(
        h.run(tm.arm(&mut b, &h, 1, channel(Adc7), WINDOW)),
        Err(Invalid::State.into())
    );
    // A second low crossing after the low ACK belongs to the next delivery.
    b.target::<Page>(p).unwrap().sample(4, 800);
    let mut irq = Irq {
        low: 0x10,
        ..Irq::default()
    };
    irq.codes[4] = Some(900);
    assert_eq!(h.run(tm.take_irq(&mut b, &h)), Ok(irq));
    irq.codes[4] = Some(800);
    assert_eq!(h.run(tm.take_irq(&mut b, &h)), Ok(irq));
    assert_eq!(b.pending(p), 0);
}

#[test]
fn disable_retires_a_saved_direction() {
    let (h, mut b, mut tm) = setup();
    let p = config(Adc7, true).page;
    b.target::<Page>(p).unwrap().inject(Some(Fault::Write(12)));
    assert!(h.run(tm.take_irq(&mut b, &h)).is_err());
    assert!(tm.pending());
    h.run(tm.disable(&mut b, &h, 4)).unwrap();
    assert!(!tm.pending());
    assert_eq!(b.pending(p), 0);
    h.run(tm.stop(&mut b, &h)).unwrap();
}
