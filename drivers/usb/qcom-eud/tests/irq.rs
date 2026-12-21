//! Cable levels, acknowledgement polarity and deferred attachment.
mod common;
use common::{clean, protected, start, world};
use hw::time::us;
use proptest::prelude::*;
use qcom_eud::{Cable, Change, Error, Fault, Input, Route, regs};
use qcom_eud_model::{Fault as Inject, ModelConfig, clock};
#[test]
fn both_edges_and_unrelated_bits() {
    let (s, mut c) = protected();
    start(&s, &mut c);
    let irq = c.irq_handle().unwrap();
    s.with_device(|m, _| {
        m.foreign(3);
        m.signal(Some(false), Some(false), false);
    });
    let sample = irq.take_irq().unwrap();
    assert!(sample.pending());
    let update = c.on_irq(sample).unwrap();
    assert_eq!(
        update,
        Change {
            attached: Some(false),
            input: Some(Input::Suspend),
            recovery: false
        }
    );
    assert_eq!(
        c.route(),
        Some(Route::Firmware(Cable {
            attached: false,
            input: Input::Suspend
        }))
    );
    assert!(s.irq_asserted());
    assert!(!irq.take_irq().unwrap().pending());
    s.with_device(|m, _| m.signal(None, Some(true), false));
    let update = c.on_irq(irq.take_irq().unwrap()).unwrap();
    assert_eq!(update.input, Some(Input::Release));
    assert_eq!(update.attached, None);
    assert_eq!(
        c.route(),
        Some(Route::Firmware(Cable {
            attached: false,
            input: Input::Release
        }))
    );
    s.with_device(|m, _| assert_eq!(m.clears(), [1, 2]));
    clean(&s);
}
#[test]
fn recovery_across_cancelled_low_interval() {
    let (s, mut c) = protected();
    start(&s, &mut c);
    s.with_device(|m, _| m.signal(Some(true), Some(false), true));
    let update = c.on_irq(c.take_irq().unwrap()).unwrap();
    assert!(update.recovery);
    assert!(s.irq_asserted());
    assert!(s.run_within(us(25), c.service(&s)).is_none());
    assert!(c.pending());
    assert!(s.run(c.suspend(&s, &mut clock(&s))).is_err());
    let before = s.now();
    s.run(c.service(&s)).unwrap();
    assert!(s.now().since(before) >= us(100));
    s.with_device(|m, _| assert!(m.pulse().unwrap() >= us(100)));
    assert!(!s.irq_asserted());
    assert!(!c.pending());
    clean(&s);
}
#[test]
fn recovery_when_already_detached_has_no_delay() {
    let (s, mut c) = world(ModelConfig {
        attached: false,
        ..ModelConfig::default()
    });
    start(&s, &mut c);
    s.with_device(|m, _| m.signal(None, None, true));
    c.on_irq(c.take_irq().unwrap()).unwrap();
    let before = s.now();
    s.run(c.service(&s)).unwrap();
    assert_eq!(s.now(), before);
    assert!(!s.irq_asserted());
    clean(&s);
}
#[test]
fn ignored_write_retries_and_stop_finishes_recovery() {
    let (s, mut c) = protected();
    start(&s, &mut c);
    s.with_device(|m, _| {
        m.signal(None, None, true);
        m.inject(Inject::Ignore(regs::SW_ATTACH_DET.offset));
    });
    c.on_irq(c.take_irq().unwrap()).unwrap();
    assert_eq!(
        s.run(c.service(&s)),
        Err(Error::Device(Fault::Readback(regs::SW_ATTACH_DET.offset)))
    );
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(c.stop(&s, &mut clock(&s))).unwrap();
    assert!(!s.irq_asserted());
    clean(&s);
}
proptest! {
    #[test]
    fn status_isolation(status in any::<u32>(),enabled in any::<u32>(),control in any::<u32>()){
        let c=Change::decode(status,enabled,control);
        prop_assert_eq!(c,Change::decode(status&0x1c,enabled&0x1c,control&0x50));
        prop_assert_eq!(c.attached.is_some(),status&enabled&4!=0);
        prop_assert_eq!(c.input.is_some(),status&enabled&8!=0);
        prop_assert_eq!(c.recovery,status&enabled&16!=0);
    }
}
