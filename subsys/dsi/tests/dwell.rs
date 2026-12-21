//! Timed writes, uncertain transfers and power recovery.
use dsi::{Dwell, dcs};
use dsi_model::{CLIENT, bus};
use hw::{Kind, NopHal, testing::assert_send, time::ms, wait::delay};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn cancelled_settle_flushes_only_once() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut guard = Dwell::default();
    let mut message = CLIENT.command(&[dcs::SLEEP_OUT]);
    message.flags.last = false;
    let start = h.now();
    assert_eq!(
        h.run_within(ms(3), guard.transfer(&mut b, &h, message, &mut [], ms(8))),
        None
    );
    assert!(guard.pending());
    assert!(b.log[0].flags.last);
    assert_eq!(h.run_within(ms(4), guard.settle(&h)), None);
    h.run(guard.settle(&h));
    assert_eq!(h.now().since(start), ms(8));
    assert!(!guard.pending());
    assert_eq!(b.log.len(), 1);

    let buf = &mut [];
    let transfer = guard.transfer(&mut b, &NopHal, message, buf, ms(1));
    assert_send(&transfer);
    println!("timed packet {}", size_of_val(&transfer));
}

#[test]
fn cancelled_standalone_hold_keeps_its_deadline_after_a_prior_operation() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut guard = Dwell::default();
    let start = h.now();
    assert_eq!(
        h.run(guard.run(&h, ms(2), async || Err::<(), _>(Kind::Device))),
        Err(Kind::Device)
    );
    assert!(h.run_within(ms(4), guard.hold(&h, ms(6))).is_none());
    assert!(guard.pending());
    assert!(h.run_within(ms(3), guard.settle(&h)).is_none());
    h.run(guard.settle(&h));
    h.run(guard.hold(&h, ms(0)));
    assert_eq!(h.now().since(start), ms(8));
    assert!(!guard.pending());
}

#[test]
fn uncertain_command_waits_from_recovery() {
    for cancelled in [true, false] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut guard = Dwell::default();
        let mut issued = 0;
        let result = h.run_within(
            ms(4),
            guard.run(&h, ms(10), async || {
                issued += 1;
                if cancelled {
                    delay(&h, ms(5)).await;
                }
                Err::<(), _>(Kind::Device)
            }),
        );
        assert_eq!(result, (!cancelled).then_some(Err(Kind::Device)));
        assert!(guard.pending());
        h.advance(ms(30));
        let start = h.now();
        assert!(h.run_within(ms(1), guard.settle(&h)).is_none());
        h.run(guard.settle(&h));
        assert_eq!(h.now().since(start), ms(10));
        assert_eq!(issued, 1);
        assert!(!guard.pending());
    }
}
