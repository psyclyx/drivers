//! Joint write bus, side-band errors and paired frame ownership.
mod common;
use common::dual::*;
use csi2::Raw;
use hw::{DmaBuffer, time::us};
use probe::query::find_write;
use qcom_tfe::{
    Error, Fault, Frame, Invalid, Outputs, Port, Sampling, State, Sync, Wait,
    dual::Side::{Left, Right},
    regs,
};
use qcom_tfe_model::{Fault as Injection, SIZE};

fn image(c: &Host, s: &sim::Sim<qcom_tfe_model::dual::Model>, f: Frame, seeds: [u8; 2]) {
    for row in 0..3 {
        let mut bytes = [0; 15];
        c.read(s, f, Port::Full, Left, row * 24, &mut bytes)
            .unwrap();
        let mut pixels = [0; 12];
        Raw::Bits10.unpack(&bytes, &mut pixels).unwrap();
        let expected = core::array::from_fn(|i| {
            if i < 8 {
                u16::from(seeds[0]) + (row * 8 + i) as u16
            } else {
                u16::from(seeds[1]) + (row * 4 + i - 8) as u16
            }
        });
        assert_eq!(pixels, expected);
        let mut plain = [0; 24];
        c.read(s, f, Port::RawDump, Right, row * 24, &mut plain)
            .unwrap();
        for (v, word) in pixels.iter().zip(plain.as_chunks::<2>().0) {
            assert_eq!(u16::from_le_bytes(*word), v << 6);
        }
    }
}

#[test]
fn stripe_order_and_distinct_statistics() {
    let s = world();
    let mut c = bring_up(&s);
    assert_eq!(c.config(Left).sync(), Sync::Master(IDS[1]));
    assert_eq!(c.config(Right).sync(), Sync::Slave(IDS[0]));
    c.tune([&[[0x2660, 0x44]], &[[0x2660, 0x23]]]).unwrap();
    let handle = c.irq_handle().unwrap();
    let f = c.submit(&s).unwrap();
    assert_eq!(c.held(), 1);
    assert_eq!(c.tune([&[], &[]]), Err(Invalid::Busy.into()));
    for reg in [regs::GLOBAL_RESET_CMD, regs::REG_UPDATE_CMD] {
        let t = s.records();
        let first = find_write(&t, SIZE + reg.offset, |v| v != 0).unwrap();
        let last = find_write(&t, reg.offset, |v| v != 0).unwrap();
        assert!(first < last);
    }
    s.with_device(|m, _| {
        assert_eq!(m.error(), None);
        for (side, value) in [(Left, 0x44), (Right, 0x23)] {
            assert_eq!(m.engine(side).word(regs::IQ_CHANNEL_GAIN), value);
            assert_eq!(m.engine(side).queued(0), 1);
        }
    });
    let ev = c.on_irq(&s, handle.take_irq()).unwrap();
    assert_eq!(ev.updates, 1);
    assert_eq!(send(&s, Right, 93).written, 0x33);
    assert_eq!(c.poll(&s).unwrap().ready, 0);
    assert_eq!(c.plane(&s, f, Port::Awb, Right), Err(Invalid::Busy.into()));
    assert_eq!(c.release(f), Err(Invalid::Busy.into()));
    assert_eq!(send(&s, Left, 17).written, 0x33);
    assert!(s.irq_asserted());
    let irq = handle.take_irq();
    let left = irq.side(Left).unwrap();
    let right = irq.side(Right).unwrap();
    assert_eq!(left.groups(), 0xb);
    assert_eq!(left.groups(), right.groups());
    assert_eq!(left.consumed(Port::Full), right.consumed(Port::Full));
    assert_ne!(left.consumed(Port::Awb), right.consumed(Port::Awb));
    assert_eq!(c.on_irq(&s, irq).unwrap().ready, 1);
    assert!(!s.irq_asserted());
    assert!(handle.take_irq().is_empty());
    assert!(c.pending(f).unwrap().is_empty());
    image(&c, &s, f, [17, 93]);
    for (side, seed) in [(Left, 17), (Right, 93)] {
        let mut awb = [0; 24];
        c.read(&s, f, Port::Awb, side, 0, &mut awb).unwrap();
        assert_eq!(awb, [seed; 24]);
        let mut exposure = [0; 16];
        c.read(&s, f, Port::Exposure, side, 0, &mut exposure)
            .unwrap();
        assert_eq!(exposure, [seed ^ 0xff; 16]);
        let plane = c.plane(&s, f, Port::Awb, side).unwrap();
        assert_eq!(plane.len, if side == Left { 32 } else { 80 });
        let p = c.view(&s, f, Port::Awb, side).unwrap();
        assert_eq!(p.len(), plane.len as usize);
        assert_eq!(p.bus_addr(), plane.addr);
    }
    assert_eq!(
        c.plane(&s, f, Port::Full, Left),
        c.plane(&s, f, Port::Full, Right)
    );
    assert_eq!(
        c.read(&s, f, Port::Exposure, Right, 79, &mut [0; 2]),
        Err(Invalid::Buffer.into())
    );
    c.release(f).unwrap();
    assert_eq!(c.pending(f), Err(Invalid::Frame.into()));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn double_buffer_and_coalesced_completions() {
    let s = world();
    let cfg = pair(Sampling {
        period: 2,
        frames: 3,
        interrupts: 2,
    });
    let mut c = attach(&s, &cfg);
    s.run(c.start(&s)).unwrap();
    let a = c.submit(&s).unwrap();
    let b = c.submit(&s).unwrap();
    assert_eq!(c.submit(&s), Err(Invalid::Full.into()));
    deliver(&s);
    assert_eq!(c.poll(&s).unwrap().ready, 0);
    assert_eq!(c.pending(a).unwrap(), Outputs::FULL | Outputs::RAW_DUMP);
    assert!(c.view(&s, a, Port::Full, Left).is_err());
    assert!(c.view(&s, a, Port::Awb, Right).is_ok());
    send(&s, Left, 44);
    assert_eq!(c.poll(&s).unwrap().ready, 0);
    send(&s, Right, 4);
    assert_eq!(c.poll(&s).unwrap().ready, 3);
    image(&c, &s, a, [17, 93]);
    image(&c, &s, b, [44, 4]);
    c.release(b).unwrap();
    c.release(a).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn half_a_frame_never_releases_the_shared_mapping() {
    let s = world();
    let mut c = bring_up(&s);
    let f = c.submit(&s).unwrap();
    send(&s, Left, 17);
    assert_eq!(s.run_within(us(50), c.wait(&s, f)), None);
    assert!(matches!(
        s.run(c.wait(&s, f)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert_eq!(c.held(), 1);
    assert_eq!(c.plane(&s, f, Port::Full, Left), Err(Invalid::Busy.into()));
    send(&s, Right, 93);
    s.run(c.wait(&s, f)).unwrap();
    image(&c, &s, f, [17, 93]);
    c.release(f).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn a_skewed_last_consumed_address_blocks_both_stripes() {
    let s = world();
    let mut c = bring_up(&s);
    let old = c.irq_handle().unwrap();
    let a = c.submit(&s).unwrap();
    c.submit(&s).unwrap();
    let next = sim::DMA_BASE.0 as u32 + c.layout(Right).slot_bytes as u32;
    s.with_device(|m, _| m.inject(Right, Injection::Address(next)));
    deliver(&s);
    let snapshot = old.take_irq();
    let stale = old.take_irq();
    assert!(matches!(
        c.on_irq(&s, snapshot),
        Err(Error::Device(Fault::Skew { wm: 0, .. }))
    ));
    assert_eq!(c.states(), [State::Failed; 2]);
    assert_eq!(c.held(), 2);
    assert!(c.view(&s, a, Port::Awb, Left).is_err());
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.held(), 0);
    let new = c.submit(&s).unwrap();
    assert_ne!(new, a);
    assert_eq!(c.on_irq(&s, stale), Err(Invalid::Frame.into()));
    deliver(&s);
    s.run(c.wait(&s, new)).unwrap();
    c.release(new).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn secondary_error_wins_even_with_master_done() {
    for side in [Left, Right] {
        let s = world();
        let mut c = bring_up(&s);
        let f = c.submit(&s).unwrap();
        deliver(&s);
        s.with_device(|m, _| m.inject(side, Injection::Input(1 << 8, 1)));
        assert!(matches!(
            c.poll(&s),
            Err(Error::Device(Fault::Interrupt { .. }))
        ));
        assert_eq!(c.states(), [State::Failed; 2]);
        assert!(c.release(f).is_err());
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn disconnect_disables_surviving_peer() {
    for side in [Left, Right] {
        let s = world();
        let mut c = bring_up(&s);
        let f = c.submit(&s).unwrap();
        s.with_device(|m, _| m.disconnect(side));
        assert_eq!(c.poll(&s), Err(Error::Gone));
        let peer = if side == Left { Right } else { Left };
        assert_eq!(c.states()[side as usize], State::Gone);
        assert_eq!(c.states()[peer as usize], State::Failed);
        s.with_device(|m, _| assert_eq!(m.engine(peer).word(regs::WM_CFG), 0));
        assert_eq!(c.release(f), Err(Error::Gone));
        assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
        assert_eq!(c.states()[peer as usize], State::Stopped);
    }
}

#[test]
fn cancelled_start_and_failed_primary_reset() {
    let s = world();
    let mut c = attach(&s, &pair(Sampling::EVERY));
    assert_eq!(s.run_within(us(199), c.start(&s)), None);
    assert_eq!(c.states(), [State::Resetting, State::Running]);
    assert!(c.submit(&s).is_err());
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.inject(Left, Injection::Stuck));
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert_eq!(c.states(), [State::Failed, State::Stopped]);
    s.with_device(|m, _| m.inject(Left, Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn invalid_command_batches_never_publish() {
    let s = world();
    let mut c = bring_up(&s);
    let bases = [0x20000, 0x10000];
    let never = |_: &[u32]| -> Result<(), ()> { panic!() };
    let before = s.records().len();
    let mut buf = [0; 128];
    assert_eq!(
        c.tune([&[[0x2660, 1]], &[[0, 0]]]),
        Err(Invalid::Tuning(0).into())
    );
    assert_eq!(
        c.submit_cdm(&s, [0, 0x4000], [&[]; 2], &mut buf, never),
        Err(Invalid::Commands.into())
    );
    assert_eq!(
        c.submit_cdm(&s, bases, [&[[0, 1]], &[]], &mut buf, never),
        Err(Invalid::Tuning(0).into())
    );
    assert_eq!(
        c.submit_cdm(&s, bases, [&[]; 2], &mut buf[..64], never),
        Err(Invalid::Commands.into())
    );
    assert_eq!(s.records().len(), before);
    let e: Result<(_, ()), _> = c
        .submit_cdm(&s, bases, [&[]; 2], &mut buf, |_| Err(7))
        .unwrap();
    assert_eq!(e, Err(7));
    assert_eq!(c.held(), 0);
    let f = c.submit(&s).unwrap();
    deliver(&s);
    s.run(c.wait(&s, f)).unwrap();
    c.release(f).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn partial_stop_keeps_every_lease_until_both_resets() {
    let s = world();
    let mut c = bring_up(&s);
    let f = c.submit(&s).unwrap();
    assert_eq!(s.run_within(us(201), c.stop(&s)), None);
    assert_eq!(c.states(), [State::Stopped, State::Resetting]);
    assert_eq!(c.held(), 1);
    assert!(c.release(f).is_err());
    s.with_device(|m, _| m.inject(Right, Injection::Stuck));
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert_eq!(c.states(), [State::Stopped, State::Failed]);
    assert_eq!(c.held(), 1);
    s.with_device(|m, _| m.inject(Right, Injection::Recover));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.held(), 0);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.pending(f), Err(Invalid::Frame.into()));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn composite_registers_must_latch_before_dma() {
    for side in [Left, Right] {
        for reg in [
            regs::BUS_COMP_CFG_0,
            regs::BUS_COMP_CFG_1,
            regs::BUS_IRQ_MASK,
        ] {
            let s = world();
            let mut c = attach(&s, &pair(Sampling::EVERY));
            s.with_device(|m, _| m.inject(side, Injection::Drop(reg)));
            assert_eq!(s.run(c.start(&s)), Err(Fault::Readback(reg.offset).into()));
            assert!(c.submit(&s).is_err());
            assert_eq!(c.held(), 0);
            s.run(c.stop(&s)).unwrap();
        }
    }
}
