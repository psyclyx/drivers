//! Counterpart selection, external pixel halt and paired crop checks.
mod common;

use common::{SPLIT, frame, id, pair, source};
use csi2::Raw;
use hw::{Window, time::us};
use probe::query::{find_write, writes};
use proptest::prelude::*;
use qcom_csid::{
    Config, Crop, Error, Fault, Halt, Invalid, Mark, Mode, Output, Path, PathIrq, Paths, Receiver,
    Route, State, Unsupported, Wait,
    dual::{Controller, Split},
    regs,
};
use qcom_csid_model::{
    Fault as Injection, SIZE,
    dual::{
        Model,
        Side::{Left, Right},
    },
};
use sim::{Sim, SimMmio};

fn attach(s: &Sim<Model>) -> Controller<Window<SimMmio<Model>>> {
    let windows = [0, SIZE].map(|base| Window::new(s.mmio(), base));
    Controller::new(windows, &source(), id(), SPLIT).unwrap()
}

#[test]
fn linked_resume_and_overlapping_image() {
    let s = pair();
    let mut c = attach(&s);
    assert!(c.irq_handle().is_err());
    s.run(c.configure(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
    c.resume(&s).unwrap();
    let handle = c.irq_handle().unwrap();
    let trace = s.records();
    let first = find_write(&trace, SIZE + regs::PATH_CTRL.offset, |v| v == 12).unwrap();
    let last = find_write(&trace, regs::PATH_CTRL.offset, |v| v == 57).unwrap();
    assert!(first < last);
    let [Some(left), Some(right)] = s.with_device(|m, _| {
        assert_eq!(m.running(), [true; 2]);
        m.frame(frame())
    }) else {
        panic!("missing IPP stripe")
    };
    assert_eq!(
        (left.width, right.width, left.height, right.height),
        (3, 3, 2, 2)
    );
    for row in 0..2 {
        let mut samples = [0; 4];
        Raw::Bits10
            .unpack(&frame().bytes[row * 5..row * 5 + 5], &mut samples)
            .unwrap();
        for i in 0..3 {
            let pos = (row * 3 + i) * 2;
            assert_eq!(&left.bytes[pos..pos + 2], &samples[i].to_le_bytes());
            assert_eq!(&right.bytes[pos..pos + 2], &samples[i + 1].to_le_bytes());
        }
    }
    let irq = handle.take_irq();
    assert!(!irq.is_empty());
    for event in c.on_irq(&s, irq).unwrap() {
        assert_eq!(event.sof, Paths::IPP);
        assert_eq!(event.eof, Paths::IPP);
    }
    let stale = handle.take_irq();
    assert!(stale.is_empty());
    let counts = c.counters(&s).unwrap();
    assert_eq!(counts[0], counts[1]);
    assert_eq!(counts[0].packets, 4);
    assert_eq!(
        s.run(c.timestamp(&s, Mark::Sof)).unwrap().0,
        frame().ticks[0]
    );
    assert_eq!(
        s.run(c.timestamp(&s, Mark::Eof)).unwrap().0,
        frame().ticks[1]
    );

    let mark = s.records().len();
    s.run(c.halt(&s, Halt::Boundary)).unwrap();
    assert_eq!(c.states(), [State::Ready; 2]);
    assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
    let trace = s.records();
    assert_eq!(
        writes(&trace[mark..], SIZE + regs::PATH_CTRL.offset).count(),
        0
    );
    c.resume(&s).unwrap();
    assert_eq!(c.on_irq(&s, stale), Err(Invalid::State.into()));
    let mark = s.records().len();
    s.run(c.halt(&s, Halt::Immediate)).unwrap();
    let trace = s.records();
    let t = &trace[mark..];
    let peer = SIZE + regs::PATH_CTRL.offset;
    let detach = find_write(t, peer, |v| v == 0).unwrap();
    let master = find_write(t, regs::PATH_CTRL.offset, |v| v == 58).unwrap();
    let local = find_write(t, peer, |v| v == 10).unwrap();
    assert!(detach < master && master < local);
    assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn slave_arm_readback_precedes_master_command() {
    let s = pair();
    let mut c = attach(&s);
    s.with_device(|m, _| m.inject(Right, Injection::Drop(regs::PATH_CTRL)));
    s.run(c.configure(&s)).unwrap();
    let mark = s.records().len();
    assert!(matches!(
        c.resume(&s),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(
        writes(&s.records()[mark..], regs::PATH_CTRL.offset).count(),
        0
    );
    assert_eq!(c.states(), [State::Failed; 2]);
    assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
    s.with_device(|m, _| m.inject(Right, Injection::Recover));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn check_crop_latches_before_streaming() {
    for side in [Left, Right] {
        for reg in [regs::IPP_HCROP, regs::IPP_VCROP] {
            let s = pair();
            let mut c = attach(&s);
            s.with_device(|m, _| m.inject(side, Injection::Drop(reg)));
            assert!(
                matches!(s.run(c.start(&s)),Err(Error::Device(Fault::Readback{offset,..})) if offset==reg.offset)
            );
            assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
            s.run(c.stop(&s)).unwrap();
        }
    }
    let s = pair();
    let split = Split {
        crop: Crop {
            top: u16::MAX,
            height: 1,
            ..SPLIT.crop
        },
        ..SPLIT
    };
    let windows = [0, SIZE].map(|base| Window::new(s.mmio(), base));
    let mut c = Controller::new(windows, &source(), id(), split).unwrap();
    s.run(c.start(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn receiver_or_pixel_error_stops_both() {
    for side in [Left, Right] {
        for fault in [
            Injection::Path(Path::Ipp, PathIrq::FIFO),
            Injection::Path(Path::Ipp, PathIrq::IPP_CCIF),
            Injection::Path(Path::Ipp, PathIrq::IPP_DROP_RDI_OVERFLOW),
            Injection::Receiver(Receiver::FIFO3),
        ] {
            let s = pair();
            let mut c = attach(&s);
            s.run(c.start(&s)).unwrap();
            s.with_device(|m, _| m.inject(side, fault));
            assert!(matches!(
                c.poll(&s),
                Err(Error::Device(Fault::Receiver(_) | Fault::Stripe { .. }))
            ));
            assert_eq!(c.states(), [State::Failed; 2]);
            assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
            s.run(c.stop(&s)).unwrap();
            s.run(c.start(&s)).unwrap();
            assert_eq!(s.with_device(|m, _| m.running()), [true; 2]);
            s.run(c.stop(&s)).unwrap();
        }
    }
}

#[test]
fn torn_timestamp_does_not_interrupt_forwarding() {
    let s = pair();
    let mut c = attach(&s);
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        m.inject(Right, Injection::Receiver(Receiver::UNDERFLOW));
        m.inject(Left, Injection::Rollover(Path::Ipp, Mark::Sof, 8));
    });
    c.poll(&s).unwrap();
    assert_eq!(c.errors(), [0, 1]);
    assert!(matches!(
        s.run(c.timestamp(&s, Mark::Sof)),
        Err(Error::Timeout {
            waiting_for: Wait::Timestamp(0),
            ..
        })
    ));
    assert_eq!(c.states(), [State::Running; 2]);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn peer_missing_at_irq_or_counter_read() {
    for side in [Left, Right] {
        for irq in [true, false] {
            let s = pair();
            let mut c = attach(&s);
            s.run(c.start(&s)).unwrap();
            s.with_device(|m, _| m.disconnect(side));
            if irq {
                assert_eq!(c.poll(&s), Err(Error::Gone));
            } else {
                assert_eq!(c.counters(&s), Err(Error::Gone));
            }
            assert!(c.states().contains(&State::Gone));
            assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
            assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
            assert!(c.states().contains(&State::Stopped));
        }
    }
}

#[test]
fn cancelled_boundary_and_stuck_ack_require_quiescence() {
    let s = pair();
    let mut c = attach(&s);
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.run_within(us(10), c.halt(&s, Halt::Boundary)), None);
    assert_eq!(c.states(), [State::Halting, State::Running]);
    assert_eq!(c.resume(&s), Err(Invalid::State.into()));
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Right, Injection::Halt(Path::Ipp)));
    assert!(matches!(
        s.run(c.halt(&s, Halt::Boundary)),
        Err(Error::Timeout {
            waiting_for: Wait::Halt(0),
            ..
        })
    ));
    assert_eq!(c.states(), [State::Failed; 2]);
    assert_eq!(s.with_device(|m, _| m.running()), [false; 2]);
    s.with_device(|m, _| m.inject(Right, Injection::Recover));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn malformed_pair_is_rejected_before_mmio() {
    let s = pair();
    let windows = || [0, SIZE].map(|base| Window::new(s.mmio(), base));
    let routed = source().route(Path::Rdi1, Route::new(id(), Output::Packed));
    assert_eq!(
        Controller::new(windows(), &routed, id(), SPLIT).err(),
        Some(Invalid::Pair.into())
    );
    let fused = Config {
        pixel_pipe: false,
        ..source()
    };
    assert_eq!(
        Controller::new(windows(), &fused, id(), SPLIT).err(),
        Some(Unsupported::Pixel.into())
    );
    assert_eq!(s.records().len(), 0);
}

proptest! {
    #[test]
    fn split_has_exact_border_and_no_gaps(
        width in 2u16..8192,cut in any::<u16>(),left in 0u16..20000,
        pad in proptest::array::uniform2(any::<u8>()),
    ){
        let cut=1+cut%(width-1);
        let border=[u16::from(pad[0]).min(width-cut),u16::from(pad[1]).min(cut)];
        let crop=Crop{width,left,..SPLIT.crop};
        let split=Split{crop,left:cut,border};
        let [l,r]=split.crops().unwrap();
        let ports=split.routes(&source(),id()).unwrap();
        for (index,(expected,mode)) in [(l,Mode::Master),(r,Mode::Slave)].into_iter().enumerate(){
            let program=ports[index].plan().unwrap().program(Path::Ipp).unwrap();
            prop_assert_eq!(program.mode,mode);
            prop_assert_eq!(program.window,Some(expected.words().unwrap()));
        }
        prop_assert_eq!(l.width,cut+border[0]);
        prop_assert_eq!(r.left+border[1],left+cut);
        prop_assert_eq!(r.left+r.width,left+width);
    }

    #[test]
    fn split_rejects_unrepresentable_regions(x in any::<u16>(),width in any::<u16>(),cut in any::<u16>(),pads in proptest::array::uniform2(any::<u16>())){
        let crop=Crop{left:x,width,..SPLIT.crop};
        let s=Split{crop,left:cut,border:pads};
        let ok=u32::from(x)+u32::from(width)<=65536 && cut!=0 && cut<width && pads[0]<=width-cut && pads[1]<=cut;
        prop_assert_eq!(s.crops().is_ok(),ok);
    }
}
