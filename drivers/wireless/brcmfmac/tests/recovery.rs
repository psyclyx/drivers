//! Initialization records, DMA ownership, firmware death and reboot.
mod common;
use brcmfmac::{
    Arena, Buffer, Completion, Control, Device, Fault, Flow, FlowState, Invalid, Poll, Power, Ring,
    Slot, Unsupported, Wake,
    wire::{
        ipc::TRAP_BYTES,
        wl::{Request, code},
    },
};
use brcmfmac_model::{Fault as Inject, ModelConfig, SHARED, Station};
use common::*;
use hw::{BusAddr, DmaBuffer, Segment};

fn report(version: u8, record: u8, state: u8) -> brcmfmac::Result<u8> {
    let (s, mut ctrl, p) = world_with(ModelConfig {
        version,
        ..ModelConfig::default()
    });
    s.run(ctrl.prepare(&s, &p))?;
    s.with_device(|m, _| {
        m.inject(Inject::Startup {
            version: record,
            state,
        });
    });
    s.run(ctrl.boot(&s, &p, &image()))?;
    let res = ctrl.shared().map(|shared| shared.version());
    s.run(ctrl.stop(&s, &p))?;
    res
}

#[test]
fn early_initialization() {
    assert_eq!(report(9, 1, 2), Ok(9));
    assert_eq!(report(7, 0, 3), Ok(7));
    for version in [6, 8, 10] {
        assert_eq!(report(version, 1, 2), Err(Unsupported::Ipc.into()));
    }
    assert_eq!(report(9, 0, 2), Err(Unsupported::Ipc.into()));
    assert_eq!(report(9, 1, 3), Err(Fault::Halt.into()));
    assert_eq!(report(9, 1, 1), Err(Fault::Startup { state: 1 }.into()));
}

fn extended() -> ModelConfig {
    ModelConfig {
        flags2: 1,
        ..ModelConfig::default()
    }
}

#[test]
fn trap_address_range_and_arena_overlap() {
    for (base, enabled) in [(0x1000, true), (0xffff_ff80, false), (0x1_0000_0000, false)] {
        let (s, mut ctrl, p) = world_at(extended(), BusAddr(base));
        s.run(ctrl.prepare(&s, &p)).unwrap();
        s.run(ctrl.boot(&s, &p, &image())).unwrap();
        let shared = ctrl.shared().unwrap();
        assert!(shared.trap_dma());
        let arena = Arena::new(&shared, DEPTHS, 1).unwrap();
        assert!(arena.bytes() > TRAP_BYTES);
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 2];
        let mut d = Device::new(ctrl, s.alloc(arena.bytes(), 128), &mut flows, &mut slots);
        d.start(&s, DEPTHS, Wake::None).unwrap();
        assert_eq!(d.arena().unwrap().trap_offset().is_some(), enabled);
        s.with_device(|m, _| {
            assert_eq!(m.word(SHARED + 84) & (1 << 17) != 0, enabled);
            assert_eq!(
                m.word(SHARED + 88),
                if enabled { (base + 128) as u32 } else { 0 }
            );
            assert_eq!(m.word(SHARED + 92), 0);
        });
        for address in [base - 4, base, base + 128, base + arena.bytes() as u64 - 1] {
            assert_eq!(
                d.post(&s, Buffer::Event, Segment::new(BusAddr(address), 64), 0),
                Err(Invalid::Dma.into())
            );
        }
        d.check_firmware(&s).unwrap();
        s.with_device(brcmfmac_model::BrcmfmacModel::trap);
        assert_eq!(d.check_firmware(&s), Err(Fault::Halt.into()));
        assert_eq!(d.power(), Power::Halted);
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn short_halt_area() {
    let (s, ctrl, p) = booted(extended());
    let arena = Arena::new(&ctrl.shared().unwrap(), DEPTHS, 1).unwrap();
    let dma = s.alloc(arena.bytes() - 1, 128);
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 1];
    let mut d = Device::new(ctrl, dma, &mut flows, &mut slots);
    assert_eq!(d.start(&s, DEPTHS, Wake::None), Err(Invalid::Dma.into()));
    s.run(d.stop(&s, &p)).unwrap();
}

fn setup(s: &S, d: &mut Radio<'_>) {
    s.with_device(|m, _| m.station = Some(Station::new(KEY.source.0, Vec::new())));
    assert_eq!(d.create(s, KEY), Ok(2));
    assert_eq!(
        d.poll(s, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            flow: 2,
            state: FlowState::Open,
            status: 0
        }))
    );
}

fn pending(s: &S, d: &mut Radio<'_>, control: &mut Control<D>) {
    s.with_device(|m, _| m.inject(Inject::Pause));
    control
        .session(d, s, 0, |_| panic!())
        .begin(Request::direct(code::GET_VERSION, &[]), 4)
        .unwrap();
    assert!(control.pending());
    assert!(!d.command().unwrap().2);
}

#[test]
fn halt_drain_reboot_and_resume_traffic() {
    let (s, mut ctrl, p) = world_at(extended(), BusAddr(0x2000));
    s.run(ctrl.prepare(&s, &p)).unwrap();
    s.run(ctrl.boot(&s, &p, &image())).unwrap();
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let mut d = Device::new(ctrl, s.alloc(8192, 128), &mut flows, &mut slots);
    d.start(&s, DEPTHS, Wake::InBand).unwrap();
    let irq = d.controller().irq_handle();
    let mut control = Control::new(s.alloc(128, 128), s.alloc(128, 128));
    setup(&s, &mut d);
    let mut tx = s.alloc(4, 4);
    tx.write_bytes(0, b"data");
    tx.sync_for_device(0, 4);
    let rx = s.alloc(128, 8);
    let event = s.alloc(128, 8);
    pending(&s, &mut d, &mut control);
    d.transmit(&s, 2, &HEADER, 3, segment(&tx), 11).unwrap();
    d.post(&s, Buffer::Receive, segment(&rx), 12).unwrap();
    d.post(&s, Buffer::Event, segment(&event), 13).unwrap();
    let outstanding: Vec<_> = d.outstanding().collect();
    assert_eq!(outstanding.len(), 4);
    let command = d.command().unwrap().0;
    assert_eq!(control.reset_stopped(&d), Err(Invalid::State.into()));
    assert_eq!(d.drain_stopped(|_, _| panic!()), Err(Invalid::State.into()));
    s.with_device(brcmfmac_model::BrcmfmacModel::trap);
    let notice = irq.take_irq().unwrap();
    assert_ne!(notice.0, 0);
    d.on_irq(notice);
    assert_eq!(d.poll(&s, Ring::Transmit), Err(Fault::Halt.into()));
    assert_eq!(d.power(), Power::Halted);
    assert!(d.transmit(&s, 2, &HEADER, 3, segment(&tx), 14).is_err());
    assert_eq!(d.outstanding().collect::<Vec<_>>(), outstanding);
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(d.stop(&s, &p)).unwrap();
    assert_eq!(s.run(d.reload(&s, &p, &image())), Err(Invalid::Busy.into()));
    control.reset_stopped(&d).unwrap();
    let mut reclaimed = Vec::new();
    assert_eq!(
        d.drain_stopped(|id, packet| reclaimed.push((id, packet))),
        Ok(Some(command))
    );
    assert_eq!(reclaimed, outstanding);
    assert_eq!(d.drain_stopped(|_, _| panic!()), Ok(None));
    assert_eq!(d.flow(2).unwrap().state(), FlowState::Free);
    assert_eq!(d.posted(Buffer::Receive), 0);
    s.run(d.reload(&s, &p, &image())).unwrap();
    d.start(&s, DEPTHS, Wake::InBand).unwrap();
    d.on_irq(notice);
    assert_eq!(d.take_pending().0, 0);
    setup(&s, &mut d);
    assert_eq!(
        s.run(control.session(&mut d, &s, 0, |_| panic!()).version()),
        Ok(2)
    );
    d.transmit(&s, 2, &HEADER, 3, segment(&tx), 21).unwrap();
    d.post(&s, Buffer::Receive, segment(&rx), 22).unwrap();
    assert!(s.with_device(|m, cx| m.receive(cx, 0, b"rebooted", 0)));
    assert!(matches!(
        d.poll(&s, Ring::Transmit),
        Ok(Poll::Item(Completion::Transmit { cookie: 21, .. }))
    ));
    assert!(matches!(
        d.poll(&s, Ring::Receive),
        Ok(Poll::Item(Completion::Receive {
            cookie: 22,
            length: 8,
            ..
        }))
    ));
    s.with_device(|m, _| assert_eq!(m.transmitted.len(), 1));
    assert_eq!(d.outstanding().count(), 0);
    s.run(d.stop(&s, &p)).unwrap();
}

#[test]
fn unannounced_reboot_and_stale_command() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    let mut control = Control::new(s.alloc(128, 128), s.alloc(128, 128));
    pending(&s, &mut d, &mut control);
    s.with_device(|m, _| {
        m.restart();
        m.inject(Inject::None);
    });
    assert_eq!(d.check_firmware(&s), Err(Fault::Restart.into()));
    assert_eq!(d.poll(&s, Ring::Control), Err(Fault::Halt.into()));
    s.run(d.stop(&s, &p)).unwrap();
    assert!(d.drain_stopped(|_, _| {}).unwrap().is_some());
    s.run(d.reload(&s, &p, &image())).unwrap();
    d.start(&s, DEPTHS, Wake::None).unwrap();
    assert_eq!(
        s.run(
            control
                .session(&mut d, &s, 0, |_| panic!())
                .finish(&mut [0; 4])
        ),
        Err(Invalid::State.into())
    );
    s.run(d.stop(&s, &p)).unwrap();
    assert_eq!(control.reset_stopped(&d), Err(Invalid::State.into()));
}

#[test]
fn wake_checks_firmware_before_restart_or_irq_unmask() {
    for d3 in [false, true] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 8];
        let (s, mut d, p) = active(&mut flows, &mut slots);
        if d3 {
            s.run(d.suspend(&s, |_| {})).unwrap();
        } else {
            s.run(d.allow_sleep(&s)).unwrap();
            assert!(matches!(
                d.poll(&s, Ring::Control),
                Ok(Poll::Item(Completion::Mailbox(_)))
            ));
            s.run(d.answer_sleep(&s, true)).unwrap();
        }
        s.with_device(|m, _| m.restart());
        let result = if d3 {
            s.run(d.resume(&s))
        } else {
            s.run(d.wake(&s, |_| {}))
        };
        assert_eq!(result, Err(Fault::Restart.into()));
        assert_eq!(d.power(), Power::Halted);
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn removal_preserves_input_ack_and_reclaims_response_once() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut control = Control::new(s.alloc(128, 128), s.alloc(128, 128));
    control
        .session(&mut d, &s, 0, |_| panic!())
        .begin(Request::direct(code::GET_VERSION, &[]), 4)
        .unwrap();
    assert!(matches!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Ack { .. }))
    ));
    assert!(d.command().unwrap().2);
    s.with_device(|m, _| m.vanish());
    assert_eq!(d.check_firmware(&s), Err(brcmfmac::Error::Gone));
    d.release_removed(&s);
    let mut count = 0;
    assert_eq!(d.drain_stopped(|_, _| count += 1), Ok(None));
    assert_eq!(count, 1);
    control.reset_stopped(&d).unwrap();
    assert!(!control.pending());
}
