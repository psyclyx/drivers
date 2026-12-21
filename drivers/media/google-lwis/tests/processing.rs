//! Native row, packet and terminal events with independent IRQ owners.
mod common;

use common::{FINISH, processing::*};
use google_lwis::{
    Bank, Config, Controller, Entry, Error, Fault, Invalid, Response, State as Bus, Wait,
    zuma::{
        map::{Pdma, Region},
        processing::{Bayer, Completion, Frame, Front, MAX, Processor, Scale, Stage, State},
    },
};
use google_lwis_model::processing::{Error as ModelError, Fault as Injection, abort, windows};
use hw::{Bound, time::us};
use proptest::prelude::*;

fn frame(done: Completion) -> Frame {
    let Completion::Frame(f) = done else {
        panic!("unexpected abort")
    };
    f
}

#[test]
fn command_exit_precedes_data_and_frame_end() {
    for stage in [BAYER, PHASE, GSE, MERGE] {
        let s = world(stage);
        let mut storage = Storage::new();
        let mut c = bring_up(&s, &mut storage);
        assert_eq!(c.stage(), stage);
        assert_eq!(c.prefix(), 6);
        assert_eq!(c.packet_bytes(), 64);
        let mut packet = [0x91; 64];
        c.submit(&s, &mut program(), &mut packet).unwrap();
        assert!(s.irq_asserted());
        assert!(c.pending());
        assert!(c.completed().is_none());
        assert_eq!(
            c.submit(&s, &mut program(), &mut packet),
            Err(Invalid::State.into())
        );
        let input = c.slot(0).unwrap().span().address();
        let output = c.slot(1).unwrap().span().address();
        assert_eq!(&packet[0..4], &(input.0 as u32).to_le_bytes());
        assert_eq!(&packet[4..8], &[0x91; 4]);
        assert_eq!(&packet[8..12], &((input.0 >> 32) as u32).to_le_bytes());
        assert_eq!(&packet[16..20], &((output.0 >> 4) as u32).to_le_bytes());
        assert_eq!(&packet[20..], &[0x91; 44]);

        let handler = c.irq_handle().unwrap();
        assert_eq!(c.on_irq(&s, handler.take_irq()).unwrap(), None);
        assert!(handler.take_irq().unwrap().is_none());
        s.advance(us(13));
        assert_eq!(c.on_irq(&s, handler.take_irq()).unwrap(), None);
        if stage == MERGE {
            assert_ne!(c.status(0).unwrap().events & 16, 0);
        } else {
            assert_eq!(c.status(2).unwrap().events, 3);
        }
        s.with_device(|m, _| {
            assert_eq!(m.input(2), Some(packet.as_slice()));
            assert!(m.input(0).is_none());
        });
        s.advance(us(13));
        assert_eq!(c.on_irq(&s, handler.take_irq()).unwrap(), None);
        assert!(c.pending());
        assert_ne!(c.waiting(), 0);
        assert!(c.exchange(1, &mut slot(&s, command()[1])).is_err());
        s.with_device(|m, _| {
            assert_eq!(m.input(0).unwrap(), &[0x35; 32]);
            assert_eq!(m.address(0), Some(input));
            assert_eq!(m.address(1), Some(output));
            assert_eq!(m.error(), None);
        });
        s.advance(us(13));
        let done = frame(c.on_irq(&s, handler.take_irq()).unwrap().unwrap());
        assert_eq!(c.waiting(), 0);
        assert_eq!(c.completed(), Some(done));
        assert_eq!(done.serial(), 1);
        assert!(!c.pending());
        assert!(!s.irq_asserted());
        let mut received = [0; 32];
        c.read(&s, done, 1, 0, &mut received).unwrap();
        assert_eq!(received, [0x35; 32]);
        for i in 0..stage.count() {
            let status = c.status(i).unwrap();
            assert_eq!((status.lost, status.faults, status.missing), (0, 0, 0));
        }
        assert!(c.status(stage.count()).is_none());
        let mut replacement = slot(&s, command()[1]);
        c.exchange(1, &mut replacement).unwrap();
        assert_eq!(replacement.span().address(), output);
        assert_eq!(
            c.read(&s, done, 1, 0, &mut received),
            Err(Invalid::Lease.into())
        );
        c.input(&s, 0, 0, &[0xda; 32]).unwrap();
        c.submit(&s, &mut program(), &mut packet).unwrap();
        let next = frame(s.run(c.finish(&s, FINISH)).unwrap());
        assert_eq!(next.serial(), 2);
        c.read(&s, next, 1, 0, &mut received).unwrap();
        assert_eq!(received, [0xda; 32]);
        assert_eq!(
            c.read(&s, done, 1, 0, &mut received),
            Err(Invalid::Lease.into())
        );
        c.stop(&s).unwrap();
    }
}

#[test]
fn direct_launch_on_every_engine_and_inverted_alignment_mask() {
    let front = Front {
        command: None,
        diagnostics: false,
        batch: false,
        ..FRONT
    };
    for stage in [
        Stage::Bayer {
            front,
            outputs: Bayer::AWB_STATS | Bayer::PRE_LSC_AE_STATS | Bayer::BAYER1_WDMA,
        },
        Stage::Phase(front),
        Stage::Gse {
            core: CORE,
            command: false,
            outputs: Scale::SCALER1 | Scale::WDMA1,
        },
        ALIGN,
        Stage::Merge {
            core: CORE,
            loader: false,
        },
    ] {
        let s = world(stage);
        let mut storage = Storage::new();
        let mut c = storage.attach(&s, s.mmio(), direct()).unwrap();
        c.start(&s).unwrap();
        if stage == ALIGN {
            assert_eq!(s.with_device(|m, _| m.word(0x44)), !7);
            assert_eq!(s.with_device(|m, _| m.word(0xc4)), 3);
            assert_eq!(s.with_device(|m, _| m.word(0xd0)), 3);
        }
        c.input(&s, 0, 24, &[0x58; 8]).unwrap();
        c.submit(&s, &mut program(), &mut []).unwrap();
        let done = frame(s.run(c.finish(&s, FINISH)).unwrap());
        let mut bytes = [0; 8];
        c.read(&s, done, 1, 24, &mut bytes).unwrap();
        assert_eq!(bytes, [0x58; 8]);
        c.stop(&s).unwrap();
        assert_eq!(c.bus_state(), Bus::Stopped);
        if stage == ALIGN {
            assert_eq!(s.with_device(|m, _| m.word(0x44)), u32::MAX);
        }
    }
}

#[test]
fn pdma_and_wrapper_may_be_separate_windows() {
    let dma = Pdma {
        core: Region::block(1),
        wrapper: Region::block(2),
        context: 1,
    };
    let front = Front {
        context: 4,
        command: Some(dma),
        diagnostics: false,
        ..FRONT
    };
    let stage = Stage::Bayer {
        front,
        outputs: Bayer::MERGE6,
    };
    let s = world(stage);
    let mut banks = [Bank::EMPTY; MAX];
    let mut votes = [0; MAX];
    let io = Controller::new(
        windows(&s.mmio()),
        &mut votes,
        Config::new(9, stage.banks(&mut banks).unwrap()),
    )
    .unwrap();
    let mut c = Processor::new(io, stage, command().map(|op| slot(&s, op))).unwrap();
    c.start(&s).unwrap();
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    assert_eq!(frame(s.run(c.finish(&s, FINISH)).unwrap()).serial(), 1);
    assert_eq!(c.status(2).unwrap().events, 3);
    assert_eq!(c.status(1).unwrap().events, 0x2800_0007);
    c.stop(&s).unwrap();
}

#[test]
fn a_dma_error_wins_over_simultaneous_completion_and_requires_recovery() {
    for (stage, bank, bits) in [
        (BAYER, 0, 1 << 8),
        (BAYER, 1, 1 << 28),
        (BAYER, 5, 1 << 9),
        (PHASE, 1, 1 << 9),
        (GSE, 0, 1 << 19),
        (GSE, 1, 1 << 11),
        (GSE, 3, 4),
        (GSE, 4, 8),
        (GSE, 6, 1 << 8),
        (MERGE, 0, 1 << 28),
        (MERGE, 1, 8),
        (MERGE, 2, 4),
    ] {
        let s = world(stage);
        let mut storage = Storage::new();
        let mut c = bring_up(&s, &mut storage);
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        s.advance(us(37));
        s.with_device(|m, _| m.inject(Injection::Source(bank, bits)));
        assert_eq!(
            c.poll(&s),
            Err(Fault::Processing {
                bank,
                causes: bits,
                lost: 0
            }
            .into())
        );
        assert_eq!(c.state(), State::Failed);
        assert!(c.pending());
        assert!(c.completed().is_none());
        assert_eq!(c.status(bank).unwrap().faults, bits);
        assert!(c.stop(&s).is_err());
        if stage.can_abort() {
            c.abort(&s, &[abort()]).unwrap();
            assert_eq!(s.run(c.finish(&s, FINISH)), Ok(Completion::Aborted));
            assert!(c.completed().is_none());
            c.stop(&s).unwrap();
        } else {
            assert_eq!(c.abort(&s, &[abort()]), Err(Invalid::Pipeline.into()));
            s.with_device(|m, _| m.reset());
            c.after_reset(&s).unwrap();
        }
        assert!(!c.pending());
    }
}

#[test]
fn security_mute_and_access_errors_leave_alignment_pinned() {
    for (index, bit) in [(1, 1), (2, 1), (2, 2)] {
        let s = world(ALIGN);
        let mut storage = Storage::new();
        let mut c = storage.attach(&s, s.mmio(), direct()).unwrap();
        c.start(&s).unwrap();
        c.submit(&s, &mut program(), &mut []).unwrap();
        s.advance(us(40));
        s.with_device(|m, _| m.inject(Injection::Source(index, bit)));
        assert!(matches!(
            c.poll(&s),
            Err(Error::Device(Fault::Processing { .. }))
        ));
        assert!(c.pending());
        assert!(!s.irq_asserted());
        assert_eq!(
            s.with_device(|m, _| m.word(if index == 1 { 0xc0 } else { 0xcc })),
            0
        );
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }
}

#[test]
fn ambiguous_end_or_overflow_without_an_edge_is_fatal() {
    for inject in [Injection::Source(1, 2), Injection::Overflow(1, 2)] {
        let s = world(BAYER);
        let mut storage = Storage::new();
        let mut c = bring_up(&s, &mut storage);
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        if matches!(inject, Injection::Source(_, _)) {
            s.advance(us(45));
        }
        s.with_device(|m, _| m.inject(inject));
        assert_eq!(
            c.poll(&s),
            Err(Fault::Processing {
                bank: 1,
                causes: 0,
                lost: 2
            }
            .into())
        );
        assert!(c.pending());
        assert_eq!(c.status(1).unwrap().overflow, 2);
        c.abort(&s, &[abort()]).unwrap();
        assert_eq!(s.run(c.finish(&s, FINISH)), Ok(Completion::Aborted));
    }
    let s = world(GSE);
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage);
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    assert_eq!(c.poll(&s), Ok(None));
    s.with_device(|m, _| m.inject(Injection::Source(0, 1 << 6)));
    assert_eq!(
        c.poll(&s),
        Err(Fault::Processing {
            bank: 0,
            causes: 0,
            lost: 1 << 6
        }
        .into())
    );
    assert_eq!(c.status(0).unwrap().repeated, 1 << 6);
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
}

#[test]
fn abort_collects_both_flush_and_reset_without_reusing_old_irq() {
    for stage in [BAYER, PHASE, GSE] {
        let s = world(stage);
        let mut storage = Storage::new();
        let mut c = bring_up(&s, &mut storage);
        s.with_device(|m, _| m.inject(Injection::StallEnd));
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        let old = c.irq_handle().unwrap();
        s.advance(us(40));
        let observation = old.take_irq();
        c.abort(&s, &[abort()]).unwrap();
        assert_eq!(c.on_irq(&s, observation), Err(Invalid::Lease.into()));
        s.advance(us(13));
        assert_eq!(c.poll(&s), Ok(None));
        assert!(c.pending());
        assert_eq!(c.status(4).unwrap().missing, 1);
        assert_eq!(s.run(c.finish(&s, FINISH)), Ok(Completion::Aborted));
        assert_eq!(c.status(4).unwrap().events, 3);
        assert!(!c.pending());
        s.with_device(|m, _| m.inject(Injection::Recover));
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        assert_eq!(frame(s.run(c.finish(&s, FINISH)).unwrap()).serial(), 3);
        c.stop(&s).unwrap();
    }
}

#[test]
fn cancellation_partial_abort_and_lost_command_retain_ownership() {
    let s = world(PHASE);
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage);
    let mut out = Response::empty();
    assert_eq!(
        s.run_within(us(5), c.configure(&s, &[Entry::Wait(us(30))], &mut out)),
        None
    );
    c.cancel_setup(&s).unwrap();
    s.with_device(|m, _| m.inject(Injection::Suppress(2, 1)));
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    assert_eq!(s.run_within(us(3), c.finish(&s, FINISH)), None);
    assert_eq!(
        s.run(c.finish(&s, Bound::new(us(10), us(0)))),
        Err(Invalid::Interval.into())
    );
    assert!(matches!(
        s.run(c.finish(&s, FINISH)),
        Err(Error::Timeout {
            waiting_for: Wait::Processing,
            ..
        })
    ));
    assert_eq!(c.waiting(), 1 << 2);
    assert!(c.pending());
    s.with_device(|m, _| m.inject(Injection::StallAbort));
    c.abort(&s, &[abort()]).unwrap();
    assert!(s.run(c.finish(&s, FINISH)).is_err());
    assert_eq!(c.state(), State::Aborting);
    assert_eq!(c.status(1).unwrap().missing, 1 << 7);
    assert_eq!(c.status(4).unwrap().missing, 1);
    assert!(c.pending());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    c.start(&s).unwrap();
    assert!(!c.pending());
    c.stop(&s).unwrap();
}

#[test]
fn simultaneous_contexts_cannot_consume_each_others_ticket_or_irq() {
    let a = world(PHASE);
    let b = world(Stage::Phase(Front {
        context: 0,
        ..FRONT
    }));
    let (mut left, mut right) = (Storage::new(), Storage::new());
    let (mut x, mut y) = (bring_up(&a, &mut left), bring_up(&b, &mut right));
    x.submit(&a, &mut program(), &mut [0; 64]).unwrap();
    y.submit(&b, &mut program(), &mut [0; 64]).unwrap();
    let handler = x.irq_handle().unwrap();
    let pending = handler.take_irq();
    assert_eq!(y.on_irq(&b, pending), Err(Invalid::Lease.into()));
    let done = frame(a.run(x.finish(&a, FINISH)).unwrap());
    let other = frame(b.run(y.finish(&b, FINISH)).unwrap());
    assert_eq!(done.serial(), other.serial());
    assert_eq!(
        y.read(&b, done, 1, 0, &mut [0; 4]),
        Err(Invalid::Lease.into())
    );
}

#[test]
fn mask_readback_and_removal() {
    let s = world(PHASE);
    let mut storage = Storage::new();
    let mut c = storage.attach(&s, s.mmio(), command()).unwrap();
    s.with_device(|m, _| {
        m.inject(Injection::Stuck(
            FRONT.core.phase(2).unwrap()[1].registers.unwrap().mask,
        ));
    });
    assert!(matches!(
        c.start(&s),
        Err(Error::Device(Fault::Mask { bank: 1, .. }))
    ));
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    c.start(&s).unwrap();
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(c.bus_state(), Bus::Gone);
    assert!(c.pending());
    assert_eq!(c.after_reset(&s), Err(Error::Gone));
    assert!(!c.pending());
}

#[test]
fn bad_pointer_on_the_bus_causes_packet_fault() {
    let s = world(BAYER);
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage);
    let pointer = google_lwis_model::processing::pointer(3);
    s.with_device(|m, _| m.inject(Injection::Stuck(pointer.high.unwrap().offset)));
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, FINISH)),
        Err(Fault::Processing {
            bank: 3,
            causes: 1,
            lost: 0
        }
        .into())
    );
    assert_eq!(s.with_device(|m, _| m.error()), Some(ModelError::Address));
    assert!(c.pending());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
}

proptest! {
    #[test]
    fn one_late_bayer_output_holds_the_whole_job(
        context in 0u8..5, packet in 0u8..5, bit in 4..28u32, selected in any::<u32>(),
        batch in any::<bool>(), diagnostics in any::<bool>(),
    ) {
        let late=1u32<<bit;
        let outputs=Bayer((selected&0x0fff_fff0)|late);
        let front=Front{core:CORE,context,command:Some(Pdma{context:packet,..PDMA}),batch,diagnostics};
        let s=world(Stage::Bayer{front,outputs});
        let mut storage=Storage::new();
        let mut c=bring_up(&s,&mut storage);
        s.with_device(|m,_|m.inject(Injection::Suppress(1,late)));
        c.submit(&s,&mut program(),&mut [0;64]).unwrap();
        let timeout=s.run(c.finish(&s,FINISH));
        prop_assert!(matches!(timeout,Err(Error::Timeout{waiting_for:Wait::Processing,..})),"{timeout:?}");
        prop_assert_eq!(c.waiting(),2);
        prop_assert_eq!(c.status(1).unwrap().missing,late);
        prop_assert!(c.pending());
        prop_assert!(c.completed().is_none());
        s.with_device(|m,_| {
            m.inject(Injection::Recover);
            m.inject(Injection::Source(1,late));
        });
        let f=frame(s.run(c.finish(&s,FINISH)).unwrap());
        prop_assert_eq!(f.serial(),1);
        let mut received=[0;32];
        c.read(&s,f,1,0,&mut received).unwrap();
        prop_assert_eq!(received,[0x35;32]);
        c.stop(&s).unwrap();
    }
}
