//! DMA packet safety and one-shot completion arbitration.
use super::{Alignment, Bayer, Front, MAX, Patch, Scale, Stage, Status, status::Report};
use crate::{
    Span,
    zuma::map::{Pdma, Region},
};
use hw::BusAddr;

const CORE: Region = Region::block(0);
fn front(command: bool) -> Front {
    Front {
        core: CORE,
        context: kani::any(),
        command: command.then(|| Pdma {
            core: Region::block(1),
            wrapper: Region::block(2),
            context: kani::any(),
        }),
        diagnostics: kani::any(),
        batch: kani::any(),
    }
}

#[kani::proof]
fn front_contexts() {
    let ctx: u8 = kani::any();
    assert!(CORE.bayer(ctx).is_ok() == (ctx < 5));
    assert!(CORE.phase(ctx).is_ok() == (ctx < 4));
    let p = Pdma {
        core: Region::block(1),
        wrapper: Region::block(2),
        context: ctx,
    };
    assert!(p.banks().is_ok() == (ctx < 5));
    let f = front(kani::any());
    let b = Stage::Bayer {
        front: f,
        outputs: Bayer(0),
    };
    assert!(b.count() == Stage::Phase(f).count());
    assert!(b.count() <= MAX);
    assert!(b.command() == (b.count() >= 5));
}

fn words(bytes: [u8; 8]) -> (u32, u32) {
    let [a, b, c, d, e, f, g, h] = bytes;
    (
        u32::from_le_bytes([a, b, c, d]),
        u32::from_le_bytes([e, f, g, h]),
    )
}

#[kani::proof]
#[kani::unwind(6)]
fn packet_precision_or_no_change() {
    let addr: u64 = kani::any();
    let len = usize::from(kani::any::<u16>());
    let shift: u8 = kani::any();
    let split: bool = kani::any();
    let patch = Patch {
        low: 4,
        high: split.then_some(0),
        shift,
    };
    let mut bytes = [0x3c; 8];
    if let Ok(span) = Span::new(BusAddr(addr), len, 0, len) {
        let wrote = patch.write(&mut bytes, span).is_ok();
        let (hi, lo) = words(bytes);
        if wrote {
            assert!(shift <= 31);
            let high = if split {
                u64::from(hi)
            } else {
                assert!(hi == 0x3c3c_3c3c);
                0
            };
            assert!(((high << 32) | u64::from(lo)) << shift == addr);
        } else {
            assert!(hi == 0x3c3c_3c3c && lo == 0x3c3c_3c3c);
        }
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn packet_field_isolation() {
    let low: usize = kani::any();
    let high: usize = kani::any();
    let patch = Patch {
        low,
        high: Some(high),
        shift: 0,
    };
    let mut bytes = [0xa5; 8];
    let span = Span::new(BusAddr(1), 64, 0, 64).unwrap();
    let written = patch.write(&mut bytes, span).is_ok();
    let (a, b) = words(bytes);
    assert!(written == ((low == 0 && high == 4) || (low == 4 && high == 0)));
    if !written {
        assert!(a == 0xa5a5_a5a5 && b == 0xa5a5_a5a5);
    }
}

// One proof for each front. The number of banks depends on it, and a known
// number is much easier than any number.
#[kani::proof]
#[kani::unwind(9)]
fn bayer_retirement() {
    bayer_retires(false, false);
}
#[kani::proof]
#[kani::unwind(9)]
fn bayer_retirement_with_command() {
    bayer_retires(true, false);
}
#[kani::proof]
#[kani::unwind(9)]
fn bayer_retirement_with_diagnostics() {
    bayer_retires(false, true);
}
#[kani::proof]
#[kani::unwind(9)]
fn bayer_retirement_with_both() {
    bayer_retires(true, true);
}
fn bayer_retires(command: bool, diagnostics: bool) {
    let front = Front {
        diagnostics,
        ..front(command)
    };
    let outputs = Bayer(kani::any::<u32>() & 0x0fff_fff0);
    let stage = Stage::Bayer { front, outputs };
    let mut report = Report::new(stage, false);
    let mut irq = [[0; 2]; MAX];
    irq[0] = kani::any();
    irq[1] = kani::any();
    irq[2] = kani::any();
    if let Ok(done) = report.accumulate(stage, false, &irq) {
        let eof = 2 | (u32::from(front.batch) << 2) | outputs.0;
        assert!(
            done == (irq[0][0] & 2 != 0
                && irq[1][0] & eof == eof
                && (!command || irq[2][0] & 1 != 0))
        );
        assert!(irq[0][0] & 0x7f8 == 0 && irq[1][0] & 0x1000_0008 == 0);
        assert!(irq[0][1] & 2 == 0 && irq[1][1] & eof == 0);
        if command {
            assert!(irq[2][1] & 1 == 0);
        }
    }
}

#[kani::proof]
fn gse_duplicate_or_overflow_is_sticky() {
    let outputs = Scale(kani::any::<u32>() & 0x3f);
    let stage = Stage::Gse {
        core: CORE,
        outputs,
        command: kani::any(),
    };
    let rule = stage.rule(0, false);
    let mut status = Status::default();
    let [a, b, c, d]: [u32; 4] = kani::any();
    status.apply(rule, a, b);
    status.apply(rule, c, d);
    let outputs = outputs.0 | 0x80;
    assert!(status.missing == outputs & !(a | c));
    assert!(status.repeated == a & c);
    assert!(status.faults == (a | c) & 0x1fff_f800);
    assert!(status.lost & outputs == (b | d | (a & c)) & outputs);
}

#[kani::proof]
fn temporal_completion() {
    let outputs = Alignment(kani::any::<u32>() & 7);
    let loader: bool = kani::any();
    let merge = Stage::Merge { core: CORE, loader };
    let align = Stage::Align {
        core: CORE,
        outputs,
    };
    assert!(!merge.can_abort() && !align.can_abort());
    let events: u32 = kani::any();
    let mut status = Status::default();
    status.apply(align.rule(0, false), events, 0);
    assert!((status.missing == 0) == (outputs.0 & events == outputs.0));
    let mut status = Status::default();
    status.apply(merge.rule(0, false), events, 0);
    assert!((status.missing == 0) == (events & 2 != 0 && (!loader || events & 16 != 0)));
    assert!(status.faults == events & 0x3fff_fc00);
}

// One proof for each stage that can abort, with and without a command. As
// above, the diagnostics are a known number too.
#[kani::proof]
#[kani::unwind(9)]
fn bayer_abort_requires_all_dma_acks() {
    bayer_aborts(false);
}
#[kani::proof]
#[kani::unwind(9)]
fn bayer_command_abort_requires_all_dma_acks() {
    bayer_aborts(true);
}
#[kani::proof]
#[kani::unwind(9)]
fn phase_abort_requires_all_dma_acks() {
    phase_aborts(false);
}
#[kani::proof]
#[kani::unwind(9)]
fn phase_command_abort_requires_all_dma_acks() {
    phase_aborts(true);
}
#[kani::proof]
#[kani::unwind(9)]
fn gse_abort_requires_all_dma_acks() {
    aborts(gse(false), false, 5, 3);
}
#[kani::proof]
#[kani::unwind(9)]
fn gse_command_abort_requires_all_dma_acks() {
    aborts(gse(true), true, 5, 3);
}
fn bayer_aborts(command: bool) {
    let outputs = Bayer(0);
    for diagnostics in [false, true] {
        let front = Front {
            diagnostics,
            ..front(command)
        };
        aborts(Stage::Bayer { front, outputs }, command, 0, 0x30);
    }
}
fn phase_aborts(command: bool) {
    for diagnostics in [false, true] {
        let front = Front {
            diagnostics,
            ..front(command)
        };
        aborts(Stage::Phase(front), command, 1, 0xc0);
    }
}
fn gse(command: bool) -> Stage {
    Stage::Gse {
        core: CORE,
        command,
        outputs: Scale(0),
    }
}
fn aborts(stage: Stage, command: bool, bank: usize, both: u32) {
    assert!(stage.can_abort());
    let mut status = Report::new(stage, true);
    let mut irq = [[0; 2]; MAX];
    irq[bank] = kani::any();
    irq[4] = kani::any();
    if let Ok(done) = status.accumulate(stage, true, &irq) {
        assert!(done == (irq[bank][0] & both == both && (!command || irq[4][0] & 3 == 3)));
        assert!(irq[bank][1] & both == 0);
        if command {
            assert!(irq[4][1] & 3 == 0);
        }
    }
}
