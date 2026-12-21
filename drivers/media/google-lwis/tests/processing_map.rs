//! Published regular banks and their pairing with CSIS paths.
use google_lwis::{
    Bank, Block, Config, Controller, Guard, Mapping, Width,
    zuma::{
        self,
        capture::{Layout, Port},
        map::{Pdma, Queue, Region},
        processing::{Alignment, Bayer, Front, MAX, Scale, Stage},
    },
};
use hw::testing::ZeroMmio;
use proptest::prelude::*;

fn block() -> Block<ZeroMmio> {
    Block::new(ZeroMmio, 0x8_0000, Width::W32, Guard::present(0x7_fffc))
}
fn tuple(bank: Bank<'_>) -> (u8, usize, usize, usize, Option<usize>, u32, u64) {
    let r = bank.registers.unwrap();
    let Mapping::Linear { base, bits, .. } = bank.mapping else {
        panic!()
    };
    (
        r.source.block,
        r.source.offset,
        r.mask,
        r.reset.unwrap(),
        r.overflow,
        base,
        bits,
    )
}
#[test]
fn every_isp_front_end_event_has_a_unique_register_owner() {
    let core = Region::block(0);
    let mut banks = Vec::new();
    for context in 0..5 {
        banks.extend(core.bayer(context).unwrap());
        if context < 4 {
            banks.extend(core.phase(context).unwrap());
        }
        banks.extend(
            Pdma {
                core: Region::block(1),
                wrapper: Region::block(2),
                context,
            }
            .banks()
            .unwrap(),
        );
    }
    banks.push(core.debug().unwrap());
    assert_eq!(banks.len(), 34);
    assert_eq!(
        banks
            .iter()
            .map(|b| b.mapping.bits().count_ones())
            .sum::<u32>(),
        325
    );
    let ports = core::array::from_fn::<_, 30, _>(|i| Port::new(i as u8).unwrap());
    let layout = Layout::new(0, 0x1_0000, &ports).unwrap();
    let start = banks.len();
    banks.resize(start + layout.count(), Bank::EMPTY);
    layout.append(&mut banks, start).unwrap();
    for ctx in 0..12 {
        banks.extend(zuma::csis(ctx, 3, usize::from(ctx) * 0x400).unwrap());
    }
    assert_eq!(banks.len(), 202);
    assert_eq!(
        banks
            .iter()
            .map(|b| b.mapping.bits().count_ones())
            .sum::<u32>(),
        2190
    );
    let mut enabled = [0; 202];
    let c = Controller::new(
        [block(), block(), block(), block()],
        &mut enabled,
        Config::new(11, &banks),
    )
    .unwrap();
    assert_eq!(c.config().banks.len(), 202);
}

#[test]
fn independent_queue_aliases_and_all_remaining_groups() {
    let core = Region::block(0);
    let mut count = 0;
    for q in [
        Queue::Gdc,
        Queue::Mcsc,
        Queue::Rgbp,
        Queue::Mcfp,
        Queue::Yuvp,
        Queue::Merge,
    ] {
        let banks = core.queue(q).unwrap();
        let mut enabled = [0; 3];
        Controller::new([block()], &mut enabled, Config::new(3, &banks)).unwrap();
        for (bank, base) in banks.into_iter().zip([0x804, 0x814, 0x4f4]) {
            let (_, status, mask, clear, overflow, _, bits) = tuple(bank);
            assert_eq!(
                (mask, status, clear, overflow),
                (base, base + 4, base + 8, None)
            );
            count += bits.count_ones();
        }
    }
    let align = core.align().unwrap();
    assert!(align[0].registers.unwrap().inverted);
    assert!(!align[1].registers.unwrap().inverted);
    assert_eq!(tuple(align[0]), (0, 0x40, 0x44, 0x40, None, 0, 7));
    assert_eq!(tuple(align[1]), (0, 0xc0, 0xc4, 0xc8, None, 32, 3));
    assert_eq!(tuple(align[2]), (0, 0xcc, 0xd0, 0xd4, None, 64, 3));
    let motion = core.lme().unwrap();
    assert_eq!(tuple(motion), (0, 0x8f0c, 0x8f08, 0x8f10, None, 0, 0xffff));
    let scale = core.gse().unwrap();
    for (i, src) in [0x100, 0x3008, 0x4020, 0x4034, 0x4980, 0x5080, 0x70a0]
        .into_iter()
        .enumerate()
    {
        let (_, status, mask, reset, overflow, base, _) = tuple(scale[i]);
        assert_eq!(
            (status, mask, reset, overflow, base),
            (src, src + 12, src, Some(src + 4), i as u32 * 32)
        );
    }
    let bits = align
        .into_iter()
        .chain(scale)
        .chain([motion])
        .map(|b| b.mapping.bits().count_ones())
        .sum::<u32>();
    assert_eq!(count + bits, 395);
}

#[test]
fn reject_bad_contexts_alignment_and_unsupported_outputs() {
    let core = Region::block(0);
    assert!(core.bayer(5).is_err());
    assert!(core.phase(4).is_err());
    let pdma = Pdma {
        core,
        wrapper: core,
        context: 5,
    };
    assert!(pdma.banks().is_err());
    for origin in [2, usize::MAX, usize::MAX - 3] {
        let bad = Region { origin, ..core };
        assert!(bad.align().is_err());
        assert!(bad.gse().is_err());
        assert!(bad.debug().is_err());
        assert!(bad.queue(Queue::Mcfp).is_err());
    }
    let front = Front {
        core,
        context: 2,
        diagnostics: false,
        command: None,
        batch: true,
    };
    for stage in [
        Stage::Bayer {
            front,
            outputs: Bayer(8),
        },
        Stage::Phase(Front {
            command: Some(pdma),
            ..front
        }),
        Stage::Gse {
            core,
            outputs: Scale(64),
            command: false,
        },
        Stage::Align {
            core,
            outputs: Alignment::NONE,
        },
        Stage::Align {
            core,
            outputs: Alignment(8),
        },
    ] {
        assert!(stage.banks(&mut [Bank::EMPTY; MAX]).is_err());
    }
    let stage = Stage::Phase(front);
    assert!(stage.banks(&mut [Bank::EMPTY; 1]).is_err());
}

proptest! {
    #[test]
    fn subwindow_and_context_strides(origin in 0usize..=4096,c in 0u8..=4) {
        let r=Region{block:4,origin:origin*4};
        let addr=|base:usize,stride:usize|origin*4+base+usize::from(c)*stride;
        let n=u32::from(c)*32;
        let [f,l]=r.bayer(c).unwrap();
        let a=addr(0x31300,0x2000);
        let b=addr(0x50058,0x30);
        prop_assert_eq!(tuple(f),(4,a,a+12,a,Some(a+4),n,0x7ff));
        prop_assert_eq!(tuple(l),(4,b,b+8,b,Some(b+4),768+n,0x3fff_ffff));
        if c<4 {
            let [f,l]=r.phase(c).unwrap();
            let a=addr(0x3b300,0x1000);
            let b=addr(0x50148,0x18);
            prop_assert_eq!(tuple(f),(4,a,a+12,a,Some(a+4),160+n,3));
            prop_assert_eq!(tuple(l),(4,b,b+8,b,Some(b+4),928+n,0x3ff));
        }
        let [p,e,s]=Pdma{core:r,wrapper:Region{block:5,..r},context:c}.banks().unwrap();
        for (item,block,a,base,bits) in [(p,4,addr(0x20,0x1000),288,3),(e,4,addr(0x34,0x1000),448,31),(s,5,addr(0x180,0x100),608,31)] {
            prop_assert_eq!(tuple(item),(block,a,a+12,a,Some(a+4),base+n,bits));
        }
    }
}
