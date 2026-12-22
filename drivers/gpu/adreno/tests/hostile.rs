//! Streams written to do harm, next to a bystander who must not notice.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno::{Action, Outcome, regs};
use adreno_model::Stream;
use common::*;
use gpu::{Access, Cause};
use hw::Mmio;
use hw::time::us;

/// Where the globals are; an attacker can guess it.
const RING: u64 = BASE;
const SHADOW: u64 = BASE + 0x8000;
const FENCE: u64 = BASE + 0x9000;
const UCODE: u64 = BASE + 0x1_0000;

/// Run `evil` with bystanders before and after it. They finish, their
/// memory is right at the moment they are reported done, and the driver did
/// nothing the model objects to. Returns the attacker's outcome and what
/// the embedder saw.
fn attack(evil: impl Fn(u64) -> Stream) -> (Outcome, Vec<Action>, Vec<Cause>, Vec<u8>) {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    let mut e = space(&s, &r.q, 0x10, 0xbad);
    let mut b = space(&s, &r.q, 0x11, 1);
    let kernel_view = |r: &Rig<'_>| -> Vec<u8> {
        // The microcode, as the GPU would fetch it now.
        let (pa, ..) = r.kernel.tree().translate(UCODE).unwrap();
        let mut now = vec![0; PAGE];
        s.with_bus(|bus| bus.read(at(pa), &mut now));
        now
    };
    let before = kernel_view(&r);
    r.map(&mut e, DATA, &[]);
    let loot = r.map(&mut e, DATA + 0x1000, &[]);
    let out: Vec<Dma> = (0..4)
        .map(|n| r.map(&mut b, DATA + n * 0x1000, &[]))
        .collect();
    let mut good = |r: &mut Rig<'_>, n: u64| {
        // Long enough for a forged completion to come too early.
        let work = Stream::new()
            .nop(400)
            .shade(DATA + n * 0x1000, 1024, n as u32 + 1);
        let job = r.code(&mut b, CODE + n * 0x1_0000, &work);
        (r.submit(b.table(), &[job]), n as usize)
    };
    let mut points = vec![good(&mut r, 0)];
    let first = points[0].0.seqno;
    let bad = r.code(&mut e, CODE, &evil(first));
    let bad = r.submit(e.table(), &[bad]);
    points.extend([good(&mut r, 1), good(&mut r, 2)]);

    let mut outcome = None;
    let mut actions = Vec::new();
    let mut recovered = 0;
    while outcome.is_none() || !points.is_empty() {
        let hung = r.settle().is_err();
        actions.append(&mut r.actions);
        for (p, o) in r.outcomes() {
            if p == bad {
                outcome = Some(o);
                continue;
            }
            let (want, n) = points.remove(0);
            assert_eq!((p, o), (want, Outcome::Done), "the bystander noticed");
            assert_eq!(words(&out[n], 1024), vec![n as u32 + 1; 1024]);
        }
        if hung {
            recovered += 1;
            assert_eq!(recovered, 1, "recovery did not help");
            r.recover(HANG, None, |_, _| true);
        }
    }
    let faults = r.faults.iter().map(|f| f.fault().cause).collect();
    assert_eq!(kernel_view(&r), before);
    // It still works.
    let (p, n) = good(&mut r, 3);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(p, Outcome::Done)]);
    assert_eq!(words(&out[n], 1024), vec![4; 1024]);
    r.clean();
    let loot = words(&loot, 16)
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    (outcome.unwrap(), actions, faults, loot)
}

/// Was a write to the page of `va` refused?
fn refused(causes: &[Cause], va: u64) -> bool {
    causes.iter().any(|c| {
        matches!(c, Cause::Translation { va: at, access: Access::Write } if at >> 12 == va >> 12)
    })
}

#[test]
fn forged_fences() {
    // Its own number early, later ones, garbage, and an older one.
    for ahead in [1u64, 2, 3, 1000, 0x8000_0000, u64::MAX] {
        let (o, ..) = attack(|first| {
            Stream::new()
                .forge_fence(FENCE, first.wrapping_add(ahead) as u32)
                .nop(50)
        });
        assert_eq!(o, Outcome::Done, "{ahead}");
    }
}

/// Spoil the fence of the submission before, then never end.
#[test]
fn a_spoiled_fence_and_a_hang() {
    let (o, ..) = attack(|_| Stream::new().write(FENCE, &[0x1234_5678]).stall());
    assert_eq!(o, Outcome::Failed(HANG));
}

#[test]
fn writes_to_the_globals() {
    for target in [SHADOW, RING, RING + 0x7ffc, UCODE] {
        let (o, _, faults, _) = attack(|_| {
            Stream::new()
                .write(target, &[0x7777_7777])
                .shade(target, 1, 0x7777_7777)
                .timestamp(4, target, 0x7777_7777)
        });
        assert!(refused(&faults, target), "{target:#x}: {faults:x?}");
        // The writes went nowhere and the GPU went on.
        assert_eq!(o, Outcome::Done, "{target:#x}");
    }
}

/// The read pointer shadow is out of reach for reading too.
#[test]
fn reading_the_shadow() {
    let (.., loot) = attack(|_| Stream::new().copy(DATA + 0x1000, SHADOW));
    assert_eq!(&loot[..4], [0; 4]);
}

#[test]
fn protected_registers() {
    let writes = [
        regs::number(regs::CP_RB_BASE),
        regs::number(regs::CP_RB_WPTR),
        regs::number(regs::CP_SQE_CNTL),
        regs::number(regs::CP_SQE_INSTR_BASE_LO),
        regs::number(regs::CP_MISC_CNTL),
        regs::number(regs::CP_PROTECT_CNTL),
        regs::number(regs::CP_PROTECT_REG),
        regs::number(regs::CP_PERFCTR_CP_SEL_0),
        regs::number(regs::RBBM_INT_0_MASK),
        regs::number(regs::RBBM_SW_RESET_CMD),
        regs::number(regs::RBBM_CLOCK_CNTL),
        regs::number(regs::GBIF_HALT),
        regs::number(regs::UCHE_GMEM_RANGE_MIN_LO),
        regs::number(regs::RB_NC_MODE_CNTL),
        regs::number(regs::RBBM_SECVID_TRUST_CNTL),
        // Behind the last span.
        0x1a880,
        0x3ffff,
    ];
    for reg in writes {
        let (o, actions, ..) = attack(|_| Stream::new().poke(reg, &[1]));
        assert_eq!(o, Outcome::Done, "{reg:#x}");
        assert!(
            actions.iter().any(|a| matches!(
                a, Action::Report(f) if f.cause == Cause::Command
            )),
            "{reg:#x}: {actions:?}"
        );
    }
}

/// The report says which register it was.
#[test]
fn a_refused_register_is_named() {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    let mut e = space(&s, &r.q, 0x10, 0);
    let job = Stream::new().peek(regs::number(regs::CP_RB_BASE), DATA);
    r.map(&mut e, DATA, &[]);
    let job = r.code(&mut e, CODE, &job);
    r.submit(e.table(), &[job]);
    s.advance(us(100));
    let irq = r.irq.take_irq().unwrap().unwrap();
    assert_eq!(irq.protection(), Some((0x800, true)));
    // Taking the interrupt by hand took the completions' with it.
    r.collect();
    r.settle().unwrap();
    assert_eq!(s.mmio().read(regs::CP_RB_BASE), RING as u32);
}

/// Operations that only the ring may use.
#[test]
fn kernel_operations() {
    use adreno::pm4::*;
    let enter = |s: Stream| s.poke(regs::number(regs::CP_MISC_CNTL), &[1]);
    let tries: [Box<dyn Fn() -> Stream>; 5] = [
        Box::new(move || enter(Stream::new().op(CP_SET_PROTECTED_MODE, &[0]))),
        Box::new(|| Stream::new().op(CP_SMMU_TABLE_UPDATE, &[0x8000_0000, 1 << 16, 0, 0])),
        Box::new(|| Stream::new().op(CP_SET_SECURE_MODE, &[1])),
        Box::new(|| Stream::new().op(CP_ME_INIT, &[0; 8])),
        Box::new(|| Stream::new().op(0x7f, &[1, 2, 3])),
    ];
    for (i, evil) in tries.iter().enumerate() {
        let (_, actions, ..) = attack(|_| evil());
        assert!(!actions.is_empty(), "{i}");
    }
}

/// A buffer called from the stream with the privilege bit in its size.
#[test]
fn a_privileged_call() {
    let (_, _, faults, _) = attack(|_| {
        // The callee, at the end of this very buffer, writes to the shadow.
        let callee = Stream::new().write(SHADOW, &[0]);
        let n = callee.words().len() as u32;
        let head = Stream::new().call(CODE + 4 * 5, 1 << 20 | n);
        callee.words().iter().fold(head.nop(1), |s, &w| s.raw(w))
    });
    assert!(refused(&faults, SHADOW), "{faults:x?}");
}

#[test]
fn endless_streams() {
    let (spin, ..) = attack(|_| Stream::new().spin(CODE));
    let (stall, ..) = attack(|_| Stream::new().stall());
    let (wait, ..) = attack(|_| Stream::new().wait_mem(DATA, 1));
    assert!(
        [spin, stall, wait]
            .iter()
            .all(|o| matches!(o, Outcome::Failed(_)))
    );
}

/// The command that reports the ring's read pointer, used by a stream: into
/// its own memory, and over the fence.
#[test]
fn the_read_pointer_for_everyone() {
    for to in [DATA, FENCE, SHADOW] {
        attack(|_| Stream::new().op(adreno::pm4::CP_WHERE_AM_I, &[to as u32, (to >> 32) as u32]));
    }
}

#[test]
fn malformed_and_missing_streams() {
    for word in [0u32, u32::MAX, 0x7000_0001, 0x4000_0000, 0x3000_0000] {
        attack(|_| Stream::new().raw(word).raw(word).nop(8));
    }
    let (o, _, faults, _) = attack(|_| Stream::new().call(DATA + 0x10_0000, 4));
    // It reads as zeros, which are no commands.
    assert_eq!(o, Outcome::Failed(HANG));
    assert_ne!(faults, []);
}

/// Protection holds in the kernel's own space, where no switch came first.
#[test]
fn a_stream_in_the_kernels_space() {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    let job = Stream::new().poke(regs::number(regs::CP_RB_BASE), &[0]);
    let bytes = job.bytes();
    map(&s, &mut r.kernel, CODE, &bytes);
    let job = adreno::Stream {
        va: CODE,
        dwords: bytes.len() as u32 / 4,
    };
    r.submit(r.kernel.table(), &[job]);
    r.settle().unwrap();
    assert!(matches!(r.actions[..], [Action::Report(_)]));
    assert_eq!(s.mmio().read(regs::CP_RB_BASE), RING as u32);
    r.clean();
}

/// What a stream leaves in the colour cache is written at the next change of
/// space, still into its own memory. The next space has other memory at that
/// address, and keeps it.
#[test]
fn a_dirty_colour_cache() {
    let s = world();
    let mut r = bring_up(&s);
    let (mut a, mut b) = (space(&s, &r.q, 0x10, 7), space(&s, &r.q, 0x11, 8));
    let own = r.map(&mut a, DATA, &[]);
    let out = r.map(&mut b, DATA, &[]);
    let evil = r.code(&mut a, CODE, &Stream::new().fill(DATA, 64, 0x6666_6666));
    let good = Stream::new().flush_color(DATA + 0x800, 1);
    let good = r.code(&mut b, CODE, &good);
    let evil = r.submit(a.table(), &[evil]);
    r.settle().unwrap();
    // Reported done, and not in memory.
    assert_eq!(r.outcomes(), [(evil, Outcome::Done)]);
    assert_eq!(words(&own, 64), [0; 64]);
    r.submit(b.table(), &[good]);
    r.settle().unwrap();
    assert_eq!(words(&own, 64), [0x6666_6666; 64]);
    assert_eq!(words(&out, 64), [0; 64]);
    assert_eq!(r.faults, []);
    r.clean();
}

/// The same, but the memory goes between the two. The late write faults, or
/// hits whatever the space has there by then. Nobody else is touched.
#[test]
fn a_late_write_back() {
    for remap in [false, true] {
        let s = world();
        let mut r = bring_up(&s);
        let (mut a, mut b) = (space(&s, &r.q, 0x10, 7), space(&s, &r.q, 0x11, 8));
        let old = r.map(&mut a, DATA, &[]);
        let out = r.map(&mut b, DATA, &[]);
        let evil = r.code(&mut a, CODE, &Stream::new().fill(DATA, 4, 0x6666_6666));
        let good = r.code(&mut b, CODE, &Stream::new().shade(DATA, 4, 5));
        r.submit(a.table(), &[evil]);
        r.settle().unwrap();
        s.run(a.release(&s, &mut Tlb(&s), DATA, 0x1000))
            .unwrap()
            .unwrap();
        let new = remap.then(|| r.map(&mut a, DATA, &[]));
        let good = r.submit(b.table(), &[good]);
        r.settle().unwrap();
        assert_eq!(r.outcomes()[1], (good, Outcome::Done));
        assert_eq!(words(&out, 4), [5; 4]);
        assert_eq!(words(&old, 4), [0; 4], "it was given back");
        if let Some(new) = new {
            assert_eq!(words(&new, 4), [0x6666_6666; 4]);
            assert_eq!(r.faults, []);
        } else {
            let causes: Vec<Cause> = r.faults.iter().map(|f| f.fault().cause).collect();
            assert!(refused(&causes, DATA), "{causes:?}");
        }
        r.clean();
    }
}

/// A stream chooses the address it calls, and the command processor keeps
/// the high word as it is. All ones there is not a missing device. The same
/// goes for a register that streams may write.
#[test]
fn an_address_of_all_ones_is_not_removal() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let pf = regs::number(regs::UCHE_CLIENT_PF);
    let evil = Stream::new()
        .poke(pf, &[u32::MAX])
        .call(0xffff_ffff_0000_0000, 4)
        .stall();
    let evil = r.code(&mut a, CODE, &evil);
    let next = r.submit(a.table(), &[evil]);
    s.advance(us(200));
    let progress = r.gpu.progress().unwrap();
    assert_eq!(progress.ib2 >> 32, 0xffff_ffff);
    let fault = adreno::SmmuFault {
        fsynr1: 1,
        ..adreno::SmmuFault::default()
    };
    assert!(r.gpu.blame(&fault).is_ok());
    assert_eq!(r.settle(), Err(next.seqno));
    let capture = r.recover(HANG, None, |_, _| true);
    assert_eq!(capture.progress.ib2 >> 32, 0xffff_ffff);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(next, Outcome::Failed(HANG))]);
    r.clean();
}

/// The SMMU's table registers are read when the interrupt is served, which
/// can be after the GPU has gone on to the next space. The fault is reported
/// and nobody is convicted.
#[test]
fn a_late_fault_convicts_nobody() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let mut b = space(&s, &r.q, 0x11, 8);
    let evil = r.code(&mut a, CODE, &Stream::new().write(DATA + 0x9000, &[1]));
    let good = r.code(&mut b, CODE, &Stream::new().nop(4000));
    let evil = r.submit(a.table(), &[evil]);
    let good = r.submit(b.table(), &[good]);
    // The interrupt is served once the CP is in the second space.
    while s.with_device(|m, _| m.mmu.ttbr0()) != Some(b.table().ttbr0) {
        s.advance(us(1));
    }
    r.interrupt();
    r.settle().unwrap();
    let truth = s.with_device(|m, _| m.mmu.faults.clone());
    assert_eq!((truth.len(), r.faults.len()), (1, 1));
    assert_eq!(truth[0].ttbr0, a.table().ttbr0, "whose fault it was");
    let told = r.faults[0];
    assert_eq!((told.ttbr0, told.contextidr), (b.table().ttbr0, 8));
    assert_eq!(told.far, DATA + 0x9000);
    assert_eq!(r.outcomes(), [(evil, Outcome::Done), (good, Outcome::Done)]);
    r.clean();
}

/// With stalling on, the late write of a dirty cache is held while the next
/// space's submission is at the head. That one was not at fault, and is told
/// so.
#[test]
fn a_late_write_back_that_stalls() {
    let s = world();
    let mut r = bring_up(&s);
    s.with_device(|m, _| m.mmu.stall = true);
    let (mut a, b) = (space(&s, &r.q, 0x10, 7), space(&s, &r.q, 0x11, 8));
    r.map(&mut a, DATA, &[]);
    let evil = r.code(&mut a, CODE, &Stream::new().fill(DATA, 4, 1));
    r.submit(a.table(), &[evil]);
    r.settle().unwrap();
    s.run(a.release(&s, &mut Tlb(&s), DATA, 0x1000))
        .unwrap()
        .unwrap();
    let next = r.submit(b.table(), &[]);
    r.settle().unwrap_err();
    let fault = r.faults[0];
    assert!(fault.is_stalled());
    assert_eq!(fault.ttbr0, a.table().ttbr0);
    r.recover(fault.fault(), Some(fault.ttbr0), |_, _| true);
    r.settle().unwrap();
    let (point, Outcome::Failed(f)) = r.outcomes()[1] else {
        panic!("it was running")
    };
    assert_eq!(point, next);
    assert!(f.is_innocent());
    r.clean();
}
