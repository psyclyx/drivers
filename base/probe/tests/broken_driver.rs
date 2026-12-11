//! A tiny ring driver with switchable bugs, run through the tracing
//! adapters the way an embedder would wire them (no simulator): the
//! auditors must find exactly the injected bug.

use hw::dma::HostDma;
use hw::{ArrayMmio, Barrier, BusAddr, DmaBuffer, Fence, Mmio, NopHal};
use probe::audit::{self, Unfenced, Unsynced};
use probe::fault::{DropWrites, Faulty};
use probe::{CellRing, Stamped, Traced, TracedDma, TracedHal, decode, query};

#[allow(missing_docs)]
mod regs {
    hw::regs! {
        /// The toy device: a doorbell, an interrupt mask, a completion count.
        pub map TOY {
            DOORBELL: u32 = 0x00;
            INT_MASK: u32 = 0x04, unordered;
            DONE: u32 = 0x08;
        }
    }
}
use regs::{DONE, DOORBELL, INT_MASK, TOY};

/// Which mistakes the driver makes.
#[derive(Clone, Copy, Default)]
struct Bugs {
    no_fence: bool,
    no_sync_for_device: bool,
    no_sync_for_cpu: bool,
}

/// Four 16-byte descriptors; the device writes a status word back into
/// the descriptor's second half.
struct Toy<D> {
    ring: D,
    tail: u32,
    bugs: Bugs,
}

impl<D: DmaBuffer> Toy<D> {
    fn submit<M: Mmio, B: Barrier>(&mut self, mmio: &M, hal: &B, desc: u64) {
        let off = (self.tail as usize % 4) * 16;
        self.ring.write_u64_le(off, desc);
        self.ring.write_u64_le(off + 8, 0);
        if !self.bugs.no_sync_for_device {
            self.ring.sync_for_device(off, 16);
        }
        if !self.bugs.no_fence {
            hal.fence(Fence::DmaWrite);
        }
        self.tail += 1;
        mmio.write(DOORBELL, self.tail);
        // Unmasking interrupts publishes nothing: exempt from the fence rule.
        mmio.write(INT_MASK, 0);
    }

    fn status<M: Mmio>(&self, mmio: &M, slot: u32) -> Option<u64> {
        if mmio.read(DONE) <= slot {
            return None;
        }
        let off = (slot as usize % 4) * 16 + 8;
        if !self.bugs.no_sync_for_cpu {
            self.ring.sync_for_cpu(off, 8);
        }
        Some(self.ring.read_u64_le(off))
    }
}

type Hal = NopHal<ArrayMmio<4>, HostDma<[u8; 64]>>;

/// Run two submissions and one completion with `bugs`; return the trace.
fn run(bugs: Bugs, out: &mut [Stamped; 64]) -> &[Stamped] {
    let ring = CellRing::<64>::new();
    let regs = ArrayMmio::<4>::new();
    let mmio = Traced::new(&regs, "toy", &ring);
    let hal = TracedHal::new(Hal::new(), &ring);
    let mut toy = Toy {
        ring: TracedDma::new(HostDma::new([0u8; 64], BusAddr(0x8000)), "ring", &ring),
        tail: 0,
        bugs,
    };
    toy.submit(&mmio, &hal, 0xaaaa);
    toy.submit(&mmio, &hal, 0xbbbb);
    // The "device" completes slot 0 (written behind the driver's back, as
    // a device would) and bumps DONE.
    regs.write32(DONE.offset, 1);
    assert_eq!(toy.status(&mmio, 0), Some(0));
    ring.snapshot(out)
}

#[test]
fn a_correct_driver_is_clean() {
    let mut out = [Stamped::EMPTY; 64];
    let t = run(Bugs::default(), &mut out);
    assert_eq!(audit::fences(t, TOY).count(), 0);
    assert_eq!(audit::sync(t, TOY).count(), 0);
}

#[test]
fn the_auditor_finds_a_missing_fence() {
    let mut out = [Stamped::EMPTY; 64];
    let t = run(
        Bugs {
            no_fence: true,
            ..Bugs::default()
        },
        &mut out,
    );
    let found: Vec<Unfenced> = audit::fences(t, TOY).collect();
    // One per submission, each at the doorbell (not at the unordered
    // INT_MASK write), each naming the submission's first descriptor write.
    assert_eq!(found.len(), 2, "{found:?}");
    for (f, desc) in found.iter().zip([0xaaaa, 0xbbbb]) {
        assert!(t[f.write].record.is_write_to(DOORBELL.offset));
        assert_eq!(t[f.dma].record.dma().unwrap().value, Some(desc));
    }
    let dump = decode::with(TOY)
        .span(t, found[0].dma, found[0].write)
        .to_string();
    assert!(dump.ends_with("wr32 toy.DOORBELL <- 0x1\n"), "{dump}");
    // The missing fence is the only problem.
    assert_eq!(audit::sync(t, TOY).count(), 0);
}

#[test]
fn the_auditor_finds_missing_syncs() {
    let mut out = [Stamped::EMPTY; 64];
    let t = run(
        Bugs {
            no_sync_for_device: true,
            ..Bugs::default()
        },
        &mut out,
    );
    let found: Vec<Unsynced> = audit::sync(t, TOY).collect();
    // Two descriptor writes per submission, each published unsynced.
    assert_eq!(found.len(), 4, "{found:?}");
    assert!(matches!(
        found[0],
        Unsynced::Write {
            write: 0,
            addr: 0x8000,
            ..
        }
    ));

    let t = run(
        Bugs {
            no_sync_for_cpu: true,
            ..Bugs::default()
        },
        &mut out,
    );
    let found: Vec<Unsynced> = audit::sync(t, TOY).collect();
    assert_eq!(found.len(), 1, "{found:?}");
    let Unsynced::Read { read, addr } = found[0] else {
        panic!("{found:?}")
    };
    assert_eq!(addr, 0x8008);
    assert!(t[read].record.dma().is_some());
}

#[test]
fn faults_and_tracing_compose() {
    // Trace what the driver did through a register block that drops its
    // doorbell writes: the trace shows the write, the device never sees it.
    let ring = CellRing::<16>::new();
    let regs = ArrayMmio::<4>::new();
    let mmio = Traced::new(Faulty::new(&regs, DropWrites { offset: 0 }), "toy", &ring);
    mmio.write(DOORBELL, 7);
    mmio.write(INT_MASK, 1);
    assert_eq!(regs.word(0), 0);
    assert_eq!(regs.word(4), 1);
    let mut out = [Stamped::EMPTY; 16];
    let t = ring.snapshot(&mut out);
    assert_eq!(query::find_write(t, 0, |v| v == 7), Some(0));
}
