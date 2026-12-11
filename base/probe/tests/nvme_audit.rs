//! End to end: the fence and sync auditors over the pure-nvme bring-up and
//! I/O scenario, run against the nvme model in `sim`, which records every
//! register access, fence, DMA access and sync as `probe` records.

use nvme::ctrl::{Config, Controller};
use nvme::io::IoQueuePair;
use nvme::prp::{PageSize, build_contiguous_prps};
use nvme::quirks::PciId;
use nvme::wire::Status;
use nvme::wire::nvm::ReadWrite;
use nvme_model::{ModelConfig, NvmeModel};
use probe::{Record, Stamped, audit, decode, metrics::Counters, query};
use sim::{DMA_BASE, DmaBuffer, Sim};

type S = Sim<NvmeModel>;

#[allow(missing_docs)]
mod regs {
    hw::regs! {
        /// The NVMe registers the scenario touches (`include/linux/nvme.h`),
        /// until `nvme::regs` declares its map with `hw::regs!` (Phase 3).
        pub map NVME {
            NVME_REG_CAP: nvme::regs::Cap = 0x00;
            NVME_REG_VS: nvme::regs::Vs = 0x08;
            NVME_REG_INTMS: u32 = 0x0c, unordered;
            NVME_REG_INTMC: u32 = 0x10, unordered;
            NVME_REG_CC: nvme::regs::Cc = 0x14;
            NVME_REG_CSTS: nvme::regs::Csts = 0x1c;
            NVME_REG_AQA: nvme::regs::Aqa = 0x24;
            NVME_REG_ASQ: u64 = 0x28;
            NVME_REG_ACQ: u64 = 0x30;
            NVME_REG_DBS: u32 = 0x1000, region;
        }
    }
}
use regs::NVME;

/// Bring the controller up, create an I/O queue pair, write a block and
/// read it back, the way a block layer would: data buffers are synced for
/// the device after filling and for the CPU before reading.
fn scenario() -> Vec<Stamped> {
    let sim = Sim::new(NvmeModel::new(ModelConfig::default()), DMA_BASE);
    let config = Config::for_pci(PciId::new(0x1b36, 0x0010));
    let depth = config.admin_queue_depth as usize;
    let align = 1u64 << config.page_shift;
    let asq = sim.alloc(depth * 64, align);
    let acq = sim.alloc(depth * 16, align);
    let mut ctrl: Controller<S> = Controller::new(sim.mmio(), asq, acq, config).expect("attach");

    sim.run(ctrl.enable(&sim)).expect("enable");
    let mut id = sim.alloc(4096, 4096);
    sim.run(ctrl.identify_controller(&sim, &mut id))
        .expect("identify");
    sim.run(ctrl.set_io_queue_count(&sim, 1)).expect("queues");
    sim.run(ctrl.configure_async_events(&sim)).expect("aen");

    let geo = ctrl.geometry();
    let page = ctrl.page_size().bytes();
    let sq = sim.alloc(geo.sq_bytes(), page);
    let cq = sim.alloc(geo.cq_bytes(), page);
    let mut pair = IoQueuePair::new(1, sq, cq, ctrl.mmio_handle(), &geo).expect("pair");
    sim.run(ctrl.create_io_queue_pair(&sim, &mut pair, Some(1)))
        .expect("create pair");

    let mut data = sim.alloc(4096, 4096);
    let block: Vec<u8> = (0..512u32).map(|i| i as u8).collect();
    data.write_bytes(0, &block);
    data.sync_for_device(0, 512);
    let prps =
        build_contiguous_prps(PageSize::SHIFT_4K, data.bus_addr(), 512, nvme::prp::NoList).unwrap();
    let write = prps.apply(ReadWrite::new(1, 3, 1).write().unwrap().with_cid(1));
    pair.submit(&sim, &write).expect("submit write");
    sim.tick();
    let done: Vec<_> = pair.completions(&sim).collect();
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].status, Status::SUCCESS);

    let back = sim.alloc(4096, 4096);
    let prps =
        build_contiguous_prps(PageSize::SHIFT_4K, back.bus_addr(), 512, nvme::prp::NoList).unwrap();
    let read = prps.apply(ReadWrite::new(1, 3, 1).read().unwrap().with_cid(2));
    pair.submit(&sim, &read).expect("submit read");
    sim.tick();
    let done: Vec<_> = pair.completions(&sim).collect();
    assert_eq!(done.len(), 1);
    back.sync_for_cpu(0, 512);
    let mut got = vec![0u8; 512];
    back.read_bytes(0, &mut got);
    assert_eq!(got, block);
    sim.records()
}

/// Print a finding with the decoded records it spans, for the test log.
fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(NVME).span(t, from.saturating_sub(2), to));
}

#[test]
fn nvme_bring_up_and_io_is_fenced() {
    let t = scenario();
    // The trace has everything the auditors need.
    let c: Counters = Counters::of(&t);
    eprint!("{c}");
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);

    // Every submission is fenced: the I/O SQ tail doorbell write follows a
    // Fence::DmaWrite with no DMA write after it.
    let sq1_tail = 0x1000 + 2 * 4;
    let db = query::find_write(&t, sq1_tail, |_| true).expect("I/O SQ doorbell");
    let fence = query::rfind(&t[..db], Record::is_write_fence).expect("a fence before it");
    assert!(query::find_from(&t[..db], fence, |r| r.dma().is_some()).is_none());

    let unfenced: Vec<_> = audit::fences(&t, NVME).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    // Known findings (Phase 4 fixes them; then this becomes
    // `assert_eq!(unfenced, [])`): the admin CQ is zeroed and synced, by
    // `CompletionQueue::new` and again by `AdminQueues::reset` in
    // `Controller::enable` (linux: nvme_init_queue()'s memset), and then
    // the next register writes (CC.EN=0 in `disable_inner`, then AQA)
    // carry no Fence::DmaWrite. Linux gets that barrier from writel(); the
    // pure driver must issue it, or on arm64 the controller can be enabled
    // and post completions before the zeroed phase bits land.
    let acq = query::writes(&t, 0x30).next().expect("ACQ written").1;
    let in_acq = |i: usize| {
        t[i].record
            .dma()
            .is_some_and(|d| (acq..acq + 512).contains(&d.addr()))
    };
    let name = |i: usize| {
        let off = t[i].record.io().expect("a register write").offset;
        decode::with(NVME).name(off).expect("named").to_string()
    };
    assert_eq!(unfenced.len(), 2, "{unfenced:?}");
    assert!(unfenced.iter().all(|u| in_acq(u.dma)), "{unfenced:?}");
    assert_eq!(name(unfenced[0].write), "NVME_REG_CC");
    assert_eq!(name(unfenced[1].write), "NVME_REG_AQA");
}

#[test]
fn nvme_bring_up_and_io_is_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, NVME).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "nvme: DMA accesses without cache maintenance");
}

#[test]
fn decoded_trace_names_registers_and_fields() {
    let t = scenario();
    let cc = query::find_write(&t, 0x14, |v| v & 1 == 1).expect("CC.EN written");
    let line = decode::with(NVME).record(&t[cc].record).to_string();
    assert!(line.starts_with("wr32 mmio.NVME_REG_CC <- 0x"), "{line}");
    assert!(line.contains("EN=1"), "{line}");
}
