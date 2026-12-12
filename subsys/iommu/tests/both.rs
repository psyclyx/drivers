//! The abstraction, proved by use: one generic DMA-layer routine, written
//! against `iommu`'s traits only, drives every driver over its model
//! (an Arm SMMUv3, an Intel VT-d unit, an AMD IOMMU) with every invalidation path
//! each offers.
//!
//! The routine is what an embedder's DMA API does: attach a device to a
//! domain, map a buffer, let the device use it, unmap part of it, apply
//! the flush and see the device fault there, detach and see it blocked.
//! Only the device's DMA (the model) and the construction of each
//! driver's values are driver-specific.

use core::fmt::Debug;
use core::task::Poll;

use hw::Hal;
use hw::time::us;
use iommu::{Access, Attach, Domain, Fault, Invalidate, InvalidationQueue, Prot, Reason};

/// One device access at `iova`: `Ok`, or blocked with the fault the
/// IOMMU recorded (`None` when it aborts without a record).
const IOVA: u64 = 0x4000_0000;

/// Attach, map two pages, use them, unmap the second (through
/// [`Invalidate`]), check the device faults there and only there, then
/// detach and check it is blocked.
async fn dma_layer<H, T, Dm, Q>(
    hal: &H,
    table: &mut T,
    q: &mut Q,
    dom: &mut Dm,
    dev: T::Device,
    pa: u64,
    dma: &mut impl FnMut(u64, Access) -> Result<(), Option<Fault>>,
) -> Result<(), Dm::Error>
where
    H: Hal + ?Sized,
    Dm: Domain,
    Dm::Error: Debug,
    Q: Invalidate<Dm::Flush, Error = Dm::Error> + ?Sized,
    T: Attach<Dm, Q, Error = Dm::Error>,
    T::Device: Debug,
{
    let page = dom.page_sizes().granule().expect("a granule");
    assert!(
        IOVA + 2 * page <= 1 << dom.iova_bits(),
        "IOVA in the aperture"
    );

    table.attach_device(hal, q, dev, dom).await?;
    if let Some(f) = dom.map(hal, IOVA, pa, 2 * page, Prot::READ | Prot::WRITE)? {
        q.invalidate(hal, &f).await?;
        dom.flushed(f);
    }
    assert_eq!(dom.iova_to_phys(IOVA + page + 0x18), Some(pa + page + 0x18));
    dma(IOVA, Access::Write).expect("mapped write");
    dma(IOVA + page, Access::Read).expect("mapped read");

    let f = dom.unmap(IOVA + page, page)?;
    q.invalidate(hal, &f).await?;
    dom.flushed(f);
    assert_eq!(dom.iova_to_phys(IOVA + page), None);
    let fault = dma(IOVA + page + 0x40, Access::Read)
        .expect_err("unmapped after the flush")
        .expect("a fault record");
    assert_eq!(fault.iova & !(page - 1), IOVA + page);
    assert_eq!(fault.access, Access::Read);
    assert!(
        matches!(fault.reason, Reason::Unmapped | Reason::Permission),
        "{fault:?}"
    );
    dma(IOVA, Access::Read).expect("the first page stays mapped");

    table.detach_device(hal, q, dev).await?;
    assert!(dma(IOVA, Access::Read).is_err(), "{dev:?} blocked");
    Ok(())
}

/// The same unmap through the sync primitives: submit, then poll (with
/// the caller's own sleeps) until the ticket is done.
async fn unmap_without_waiting<H, Dm, Q>(
    hal: &H,
    q: &mut Q,
    dom: &mut Dm,
    pa: u64,
    dma: &mut impl FnMut(u64, Access) -> Result<(), Option<Fault>>,
) -> Result<(), Dm::Error>
where
    H: Hal + ?Sized,
    Dm: Domain,
    Q: InvalidationQueue<Dm::Flush, Error = Dm::Error> + ?Sized,
{
    let page = dom.page_sizes().granule().expect("a granule");
    if let Some(f) = dom.map(hal, IOVA, pa, page, Prot::RW)? {
        let t = q.submit(hal, &f)?;
        completed(hal, q, t).await?;
        dom.flushed(f);
    }
    dma(IOVA, Access::Read).expect("mapped");
    let f = dom.unmap(IOVA, page)?;
    let t = q.submit(hal, &f)?;
    completed(hal, q, t).await?;
    dom.flushed(f);
    assert!(dma(IOVA, Access::Read).is_err());
    Ok(())
}

/// Poll `t` until it is done, sleeping between looks (an embedder's own
/// loop; the drivers' `async` wrappers bound theirs).
async fn completed<H, F, Q>(hal: &H, q: &mut Q, t: Q::Ticket) -> Result<(), Q::Error>
where
    H: Hal + ?Sized,
    Q: InvalidationQueue<F> + ?Sized,
{
    for _ in 0..1000 {
        if let Poll::Ready(r) = q.poll(hal, t) {
            return r;
        }
        hal.sleep(us(1)).await;
    }
    panic!("invalidation never completed");
}

mod smmu {
    use super::*;
    use hw::DmaBuffer;
    use sim::{DMA_BASE, Sim, SimDma, SimMmio};
    use smmu_v3::{
        CmdQueue, Config, Controller, DomainConfig, EventQueue, Firmware, S1Context, Ste,
        StreamTable,
    };
    use smmu_v3_model::{Abort, ModelConfig, SmmuModel};

    type S = Sim<SmmuModel>;
    type D = SimDma<SmmuModel>;
    type M = SimMmio<SmmuModel>;

    const SID: u32 = 0x18;

    struct World {
        sim: S,
        cmdq: CmdQueue<M, D>,
        evtq: EventQueue<M, D>,
        st: StreamTable<D, 4>,
        ctx: S1Context<D, 16>,
        buf: D,
    }

    fn world() -> World {
        let sim = Sim::new(SmmuModel::new(ModelConfig::default()), DMA_BASE);
        let cfg = Config::for_firmware(&Firmware {
            coherent: true,
            ..Firmware::default()
        });
        let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
        let caps = *ctrl.caps();
        let mut cmdq = CmdQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps, cfg.timeouts.sync)
            .expect("cmdq");
        let mut evtq = EventQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps).expect("evtq");
        let mut st =
            StreamTable::two_level(sim.alloc(2048, 2048), &caps, caps.sid_bits).expect("strtab");
        st.add_l2(
            &sim,
            0,
            sim.alloc(16384, 16384),
            &Ste::bypass(&caps.stream_opts()),
        )
        .expect("l2");
        sim.run(ctrl.enable(&sim, &mut cmdq, &mut evtq, &st))
            .expect("enable");
        let mut dom = smmu_v3::Domain::<D, 16>::new(
            sim.alloc(4096, 4096),
            DomainConfig::s1(&caps, 1).expect("s1"),
        )
        .expect("domain");
        for _ in 0..4 {
            assert!(dom.give(sim.alloc(4096, 4096)).is_ok());
        }
        let ctx = S1Context::new(dom, sim.alloc(64, 64), &caps).expect("context");
        let buf = sim.alloc(2 * 4096, 4096);
        World {
            sim,
            cmdq,
            evtq,
            st,
            ctx,
            buf,
        }
    }

    fn dma<'a>(
        sim: &'a S,
        evtq: &'a mut EventQueue<M, D>,
    ) -> impl FnMut(u64, Access) -> Result<(), Option<Fault>> + 'a {
        move |iova, access| {
            let mut b = [0u8; 8];
            let write = access == Access::Write;
            match sim.with_device(|m, cx| m.dma(cx, SID, iova, &mut b, write)) {
                Ok(()) => Ok(()),
                Err(Abort::Terminated) => Err(None),
                Err(Abort::Event(_)) => Err(evtq.pop(sim).expect("evtq").map(Fault::from)),
            }
        }
    }

    #[test]
    fn the_dma_layer_runs_over_an_smmu() {
        let mut w = world();
        let pa = w.buf.bus_addr().0;
        let World {
            sim,
            cmdq,
            evtq,
            st,
            ctx,
            ..
        } = &mut w;
        let sim = &*sim;
        let mut dma = dma(sim, evtq);
        sim.run(dma_layer(sim, st, cmdq, ctx, SID, pa, &mut dma))
            .expect("round trip");
        let f = dma(IOVA + 0x5000_0000, Access::Write);
        assert!(f.is_err(), "detached: aborted");
    }

    #[test]
    fn the_sync_queue_contract_holds_for_an_smmu() {
        let mut w = world();
        let pa = w.buf.bus_addr().0;
        let World {
            sim,
            cmdq,
            evtq,
            st,
            ctx,
            ..
        } = &mut w;
        let sim = &*sim;
        sim.run(st.attach_device(sim, cmdq, SID, ctx))
            .expect("attach");
        let mut dma = dma(sim, evtq);
        sim.run(unmap_without_waiting(sim, cmdq, ctx, pa, &mut dma))
            .expect("submit/poll");
    }
}

mod vtd {
    use super::*;
    use hw::DmaBuffer;
    use intel_iommu::ctrl::Config;
    use intel_iommu::{Controller, InvQueue, IrqHandle, RootTable, SourceId};
    use intel_iommu_model::{IommuModel, ModelConfig};
    use sim::{DMA_BASE, Sim, SimDma, SimMmio};

    type S = Sim<IommuModel>;
    type D = SimDma<IommuModel>;
    type M = SimMmio<IommuModel>;

    const NVME: SourceId = SourceId::new(0, 3, 0);

    struct World {
        sim: S,
        ctrl: Controller<M>,
        root: RootTable<D>,
        queue: Option<InvQueue<M, D>>,
        dom: intel_iommu::Domain<D>,
        irq: IrqHandle<M>,
        buf: D,
    }

    /// A unit with its root table set and translation on (every device
    /// without a context entry blocked), queued invalidation if `queued`.
    fn world(m: ModelConfig, queued: bool) -> World {
        let sim = Sim::new(IommuModel::new(m), DMA_BASE);
        let mut ctrl = Controller::new(sim.mmio(), Config::LINUX).expect("unit");
        sim.run(ctrl.handoff(&sim)).expect("handoff");
        let root = RootTable::new(sim.alloc(4 * 4096, 4096)).expect("root");
        let mut queue = queued.then(|| {
            let mut q = InvQueue::new(
                sim.mmio(),
                sim.alloc(4096, 4096),
                sim.alloc(4, 4),
                &ctrl.unit(),
                ctrl.config().timeouts,
            )
            .expect("queue");
            sim.run(ctrl.enable_queue(&sim, &mut q)).expect("qie");
            q
        });
        let f = sim.run(ctrl.set_root_table(&sim, &root)).expect("srtp");
        match queue.as_mut() {
            Some(q) => sim.run(ctrl.invalidate_queued(&sim, q, f)),
            None => sim.run(ctrl.invalidate(&sim, f)),
        }
        .expect("root flush");
        sim.run(ctrl.enable_translation(&sim)).expect("te");
        let dom =
            intel_iommu::Domain::new(sim.alloc(8 * 4096, 4096), 2, &ctrl.unit()).expect("domain");
        let irq = ctrl.irq_handle();
        let buf = sim.alloc(2 * 4096, 4096);
        World {
            sim,
            ctrl,
            root,
            queue,
            dom,
            irq,
            buf,
        }
    }

    fn dma<'a>(
        sim: &'a S,
        irq: &'a IrqHandle<M>,
    ) -> impl FnMut(u64, Access) -> Result<(), Option<Fault>> + 'a {
        move |iova, access| {
            let r = sim.with_device(|m, cx| {
                let mut b = [0u8; 8];
                match access {
                    Access::Read => m.dma_read(cx, NVME, iova, &mut b),
                    Access::Write => m.dma_write(cx, NVME, iova, &b),
                }
            });
            match r {
                Ok(()) => Ok(()),
                // The record the unit logged, as the fault interrupt reads it.
                Err(_) => Err(irq.take_irq().faults().next().copied().map(Fault::from)),
            }
        }
    }

    #[test]
    fn the_dma_layer_runs_over_register_invalidation() {
        let mut w = world(ModelConfig::default(), false);
        let pa = w.buf.bus_addr().0;
        let World {
            sim,
            ctrl,
            root,
            dom,
            irq,
            ..
        } = &mut w;
        let sim = &*sim;
        let mut dma = dma(sim, irq);
        sim.run(dma_layer(sim, root, ctrl, dom, NVME, pa, &mut dma))
            .expect("round trip");
    }

    #[test]
    fn the_dma_layer_runs_over_queued_invalidation_in_caching_mode() {
        let mut w = world(ModelConfig::caching_mode(), true);
        let pa = w.buf.bus_addr().0;
        let World {
            sim,
            ctrl,
            root,
            queue,
            dom,
            irq,
            ..
        } = &mut w;
        let sim = &*sim;
        let mut q = ctrl.queued(queue.as_mut().expect("queue"));
        let mut dma = dma(sim, irq);
        sim.run(dma_layer(sim, root, &mut q, dom, NVME, pa, &mut dma))
            .expect("round trip");
    }

    #[test]
    fn the_sync_queue_contract_holds_for_vtd() {
        for m in [ModelConfig::default(), ModelConfig::caching_mode()] {
            let mut w = world(m, true);
            let pa = w.buf.bus_addr().0;
            let World {
                sim,
                root,
                queue,
                dom,
                irq,
                ..
            } = &mut w;
            let sim = &*sim;
            let q = queue.as_mut().expect("queue");
            sim.run(root.attach_device(sim, q, NVME, dom))
                .expect("attach");
            let mut dma = dma(sim, irq);
            sim.run(unmap_without_waiting(sim, q, dom, pa, &mut dma))
                .expect("submit/poll");
        }
    }

    /// A queue alone cannot apply a write-buffer flush: refused, not
    /// silently dropped.
    #[test]
    fn the_queue_alone_refuses_a_write_buffer_flush() {
        let mut w = world(ModelConfig::default(), true);
        let q = w.queue.as_mut().expect("queue");
        let f = intel_iommu::Flush::write_buffer(true);
        assert_eq!(
            InvalidationQueue::submit(q, &w.sim, &f).map(|_| ()),
            Err(intel_iommu::Invalid::WriteBufferFlush.into())
        );
    }
}

mod amd {
    use super::*;
    use amd_iommu::wire::devid;
    use amd_iommu::{CmdBuffer, Config, Controller, DeviceTable, EventLog, Popped};
    use amd_iommu_model::{AmdIommuModel, CAP_OFFSET, ModelConfig};
    use hw::DmaBuffer;
    use sim::{DMA_BASE, Sim, SimDma, SimMmio};

    type S = Sim<AmdIommuModel>;
    type D = SimDma<AmdIommuModel>;
    type M = SimMmio<AmdIommuModel>;

    const NVME: u16 = devid(0, 4, 0);

    struct World {
        sim: S,
        table: DeviceTable<D>,
        cmd: CmdBuffer<M, D>,
        log: EventLog<M, D>,
        dom: amd_iommu::Domain<D>,
        buf: D,
    }

    /// An IOMMU enabled with Linux's default device table (every device
    /// blocked until attached).
    fn world(m: ModelConfig) -> World {
        let cs = AmdIommuModel::config_space(&m);
        let sim = Sim::new(AmdIommuModel::new(m), DMA_BASE);
        let cfg = Config {
            last_devid: 0xff,
            ..Config::LINUX
        };
        let mut ctrl = Controller::new(sim.mmio(), cfg).expect("IOMMU");
        // The capability says whether maps owe flushes (NpCache).
        ctrl.init_pci(&sim, &cs, u16::from(CAP_OFFSET))
            .expect("capability");
        sim.run(ctrl.handoff(&sim)).expect("handoff");
        let mut table = DeviceTable::new(sim.alloc(8192, 4096), 0xff, false).expect("table");
        table.block_all(&sim);
        let mut cmd = CmdBuffer::new(
            sim.mmio(),
            sim.alloc(8192, 4096),
            sim.alloc(8, 8),
            cfg.timeouts,
        )
        .expect("command buffer");
        let mut log = EventLog::new(sim.mmio(), sim.alloc(8192, 4096)).expect("event log");
        sim.run(ctrl.enable(&sim, &table, &mut cmd, &mut log))
            .expect("enable");
        let dom =
            amd_iommu::Domain::new(sim.alloc(8 * 4096, 4096), 2, 3, &ctrl.unit()).expect("domain");
        let buf = sim.alloc(2 * 4096, 4096);
        World {
            sim,
            table,
            cmd,
            log,
            dom,
            buf,
        }
    }

    fn dma<'a>(
        sim: &'a S,
        log: &'a mut EventLog<M, D>,
    ) -> impl FnMut(u64, Access) -> Result<(), Option<Fault>> + 'a {
        move |iova, access| {
            let r = sim.with_device(|m, cx| {
                let mut b = [0u8; 8];
                match access {
                    Access::Read => m.dma_read(cx, NVME, iova, &mut b),
                    Access::Write => m.dma_write(cx, NVME, iova, &b),
                }
            });
            match r {
                Ok(()) => Ok(()),
                // The record the IOMMU logged, as the event interrupt drains it.
                Err(_) => Err(match log.pop(sim).expect("event log") {
                    Popped::Event(e) => e.fault(),
                    _ => None,
                }),
            }
        }
    }

    #[test]
    fn the_dma_layer_runs_over_the_command_buffer() {
        for m in [ModelConfig::default(), ModelConfig::qemu()] {
            let mut w = world(m);
            let pa = w.buf.bus_addr().0;
            let World {
                sim,
                table,
                cmd,
                log,
                dom,
                ..
            } = &mut w;
            let sim = &*sim;
            let mut dma = dma(sim, log);
            sim.run(dma_layer(sim, table, cmd, dom, NVME, pa, &mut dma))
                .expect("round trip");
        }
    }

    #[test]
    fn the_sync_queue_contract_holds_for_amd_vi() {
        let mut w = world(ModelConfig::default());
        let pa = w.buf.bus_addr().0;
        let World {
            sim,
            table,
            cmd,
            log,
            dom,
            ..
        } = &mut w;
        let sim = &*sim;
        sim.run(table.attach_device(sim, cmd, NVME, dom))
            .expect("attach");
        let mut dma = dma(sim, log);
        sim.run(unmap_without_waiting(sim, cmd, dom, pa, &mut dma))
            .expect("submit/poll");
    }
}
