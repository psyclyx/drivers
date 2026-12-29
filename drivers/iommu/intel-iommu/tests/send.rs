//! The control futures are `Send` when the caller's types are (D5.4), and
//! their sizes are what an embedder pinning them in a static needs (the
//! README records them).

use hw::dma::HostDma;
use hw::testing::{PresetMmio, assert_send};
use hw::{BusAddr, NopHal};
use intel_iommu::regs::{Cap, DMAR_CAP_REG, DMAR_ECAP_REG, DMAR_VER_REG, Ecap};
use intel_iommu::wire::Flush;
use intel_iommu::{Config, Controller, InvQueue, RootTable};

#[test]
fn control_futures_are_send() {
    let cap = Cap(0)
        .with(Cap::SAGAW, 0b0110)
        .with(Cap::MGAW, 47)
        .with(Cap::ND, 6);
    let ecap = Ecap(0).with(Ecap::QI, 1).with(Ecap::IRO, 0xf);
    let preset = [
        (DMAR_VER_REG.offset, 0x10),
        (DMAR_CAP_REG.offset, cap.0 as u32),
        (DMAR_CAP_REG.offset + 4, (cap.0 >> 32) as u32),
        (DMAR_ECAP_REG.offset, ecap.0 as u32),
        (DMAR_ECAP_REG.offset + 4, (ecap.0 >> 32) as u32),
    ];
    let regs = PresetMmio(&preset);
    let hal = NopHal::new();
    let page = || HostDma::new(vec![0u8; 2 * 4096], BusAddr(0x10_0000));
    let mut ctrl = Controller::new(regs, Config::LINUX).unwrap();
    let root = RootTable::new(page()).unwrap();
    let mut q = InvQueue::new(regs, page(), page(), &ctrl.unit(), ctrl.config().timeouts).unwrap();
    let mut sizes = Vec::new();
    {
        let f = ctrl.handoff(&hal);
        assert_send(&f);
        sizes.push(("handoff", size_of_val(&f)));
    }
    {
        let f = ctrl.set_root_table(&hal, &root);
        assert_send(&f);
        sizes.push(("set_root_table", size_of_val(&f)));
    }
    {
        let f = ctrl.enable_queue(&hal, &mut q);
        assert_send(&f);
        sizes.push(("enable_queue", size_of_val(&f)));
    }
    {
        let f = ctrl.enable_translation(&hal);
        assert_send(&f);
        sizes.push(("enable_translation", size_of_val(&f)));
    }
    {
        let f = ctrl.invalidate(&hal, Flush::root_table(ctrl.caps()));
        assert_send(&f);
        sizes.push(("invalidate", size_of_val(&f)));
    }
    {
        let f = ctrl.invalidate_queued(&hal, &mut q, Flush::NONE);
        assert_send(&f);
        sizes.push(("invalidate_queued", size_of_val(&f)));
    }
    {
        let f = q.invalidate(&hal, Flush::NONE);
        assert_send(&f);
        sizes.push(("InvQueue::invalidate", size_of_val(&f)));
    }
    {
        let f = ctrl.disable_queue(&hal);
        assert_send(&f);
        sizes.push(("disable_queue", size_of_val(&f)));
    }
    // The shared contracts (`halos-iommu`).
    let mut root = root;
    let dom = intel_iommu::Domain::new(page(), 2, &ctrl.unit()).unwrap();
    let sid = intel_iommu::SourceId::new(0, 3, 0);
    {
        let f = iommu::Attach::attach_device(&mut root, &hal, &mut q, sid, &dom);
        assert_send(&f);
        sizes.push(("Attach::attach_device", size_of_val(&f)));
    }
    {
        let mut both = ctrl.queued(&mut q);
        let f = iommu::Invalidate::invalidate(&mut both, &hal, &Flush::NONE);
        assert_send(&f);
        sizes.push(("Queued::invalidate", size_of_val(&f)));
    }
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 1024, "{name} future is {size} bytes");
    }
}
