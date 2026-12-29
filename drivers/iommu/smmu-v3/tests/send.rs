//! D5.4: the control futures are `Send` when the caller's register and
//! memory types are, and their sizes (recorded in the README).

use hw::BusAddr;
use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use smmu_v3::{
    CdTable, CmdQueue, Config, Controller, EventQueue, Firmware, IdRegs, Request, Ste, StreamTable,
};

/// QEMU's ID registers (see `caps.rs`).
const QEMU: IdRegs = IdRegs {
    idr0: 0x0d44_101b,
    idr1: 0x0273_0010,
    idr3: 0x0000_1414,
    idr5: 0x0000_0074,
    iidr: 0,
};

fn mem(len: usize, at: u64) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; len], BusAddr(at))
}

#[test]
fn control_futures_are_send() {
    let hal = hw::NopHal::new();
    let cfg = Config::for_firmware(&Firmware::default());
    // Zeroed registers are not an SMMU; attach with known IDs.
    assert!(Controller::new(ZeroMmio, cfg).is_err());
    let mut ctrl = Controller::attach_with(ZeroMmio, cfg, QEMU).unwrap();
    let caps = *ctrl.caps();
    let mut cmdq = CmdQueue::new(ZeroMmio, mem(4096, 0x1_0000), &caps, cfg.timeouts.sync).unwrap();
    let mut evtq = EventQueue::new(ZeroMmio, mem(4096, 0x2_0000), &caps).unwrap();
    let mut st: StreamTable<_, 1> = StreamTable::two_level(mem(2048, 0x3_0000), &caps, 16).unwrap();
    st.add_l2(&hal, 0, mem(16384, 0x4_0000), &Ste::abort())
        .unwrap();
    let mut cdt = CdTable::new(mem(64, 0x5_0000), 0).unwrap();
    {
        let f = ctrl.enable(&hal, &mut cmdq, &mut evtq, &st);
        assert_send(&f);
        println!("enable: {} bytes", size_of_val(&f));
    }
    {
        let f = ctrl.disable(&hal);
        assert_send(&f);
        println!("disable: {} bytes", size_of_val(&f));
    }
    {
        let f = ctrl.set_gbpa(&hal, true);
        assert_send(&f);
        println!("set_gbpa: {} bytes", size_of_val(&f));
    }
    {
        let f = cmdq.issue(&hal, [smmu_v3::Cmd::cfgi_all()]);
        assert_send(&f);
        println!("cmdq issue: {} bytes", size_of_val(&f));
    }
    {
        let req = Request {
            asid: 1,
            iova: 0,
            size: 4096,
            leaf_size: 4096,
            leaf: true,
            uniform: true,
        };
        let f = cmdq.invalidate(&hal, &req);
        assert_send(&f);
        println!("cmdq invalidate: {} bytes", size_of_val(&f));
    }
    {
        let abort = Ste::abort();
        let f = st.write_ste(&hal, &mut cmdq, 1, &abort);
        assert_send(&f);
        println!("write_ste: {} bytes", size_of_val(&f));
    }
    {
        let f = cdt.write_cd(&hal, &mut cmdq, &[1], 0, &smmu_v3::Cd::INVALID);
        assert_send(&f);
        println!("write_cd: {} bytes", size_of_val(&f));
    }
    // The shared contracts (`halos-iommu`).
    let mut dom = smmu_v3::Domain::<_, 4>::new(
        mem(4096, 0x6_0000),
        smmu_v3::DomainConfig::s1(&caps, 1).unwrap(),
    )
    .unwrap();
    for i in 0..3 {
        assert!(dom.give(mem(4096, 0x10_0000 + i * 0x1000)).is_ok());
    }
    let ctx = smmu_v3::S1Context::new(dom, mem(64, 0x7_0000), &caps).unwrap();
    {
        let f = iommu::Attach::attach_device(&mut st, &hal, &mut cmdq, 1, &ctx);
        assert_send(&f);
        println!("Attach::attach_device: {} bytes", size_of_val(&f));
    }
    {
        let mut ctx = ctx;
        iommu::Domain::map(&mut ctx, &hal, 0, 0x8_0000, 4096, iommu::Prot::READ).unwrap();
        let flush = iommu::Domain::unmap(&mut ctx, 0, 4096).unwrap();
        let f = iommu::Invalidate::invalidate(&mut cmdq, &hal, &flush);
        assert_send(&f);
        println!("Invalidate::invalidate: {} bytes", size_of_val(&f));
    }
}
