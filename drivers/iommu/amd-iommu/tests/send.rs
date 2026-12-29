//! The control futures are `Send` when the caller's types are (D5.4), and
//! their sizes are what an embedder pinning them in a static needs (the
//! README records them).

use amd_iommu::wire::{Cmd, Flush};
use amd_iommu::{CmdBuffer, Config, Controller, DeviceTable, Domain, EventLog};
use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let page = |n: usize| HostDma::new(vec![0u8; n * 4096], BusAddr(0x10_0000));
    let cfg = Config {
        last_devid: 0xff,
        ..Config::LINUX
    };
    let mut ctrl = Controller::new(ZeroMmio, cfg).unwrap();
    let unit = ctrl.unit();
    let mut table = DeviceTable::new(page(2), 0xff, false).unwrap();
    let mut cmd = CmdBuffer::new(ZeroMmio, page(2), page(1), cfg.timeouts).unwrap();
    let mut log = EventLog::new(ZeroMmio, page(2)).unwrap();
    let dom = Domain::new(page(4), 2, 3, &unit).unwrap();
    let mut sizes = Vec::new();
    {
        let f = ctrl.handoff(&hal);
        assert_send(&f);
        sizes.push(("handoff", size_of_val(&f)));
    }
    {
        let f = ctrl.disable(&hal);
        assert_send(&f);
        sizes.push(("disable", size_of_val(&f)));
    }
    {
        let f = ctrl.enable(&hal, &table, &mut cmd, &mut log);
        assert_send(&f);
        sizes.push(("enable", size_of_val(&f)));
    }
    {
        let flush = Flush::dte(0x18);
        let f = cmd.invalidate(&hal, &flush);
        assert_send(&f);
        sizes.push(("CmdBuffer::invalidate", size_of_val(&f)));
    }
    {
        let f = cmd.issue(&hal, [Cmd::inv_all()]);
        assert_send(&f);
        sizes.push(("CmdBuffer::issue", size_of_val(&f)));
    }
    {
        let f = cmd.flush_all(&hal, &unit);
        assert_send(&f);
        sizes.push(("CmdBuffer::flush_all", size_of_val(&f)));
    }
    // The shared contracts (`halos-iommu`).
    {
        let f = iommu::Attach::attach_device(&mut table, &hal, &mut cmd, 0x18, &dom);
        assert_send(&f);
        sizes.push(("Attach::attach_device", size_of_val(&f)));
    }
    {
        let f = iommu::Invalidate::invalidate(&mut cmd, &hal, &Flush::NONE);
        assert_send(&f);
        sizes.push(("Invalidate::invalidate", size_of_val(&f)));
    }
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 1024, "{name} future is {size} bytes");
    }
}
