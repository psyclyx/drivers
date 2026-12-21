//! Bind a real PCIe SysMMU domain. Verify range invalidations and
//! retained tokens when a mapping or invalidation fails.
#[path = "memory/pages.rs"]
mod pages;
use hw::{BusAddr, DmaBuffer, Hal, Kind, time::us};
use iommu::{Invalidate, Prot};
use s51xx_power::{
    Error, Fault, Invalid,
    memory::{Mappings, Region},
};
use sim::{DMA_BASE, Sim, SimDma};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Flush, Geometry, Mode,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Abort, Model, REQUEST, STREAMS};

type Space = Domain<SimDma<Model>, 2>;
const FIRST: u64 = REQUEST.address & !4095;
const CFG: Config<'static> = Config {
    vids: 2,
    mode: Mode::Pcie,
    streams: &STREAMS,
    ..Config::SYSTEM
};
fn world() -> (Sim<Model>, Block<SimDma<Model>>, Space) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let b = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let d = Domain::new(
        s.alloc(ROOT, 4096),
        s.alloc(TABLE * 2, 1024),
        Geometry::PCIE,
    )
    .unwrap();
    (s, b, d)
}
const IPC: Region = Region {
    iova: FIRST,
    physical: 0x4_1100_0000,
    bytes: 8192,
    permissions: Prot::RW,
};
const MSI: Region = Region::identity(FIRST + 0x8000, 4096);

#[test]
fn nonidentity_translation_and_unmap() {
    let (s, b, mut d) = world();
    let mut c = Controller::new(s.mmio(), &b, CFG);
    c.start(&s).unwrap();
    c.attach(&s, 2, &d).unwrap();
    let prefix = Region::identity(FIRST + 0xc000, 0x20000)
        .prefix(0x4000)
        .unwrap();
    let regions = [IPC, MSI, prefix];
    let bytes = Sim::new(Model::default(), BusAddr(IPC.physical + 4096));
    let buffer = bytes.alloc(4096, 4096);
    let mut maps = Mappings::new(&mut d, &regions).unwrap();
    assert!(maps.released());
    assert!(maps.active_domain().is_none());
    let buffer = maps.remap(0, buffer).err().unwrap();
    s.run(maps.install(&s, &mut c)).unwrap();
    assert!(maps.ready());
    assert!(maps.active_domain().is_some());
    let buffer = maps.remap(1, buffer).err().unwrap();
    let view = maps.remap(0, buffer).ok().unwrap();
    assert_eq!(view.bus_addr(), BusAddr(FIRST + 4096));
    assert_eq!(maps.translate(FIRST + 0x10000), None);
    assert_eq!(maps.translate(MSI.iova + 512), Some(MSI.physical + 512));
    assert_eq!(
        s.with_device(|m, cx| m.translate(cx, REQUEST)),
        Ok(IPC.physical + 0x31)
    );
    s.run(maps.revoke(&s, &mut c)).unwrap();
    assert!(maps.released());
    let buffer = maps.remap(0, view.into_inner()).err().unwrap();
    assert_eq!(buffer.bus_addr(), BusAddr(IPC.physical + 4096));
    assert_eq!(s.with_device(|m, _| m.ranges.len()), 6);
    assert_eq!(
        s.with_device(|m, cx| m.translate(cx, REQUEST)),
        Err(Abort::Page)
    );
    c.stop(&s).unwrap();
}
#[test]
fn reject_bad_windows_before_mapping() {
    let (_, _, mut d) = world();
    for region in [
        Region { bytes: 0, ..IPC },
        Region {
            permissions: Prot::NOEXEC,
            ..IPC
        },
        Region {
            permissions: Prot::RW | Prot::CACHE | Prot::MMIO,
            ..IPC
        },
        Region { physical: 1, ..IPC },
        Region::identity(1 << 36, 4096),
        Region::identity(4095, 4096),
    ] {
        assert!(matches!(
            Mappings::new(&mut d, &[region]),
            Err(Error::Invalid(Invalid::Region(0)))
        ));
    }
    for regions in [[IPC, IPC], [MSI, IPC]] {
        assert!(matches!(
            Mappings::new(&mut d, &regions),
            Err(Error::Invalid(Invalid::Region(1)))
        ));
    }
    assert!(IPC.prefix(0).is_none());
    assert!(IPC.prefix(IPC.bytes + 1).is_none());
}
#[test]
fn partial_mapping_failure_can_revoke() {
    let (s, b, mut d) = world();
    let mut c = Controller::new(s.mmio(), &b, CFG);
    c.start(&s).unwrap();
    c.attach(&s, 2, &d).unwrap();
    let regions = [
        IPC,
        Region::identity(FIRST + 0x20_0000, 4096),
        Region::identity(FIRST + 0x40_0000, 4096),
    ];
    let mut maps = Mappings::new(&mut d, &regions).unwrap();
    assert!(matches!(
        s.run(maps.install(&s, &mut c)),
        Err(Error::Device(Fault::Mapping(2, _)))
    ));
    assert_eq!(maps.count(), 2);
    s.run(maps.revoke(&s, &mut c)).unwrap();
    assert_eq!(d.free_pages(), 2);
}
struct Pause(bool);
impl Invalidate<Flush> for Pause {
    type Error = Kind;
    async fn invalidate<H: Hal + ?Sized>(&mut self, _: &H, _: &Flush) -> Result<(), Kind> {
        if self.0 {
            core::future::pending().await
        } else {
            Err(Kind::Device)
        }
    }
}
#[test]
fn cancellation_retains_unapplied_flush() {
    let (s, b, mut d) = world();
    let mut c = Controller::new(s.mmio(), &b, CFG);
    c.start(&s).unwrap();
    c.attach(&s, 2, &d).unwrap();
    let mut maps = Mappings::new(&mut d, &[IPC, MSI]).unwrap();
    assert_eq!(
        s.run_within(us(10), maps.install(&s, &mut Pause(true))),
        None
    );
    assert_eq!(maps.count(), 1);
    assert!(maps.pending() && !maps.ready());
    assert!(maps.active_domain().is_none());
    s.run(maps.install(&s, &mut c)).unwrap();
    assert_eq!(s.with_device(|m, _| m.ranges.len()), 2);
    assert_eq!(
        s.run(maps.revoke(&s, &mut Pause(false))),
        Err(Fault::Invalidate(Kind::Device).into())
    );
    assert!(maps.pending() && !maps.released());
    assert_eq!(maps.count(), 1);
    assert_eq!(s.run(maps.install(&s, &mut c)), Err(Invalid::State.into()));
    assert!(maps.active_domain().is_none());
    s.run(maps.revoke(&s, &mut c)).unwrap();
    assert_eq!(s.with_device(|m, _| m.ranges.len()), 4);
    assert!(maps.released());
    assert_eq!(d.free_pages(), 2);
}
#[test]
fn rollback_skips_preexisting_msi_page() {
    let (s, b, mut d) = world();
    let mut c = Controller::new(s.mmio(), &b, CFG);
    c.start(&s).unwrap();
    c.attach(&s, 2, &d).unwrap();
    let owner = Region {
        physical: 0x4_4000_0000,
        ..MSI
    };
    let flush = d
        .map(
            &s,
            owner.iova,
            owner.physical,
            owner.bytes,
            owner.permissions,
        )
        .unwrap()
        .unwrap();
    s.run(c.invalidate(&s, &flush)).unwrap();
    d.flushed(flush);
    let mut maps = Mappings::new(&mut d, &[IPC, MSI]).unwrap();
    assert!(matches!(
        s.run(maps.install(&s, &mut c)),
        Err(Error::Device(Fault::Mapping(1, _)))
    ));
    assert_eq!(maps.count(), 1);
    s.run(maps.revoke(&s, &mut c)).unwrap();
    assert!(maps.released());
    assert_eq!(maps.translate(IPC.iova), None);
    assert_eq!(maps.translate(MSI.iova), Some(owner.physical));
    let flush = d.unmap(owner.iova, owner.bytes).unwrap();
    s.run(c.invalidate(&s, &flush)).unwrap();
    d.flushed(flush);
    c.stop(&s).unwrap();
}
