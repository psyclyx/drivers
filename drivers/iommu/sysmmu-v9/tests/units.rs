//! Translation groups, power loss, IRQ routing and firmware register ABI.
use hw::{BusAddr, Mmio, NopHal, dma::HostDma, testing::ZeroMmio};
use iommu::{Access, Attach, Invalidate, Prot, Reason};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Error, Fault, Geometry, Invalid, Mode, Secure, State,
    Unsupported,
    regs::{ATTRIBUTE_VM, CTRL_VM, FLPT_BASE_VM, vm},
    sync_group,
    wire::{ROOT, SMALL, TABLE},
};
use sysmmu_v9_model::{Abort, Injection, Model, ModelConfig, REQUEST, STREAMS};
type Space = Domain<SimDma<Model>, 1>;
type Host<'a> = Controller<'a, SimMmio<Model>, SimDma<Model>>;
fn world() -> (Sim<Model>, Block<SimDma<Model>>, Space) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let b = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let d = Domain::new(s.alloc(ROOT, 4096), s.alloc(TABLE, 1024), Geometry::SYSTEM).unwrap();
    (s, b, d)
}
const CFG: Config<'static> = Config {
    vids: 6,
    qos: Some(13),
    streams: &STREAMS,
    ..Config::SYSTEM
};
#[test]
fn group_and_access() {
    let (sim, b, mut domain) = world();
    let mut c = Controller::new(sim.mmio(), &b, CFG);
    let info = c.start(&sim).unwrap();
    assert_eq!((info.bits, info.vms), (36, 4));
    assert_eq!(sim.mmio().read(vm(CTRL_VM, 0)), 0);
    sim.with_device(|model, _| assert_eq!(model.stream(1, 4), [0x0101_0045, 0x101, 45, 255]));
    let base = REQUEST.address & !4095;
    assert!(
        domain
            .map(&sim, base, 0x8000, SMALL, Prot::READ)
            .unwrap()
            .is_none()
    );
    c.attach(&sim, 6, &domain).unwrap();
    for vid in [1, 2] {
        let req = sysmmu_v9_model::Request { vid, ..REQUEST };
        assert_eq!(sim.with_device(|d, cx| d.translate(cx, req)), Ok(0x8031));
        assert_eq!(
            sim.mmio().read(vm(ATTRIBUTE_VM, vid)),
            (2 << 16) | (1 << 11) | (13 << 7) | 4
        );
    }
    let irq = c.split_irq().unwrap();
    let wr = sysmmu_v9_model::Request {
        access: Access::Write,
        ..REQUEST
    };
    assert_eq!(
        sim.with_device(|d, cx| d.translate(cx, wr)),
        Err(Abort::Permission)
    );
    assert!(sim.irq_asserted());
    let e = irq.take_irq().unwrap().unwrap();
    assert_eq!(e.address(), REQUEST.address);
    assert_eq!(
        (e.pmmu(), e.sid(), e.axi),
        (Some(1), Some(45), Some(REQUEST.axi))
    );
    assert_eq!((e.asid(), e.burst()), (0x303, 5));
    let fault = iommu::Fault::from(e);
    assert_eq!(
        (fault.access, fault.reason, fault.pasid),
        (Access::Write, Reason::Permission, Some(1))
    );
    c.on_irq(e).unwrap();
    assert!(!sim.irq_asserted());
    assert!(c.on_irq(e).is_err());
    let flush = domain.unmap(base, SMALL).unwrap();
    assert_eq!(
        sim.with_device(|d, cx| d.translate(cx, REQUEST)),
        Ok(0x8031)
    );
    sync_group(core::slice::from_mut(&mut c), &sim, &flush).unwrap();
    domain.flushed(flush);
    assert_eq!(
        sim.with_device(|d, cx| d.translate(cx, REQUEST)),
        Err(Abort::Page)
    );
    sim.with_device(|model, _| {
        assert_eq!(
            model.ranges,
            [(1, 0xa0_0100, 0xa0_0100), (2, 0xa0_0100, 0xa0_0100)]
        );
    });
    c.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
    c.stop(&sim).unwrap();
}
#[test]
fn suspend_restore_and_detach() {
    let (sim, block, domain) = world();
    let mut c = Controller::new(sim.mmio(), &block, CFG);
    c.start(&sim).unwrap();
    sim.run(c.attach_device(&sim, &mut (), 1, &domain)).unwrap();
    c.suspend(&sim).unwrap();
    assert!(c.irq_handle().is_err());
    sim.with_device(|m, _| m.inject(Injection::PowerLoss));
    c.resume(&sim).unwrap();
    let root = sim.mmio().read(vm(FLPT_BASE_VM, 1));
    assert_eq!(u64::from(root) << 12, domain.base());
    assert_eq!(c.root(1), Ok(Some(domain.base())));
    assert_eq!(c.root(2), Ok(None));
    assert_eq!(c.root(0), Err(Error::Invalid(Invalid::Vid)));
    sim.run(<Host<'_> as Attach<Space, ()>>::detach_device(
        &mut c,
        &sim,
        &mut (),
        1,
    ))
    .unwrap();
    assert_eq!(c.root(1), Ok(None));
    assert_eq!(
        u64::from(sim.mmio().read(vm(FLPT_BASE_VM, 1))) << 12,
        block.base()
    );
    assert_eq!(
        sim.with_device(|m, cx| m.translate(cx, REQUEST)),
        Err(Abort::Page)
    );
}

#[test]
fn incompatible_and_ignored_programming() {
    let (sim, b, d) = world();
    let mut c = Controller::new(
        sim.mmio(),
        &b,
        Config {
            qos: Some(16),
            ..CFG
        },
    );
    assert_eq!(c.start(&sim), Err(Error::Invalid(Invalid::Qos)));
    let mut c = Controller::new(
        sim.mmio(),
        &b,
        Config {
            mode: Mode::Pcie,
            ..CFG
        },
    );
    c.start(&sim).unwrap();
    assert_eq!(c.attach(&sim, 6, &d), Err(Error::Invalid(Invalid::Domain)));
    c.stop(&sim).unwrap();
    let mut c = Controller::new(sim.mmio(), &b, CFG);
    c.start(&sim).unwrap();
    sim.with_device(|m, _| m.inject(Injection::Ignore(vm(FLPT_BASE_VM, 1).offset)));
    assert_eq!(
        c.attach(&sim, 2, &d),
        Err(Error::Device(Fault::Write(vm(FLPT_BASE_VM, 1).offset)))
    );
    assert_eq!(c.state(), State::Failed);
    c.stop(&sim).unwrap();
    sim.with_device(|m, _| {
        *m = Model::new(ModelConfig {
            wide: false,
            ..ModelConfig::default()
        });
    });
    assert_eq!(c.start(&sim).unwrap().bits, 32);
    assert_eq!(c.attach(&sim, 2, &d), Err(Error::Invalid(Invalid::Domain)));
    c.stop(&sim).unwrap();
    sim.with_device(|m, _| {
        *m = Model::new(ModelConfig {
            contexts: 0,
            ..ModelConfig::default()
        });
    });
    assert_eq!(c.start(&sim), Err(Error::Unsupported(Unsupported::Layout)));
}
#[test]
fn secure_irq() {
    let base = 0x1234_0000;
    let sec = Secure::new(base, 2).unwrap();
    let mut firmware = smccc_model::Model::default();
    for _ in 0..2 {
        firmware.status(2);
        firmware.status(0x4321_abcd);
        firmware.status(1 << 21 | 0xc << 22 | 1 << 20);
    }
    firmware.status(0);
    let event = sec.take_irq(&mut firmware).unwrap().unwrap();
    assert!(event.secure);
    assert_eq!(event.address(), 0xc_4321_abcd);
    assert_eq!(event.sid(), None);
    sec.acknowledge(&mut firmware, event).unwrap();
    assert_eq!(
        firmware.calls[0],
        [0x8200_20d0, 0x1234_9060, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        firmware.calls[6],
        [0x8200_20d7, 0x1234_1000, 2, 0, 0, 0, 0, 0]
    );
    firmware.status(0xdead_0010);
    assert_eq!(
        sec.take_irq(&mut firmware),
        Err(Error::Device(Fault::Secure(0xdead_0010)))
    );
    firmware.vanish();
    assert_eq!(sec.take_irq(&mut firmware), Err(Error::Gone));
}
#[test]
fn send() {
    let h = NopHal::new();
    let buf = |size, addr| HostDma::new(vec![0u8; size], BusAddr(addr));
    let block = Block::new(buf(ROOT, 0)).unwrap();
    let mut d =
        Domain::<_, 1>::new(buf(ROOT, 0x40000), buf(TABLE, 0x80000), Geometry::SYSTEM).unwrap();
    assert!(d.map(&h, 0, 0, SMALL, Prot::READ).unwrap().is_none());
    let f = d.unmap(0, SMALL).unwrap();
    let mut c = Controller::new(ZeroMmio, &block, CFG);
    let mut channel = ();
    {
        let f = c.attach_device(&h, &mut channel, 1, &d);
        hw::testing::assert_send(&f);
        println!("attach {}", size_of_val(&f));
    }
    {
        let f = c.invalidate(&h, &f);
        hw::testing::assert_send(&f);
        println!("invalidate {}", size_of_val(&f));
    }
    {
        let f = <Controller<'_, _, _> as Attach<Domain<HostDma<Vec<u8>>, 1>, ()>>::detach_device(
            &mut c,
            &h,
            &mut channel,
            1,
        );
        hw::testing::assert_send(&f);
        println!("detach {}", size_of_val(&f));
    }
}
