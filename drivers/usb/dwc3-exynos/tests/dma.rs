//! Keep all controller and endpoint buffers behind the same stream
//! throughout role changes. Restore the translation before USB wake.
mod common;
use common::{DEVICE, HOST, S, WAKE, clean, config, world_with};
use dwc3::{DrMode, Properties, Quirks};
use dwc3_exynos::{Request, Resource as R, Role};
use dwc3_exynos_model::{ExynosModel, ModelConfig};
use dwc3_model::fixture::{Memory, Stack};
use hw::BusAddr;
use iommu::lease::Lease;
use probe::audit;
use sim::{DmaPages, Sim};
use sysmmu_v9::{
    Block, Config, Controller, Domain, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::{Model, REQUEST, STREAMS, dma_pages};
use usb::wire::ch9::Speed;

async fn apply(s: &S, stack: &mut Stack<ExynosModel>, r: Request) -> bool {
    assert!(s.with_device(|m, _| m.resource(r)));
    let role = r.route.effective().unwrap().role;
    match (r.resource, r.enable) {
        (R::Access, false) => assert!(stack.stopped()),
        (R::Core, on) => {
            let mut props = Properties::LINUX
                .dr_mode(DrMode::Otg)
                .with(Quirks::EXTCON | Quirks::DIS_U2_FREECLK_EXISTS);
            props.maximum_speed = Some(r.route.effective().unwrap().maximum);
            stack.core(s, props, on).await;
        }
        (R::Port, true) => {
            let mode = if role == Role::Host {
                dwc3::Role::Host
            } else {
                dwc3::Role::Device
            };
            stack.select(s, mode).await;
        }
        (R::Transport, true) => {
            let mut flags = xhci::Quirks::WRITE_64_HI_LO;
            if let Some(host) = r.host {
                if host.broken_port_ped {
                    flags |= xhci::Quirks::BROKEN_PORT_PED;
                }
                if host.usb3_lpm {
                    flags |= xhci::Quirks::LPM_SUPPORT;
                }
            }
            stack.start(s, flags).await;
        }
        (R::Transport, false) => stack.stop(s, ExynosModel::core_mut).await,
        (R::CoreSleep, on) => stack.core_sleep(s, on).await,
        (R::TransportSleep, on) => stack.host_sleep(s, on).await,
        _ => {}
    }
    true
}

#[test]
fn gadget_host_and_retained_super_speed_over_sysmmu() {
    let mut profile = ModelConfig::default();
    profile.core.hwparams[0] = (profile.core.hwparams[0] & 0xff_ffff) | (36 << 24);
    let (s, mut c) = world_with(config(), profile);
    let mm = Sim::new(Model::default(), BusAddr(0x4_1000_0000));
    let zero = Block::new(mm.alloc(ROOT, 4096)).unwrap();
    let mut d = Domain::<_, 1>::new(
        mm.alloc(ROOT, 4096),
        mm.alloc(TABLE, 1024),
        Geometry::SYSTEM,
    )
    .unwrap();
    let mut unit = Controller::new(
        mm.mmio(),
        &zero,
        Config {
            vids: 2,
            streams: &STREAMS,
            retain: false,
            ..Config::SYSTEM
        },
    );
    unit.start(&mm).unwrap();
    unit.attach(&mm, 2, &d).unwrap();
    let memory = Memory::reserve(&s, 0x1_8000_0000);
    let maps = [memory.mapping()];
    let mut lease = Lease::new(&d, &maps).unwrap();
    mm.run(lease.activate(&mm, &mut d, &mut unit)).unwrap();
    let mut children = memory.bind(&s, &d, &lease, 0);
    let route = || {
        dma_pages(
            &mm,
            REQUEST,
            &maps,
            |m| Some(BusAddr(m.iova)),
            |a| Some(a.0),
        )
    };
    s.with_bus(|bus| route().unwrap().install(bus));
    s.run(c.start(&s, &mut async |r| apply(&s, &mut children, r).await, DEVICE))
        .unwrap();
    s.run(children.traffic(&s, ExynosModel::core_mut, Speed::Super, 1));
    s.run(c.switch(
        &s,
        &mut async |r| apply(&s, &mut children, r).await,
        Some(HOST),
    ))
    .unwrap();
    s.run(children.traffic(&s, ExynosModel::core_mut, Speed::Super, 2));
    s.run(c.suspend(&s, &mut async |r| apply(&s, &mut children, r).await, WAKE))
        .unwrap();
    unit.suspend(&mm).unwrap();
    assert!(route().is_err());
    s.with_bus(|bus| DmaPages::new(4096).unwrap().install(bus));
    s.with_device(|m, _| m.core_mut().xhci_mut().gate_power());
    unit.resume(&mm).unwrap();
    s.with_bus(|bus| route().unwrap().install(bus));
    s.run(c.resume(&s, &mut async |r| apply(&s, &mut children, r).await, false))
        .unwrap();
    s.run(children.traffic(&s, ExynosModel::core_mut, Speed::Super, 3));
    s.run(c.switch(
        &s,
        &mut async |r| apply(&s, &mut children, r).await,
        Some(DEVICE),
    ))
    .unwrap();
    s.run(children.traffic(&s, ExynosModel::core_mut, Speed::High, 4));
    s.run(c.stop(&s, &mut async |r| apply(&s, &mut children, r).await))
        .unwrap();
    clean(&s);
    assert!(children.stopped());
    s.with_bus(|bus| DmaPages::new(4096).unwrap().install(bus));
    mm.run(lease.release(&mm, &mut d, &mut unit)).unwrap();
    assert!(route().is_err());
    unit.stop(&mm).unwrap();
    let log = s.records();
    assert_eq!(
        audit::sync(&log, dwc3_model::fixture::REGISTERS).next(),
        None
    );
    assert_eq!(
        audit::fences(&log, dwc3_model::fixture::REGISTERS).next(),
        None
    );
}
