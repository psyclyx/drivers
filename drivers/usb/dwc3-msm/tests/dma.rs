//! Keep the 32-bit child rings above 4 GiB of physical memory. Switch
//! roles, atomically change the three fabric votes on resume and retain
//! the configured xHCI device across a full SMMU mapping withdrawal.
mod common;
use common::{GADGET, HOST, S, SLEEP, config, model};
use dwc3::{DrMode, Properties, Quirks};
use dwc3_model::fixture::{Memory, Stack};
use dwc3_msm::{Bandwidth, Controller, Link, Request, Resource as R, Role, Suspend};
use dwc3_msm_model::MsmModel;
use hw::BusAddr;
use interconnect::{Bandwidth as Rate, Path as _};
use iommu::lease::Lease;
use probe::audit;
use qcom_icc::{
    Binding, Config, Controller as Fabric, Path, Ports,
    holi::{MASTER_AMPSS_M0, MASTER_USB3_0, SLAVE_EBI, SLAVE_IPA_CFG, SLAVE_USB3},
};
use qcom_icc_model::{Clocks, Model as Network, Service};
use sim::{DmaPages, Sim, SimMmio};
use smmu_v2::{Config as SmmuConfig, Controller as Smmu, Domain, Policy, Stream};
use smmu_v2_model::{BYTES, FIRST, Model as Translation, dma_pages};
use usb::wire::ch9::Speed;

const SID: u16 = FIRST + 5;
type Paths<'a> = Ports<'a, SimMmio<Network>, SimMmio<Network>, Clocks, 3, 3>;
fn bindings() -> [Binding; 3] {
    let paths = [
        (MASTER_USB3_0, SLAVE_EBI),
        (MASTER_USB3_0, SLAVE_IPA_CFG),
        (MASTER_AMPSS_M0, SLAVE_USB3),
    ];
    core::array::from_fn(|client| Binding {
        client,
        path: Path::new(paths[client].0, paths[client].1).unwrap(),
        active_only: false,
    })
}
fn core(m: &mut MsmModel) -> &mut dwc3_model::Dwc3Model {
    m.core_mut().unwrap()
}
struct Children<'a> {
    io: Stack<MsmModel>,
    bus: Paths<'a>,
    rpm: &'a mut Service,
    votes: Vec<Option<Bandwidth>>,
}
impl Children<'_> {
    async fn vote(&mut self, s: &S, vote: Option<Bandwidth>) {
        let rates = match vote {
            None => [Rate::ZERO; 3],
            Some(point) => {
                let data = match point {
                    Bandwidth::Nominal => Rate::kbps(700_000, 1_200_000),
                    Bandwidth::Svs => Rate::kbps(120_000, 500_000),
                };
                [data, Rate::kbps(0, 4_000), Rate::kbps(0, 30_000)]
            }
        };
        self.bus.request(self.rpm, s, rates).await.unwrap();
        assert_eq!(self.bus.pending(), None);
        assert_eq!(
            self.bus
                .committed()
                .map(|r| r.map_or(Rate::ZERO, |x| x.bandwidth)),
            rates
        );
        self.votes.push(vote);
    }
    async fn apply(&mut self, s: &S, r: Request) -> bool {
        assert!(s.with_device(|m, cx| m.resource(cx.now(), r)));
        match (r.resource, r.enable) {
            (R::Bandwidth, on) => self.vote(s, on.then_some(r.bandwidth)).await,
            (R::Dwc3, on) => {
                let props = Properties::LINUX.dr_mode(DrMode::Otg).with(
                    Quirks::DIS_U2_SUSPHY
                        | Quirks::DIS_U3_SUSPHY
                        | Quirks::EXTCON
                        | Quirks::IS_UTMI_L1_SUSPEND
                        | Quirks::HAS_LPM_ERRATUM
                        | Quirks::DISABLE_CLK_GATING
                        | Quirks::USB3_LPM_CAPABLE,
                );
                self.io.core(s, props, on).await;
            }
            (R::Port, true) => {
                let role = if r.session.role == Role::Host {
                    dwc3::Role::Host
                } else {
                    dwc3::Role::Device
                };
                self.io.select(s, role).await;
            }
            (R::Transport, true) => {
                self.io
                    .start(
                        s,
                        xhci::Quirks::WRITE_64_HI_LO
                            | xhci::Quirks::SG_TRB_CACHE_SIZE_QUIRK
                            | xhci::Quirks::LPM_SUPPORT,
                    )
                    .await;
            }
            (R::Transport, false) => self.io.stop(s, core).await,
            (R::Quiesced, true) => {
                self.io.host_sleep(s, true).await;
                self.io.core_sleep(s, true).await;
            }
            (R::Quiesced, false) => {
                self.io.core_sleep(s, false).await;
                self.io.host_sleep(s, false).await;
            }
            _ => {}
        }
        true
    }
}

#[test]
fn host_and_gadget_over_translated_memory_and_fabric() {
    let mut profile = dwc3_model::ModelConfig::default();
    profile.hwparams[0] = (profile.hwparams[0] & 0xff_ffff) | (32 << 24);
    profile.xhci.ac64 = false;
    let s = Sim::new(
        MsmModel::with_core(model(), profile),
        BusAddr(0x4_9000_0000),
    );
    let mut c = Controller::new(s.mmio(), config());

    let mem = Sim::new(Network::default(), sim::DMA_BASE);
    let sys = Sim::new(Network::default(), sim::DMA_BASE);
    let mut icc = Fabric::<_, _, 3>::new(mem.mmio(), sys.mmio(), Config::HOLI).unwrap();
    let mut clocks = Clocks::default();
    let mut rpm = Service::default();
    s.run(icc.start(&mut rpm, &mut clocks, &s)).unwrap();
    s.run(icc.sync(&mut rpm, &mut clocks, &s)).unwrap();

    let mm = Sim::new(Translation::default(), sim::DMA_BASE);
    let mut unit = Smmu::new(mm.mmio(), SmmuConfig::v500(BYTES));
    mm.run(unit.start(&mm)).unwrap();
    let mut d = Domain::<_, 8>::new(mm.alloc(4096, 4096), unit.domain(1).unwrap()).unwrap();
    for _ in 1..8 {
        assert!(d.give(mm.alloc(4096, 4096)).is_ok());
    }
    mm.run(unit.attach(&mm, Stream::exact(SID), &d, Policy::DEFAULT))
        .unwrap();
    let memory = Memory::reserve(&s, 0x8100_0000);
    let maps = [memory.mapping()];
    let mut lease = Lease::new(&d, &maps).unwrap();
    mm.run(lease.activate(&mm, &mut d, &mut unit)).unwrap();
    let mut children = Children {
        io: memory.bind(&s, &d, &lease, 0),
        bus: icc.ports(&mut clocks, bindings()).unwrap(),
        rpm: &mut rpm,
        votes: Vec::new(),
    };
    s.with_bus(|b| dma_pages(&mm, &mut unit, SID, &maps).unwrap().install(b));
    s.run(c.start(&s, &mut async |r| children.apply(&s, r).await, GADGET))
        .unwrap();
    c.connected().unwrap();
    s.run(children.io.traffic(&s, core, Speed::Super, 1));
    s.run(c.switch(&s, &mut async |r| children.apply(&s, r).await, Some(HOST)))
        .unwrap();
    s.run(children.io.traffic(&s, core, Speed::High, 2));
    let sleep = Suspend {
        link: Link::High,
        ..SLEEP
    };
    s.run(c.suspend(&s, &mut async |r| children.apply(&s, r).await, sleep))
        .unwrap();
    assert_eq!(children.votes.last(), Some(&None));
    s.with_bus(|bus| DmaPages::new(4096).unwrap().install(bus));
    s.with_device(|m, _| core(m).xhci_mut().gate_power());
    mm.run(lease.release(&mm, &mut d, &mut unit)).unwrap();
    assert!(lease.is_clear());
    mm.run(lease.activate(&mm, &mut d, &mut unit)).unwrap();
    s.with_bus(|b| dma_pages(&mm, &mut unit, SID, &maps).unwrap().install(b));
    s.run(c.resume(&s, &mut async |r| children.apply(&s, r).await))
        .unwrap();
    assert_eq!(children.votes.last(), Some(&Some(Bandwidth::Svs)));
    s.run(children.io.traffic(&s, core, Speed::High, 3));
    s.run(c.switch(&s, &mut async |r| children.apply(&s, r).await, Some(GADGET)))
        .unwrap();
    assert_eq!(children.votes.last(), Some(&Some(Bandwidth::Nominal)));
    s.run(children.io.traffic(&s, core, Speed::Super, 4));
    s.run(c.stop(&s, &mut async |r| children.apply(&s, r).await))
        .unwrap();
    assert!(children.io.stopped());
    assert_eq!(children.votes.last(), Some(&None));
    assert_eq!(children.bus.committed(), [None; 3]);
    s.with_device(|m, _| {
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        assert_eq!(m.held(), []);
    });
    s.with_bus(|bus| DmaPages::new(4096).unwrap().install(bus));
    mm.run(lease.release(&mm, &mut d, &mut unit)).unwrap();
    mm.run(unit.detach(&mm, Stream::exact(SID))).unwrap();
    mm.run(unit.stop(&mm)).unwrap();
    s.run(icc.stop(&mut rpm, &mut clocks, &s)).unwrap();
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
