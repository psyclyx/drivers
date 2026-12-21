//! Persist physical allocations across a WLFW reset with a fresh QMI
//! peer. Resolve actual CE, DDR, WMI and HTT accesses through pages
//! captured from an independently programmed SMMU v2.
use super::common::{D, DEPTHS, S, SETTINGS, Scratch, assert_clean, config};
use ath10k::{
    Controller, Engine, Profile, Rx, ce,
    htt::{self, Report},
    regs,
    target::{self, FRAME},
    wmi::{Firmware, Management, Request, Sleep, WAKE_ENGINE, WakePolicy, WowFlags},
};
use ath10k_model::{Delivery, Fault, Model, ModelConfig, Reception};
use hw::{BusAddr, DmaBuffer, Segment, dma::Remap};
use iommu::{
    Prot,
    lease::{Lease, Mapping},
};
use probe::audit;
use qcom_icnss::{Boot, Config as Service, Controller as Icnss, Msa, Permissions, Plan, Vote};
use qcom_icnss_model::{Fault as Inject, Model as Remote, Platform, WLAN};
use qmi::wlfw::{MAX_MESSAGE, Mode, id};
use sim::{DmaPages, Sim, SimDma, SimMmio};
use smmu_v2::{Config, Controller as Smmu, Domain, Flush, Policy, Stream};
use smmu_v2_model::{BYTES, FIRST, Model as Translation};

const SID: u16 = FIRST + 5;
const PAGE: u64 = 4096;
const TABLES: usize = 8;
const RANGES: usize = target::HOST + 6;
type Tables = Domain<SimDma<Translation>, TABLES>;
type Mapped = Remap<D>;
type Radio = Controller<SimMmio<Model>, Mapped>;
type Data = htt::Data<Mapped, 2>;

struct Memory {
    mm: Sim<Translation>,
    smmu: Smmu<SimMmio<Translation>>,
    domain: Tables,
}
impl Memory {
    fn new() -> Self {
        let mm = Sim::new(Translation::default(), sim::DMA_BASE);
        let mut smmu = Smmu::new(mm.mmio(), Config::v500(BYTES));
        mm.run(smmu.start(&mm)).unwrap();
        let mut domain = Tables::new(mm.alloc(4096, PAGE), smmu.domain(1).unwrap()).unwrap();
        for _ in 1..TABLES {
            assert!(domain.give(mm.alloc(4096, PAGE)).is_ok());
        }
        mm.run(smmu.attach(&mm, Stream::exact(SID), &domain, Policy::DEFAULT))
            .unwrap();
        Self { mm, smmu, domain }
    }
    fn install(&mut self, s: &S, lease: &mut Lease<'_, Flush>) {
        let mm = &self.mm;
        mm.run(lease.activate(mm, &mut self.domain, &mut self.smmu))
            .unwrap();
        let pages = smmu_v2_model::dma_pages(mm, &mut self.smmu, SID, lease.mappings()).unwrap();
        s.with_bus(|bus| pages.install(bus));
    }
    fn revoke(&mut self, s: &S, lease: &mut Lease<'_, Flush>) {
        s.with_bus(|bus| {
            DmaPages::new(PAGE as u32).unwrap().install(bus);
            let first = lease.mappings()[0];
            assert!(bus.try_read(BusAddr(first.iova), &mut [0]).is_err());
        });
        self.mm
            .run(lease.release(&self.mm, &mut self.domain, &mut self.smmu))
            .unwrap();
        assert!(lease.is_clear());
    }
    fn stop(mut self) {
        self.mm
            .run(self.smmu.detach(&self.mm, Stream::exact(SID)))
            .unwrap();
        self.mm.run(self.smmu.stop(&self.mm)).unwrap();
    }
}

fn layout(s: &S, profile: Profile) -> ([D; RANGES], [Mapping; RANGES]) {
    let mut sizes = [0; RANGES];
    for (size, engine) in sizes.iter_mut().zip(Engine::ALL) {
        *size = DEPTHS.bytes(engine);
    }
    sizes[target::HOST..].copy_from_slice(&[
        target::INDEX_BYTES,
        1024,
        SETTINGS.tx_bytes(),
        SETTINGS.rx.bytes_for(profile),
        4,
        128,
    ]);
    let buffers = sizes.map(|n| s.alloc(n.next_multiple_of(PAGE as usize), PAGE));
    let mut iova = 0x4220_0000;
    let mappings = core::array::from_fn(|i| {
        let len = buffers[i].len() as u64;
        let prot = if i + 1 == RANGES {
            Prot::READ
        } else {
            Prot::RW
        };
        let m = Mapping {
            iova,
            pa: buffers[i].bus_addr().0,
            len,
            prot,
        };
        assert_ne!(m.iova, m.pa);
        iova += len + PAGE;
        m
    });
    (buffers, mappings)
}

struct Client {
    c: Radio,
    fw: Firmware<Mapped>,
    data: Data,
    packet: Mapped,
    work: Scratch,
}
impl Client {
    fn new(
        s: &S,
        buffers: [D; RANGES],
        domain: &Tables,
        lease: &Lease<'_, Flush>,
        profile: Profile,
    ) -> Self {
        let mut items = buffers
            .into_iter()
            .enumerate()
            .map(|(i, dma)| lease.remap(domain, i, dma).ok().unwrap());
        let pipes = Engine::ALL.map(|_| items.next().unwrap());
        let indices = items.next().unwrap();
        let c =
            Controller::with_profile(s.mmio(), ce::Buffers { pipes, indices }, config(), profile)
                .unwrap();
        let fw = Firmware::new(items.next().unwrap(), htt::Format::Native);
        let data = Data::with_profile(
            htt::Buffers {
                bank: items.next().unwrap(),
                pool: items.next().unwrap(),
                index: items.next().unwrap(),
            },
            SETTINGS,
            profile,
        )
        .unwrap();
        let packet = items.next().unwrap();
        assert!(items.next().is_none());
        Self {
            c,
            fw,
            data,
            packet,
            work: Scratch::new(),
        }
    }
    fn start(&mut self, s: &S) -> Management {
        let mut io = self.work.workspace();
        s.run(
            self.c
                .start(s, &mut self.fw, &mut self.data, &mut io, |_| Ok(())),
        )
        .unwrap();
        let mut owner = self.fw.management().unwrap();
        s.run(owner.issue(&mut self.c, s, Request::Echo(0x5292), &mut io, |_| Ok(())))
            .unwrap();
        owner
    }
    fn transmit(&mut self, s: &S, byte: u8) -> u16 {
        self.packet.write_bytes(0, &[byte; 80]);
        self.packet.sync_for_device(0, 80);
        let frames = [Segment::new(self.packet.bus_addr(), 80)];
        let packet = htt::Packet {
            fragments: &frames,
            len: 80,
            vdev: 2,
            tid: 6,
            mode: htt::Encapsulation::Ethernet,
            options: htt::Options::NONE,
            checksum: false,
            frequency: None,
        };
        self.data.transmit(&mut self.c, s, packet).unwrap()
    }
    fn deliver(&mut self, s: &S, handler: impl FnMut(Report<'_, Mapped>)) {
        let mut scratch = [0; FRAME];
        let Some(Rx::Htt(bytes)) = self.c.poll(s, &mut scratch).unwrap() else {
            panic!("HTT")
        };
        assert_eq!(self.data.process(s, bytes, handler), Ok(1));
    }
    fn traffic(&mut self, s: &S, first: u8) {
        for byte in first..first + 5 {
            let id = self.transmit(s, byte);
            self.c.reclaim(s, Engine::Transmit).unwrap();
            self.deliver(s, |report| {
                let Report::Sent(sent) = report else {
                    panic!("TX")
                };
                assert_eq!(sent.id, id);
            });
            let frame = [!byte; 64];
            s.with_device(|m, cx| {
                assert_eq!(m.data().sent.last().unwrap().packet, [byte; 80]);
                assert!(m.receive(
                    cx,
                    [Engine::Data, Engine::Data2, Engine::Data3][usize::from(byte % 3)],
                    Delivery::Ordered,
                    &[Reception::ethernet(&frame)],
                    true
                ));
            });
            self.deliver(s, |report| {
                let Report::Received(packet) = report else {
                    panic!("RX")
                };
                assert_eq!(packet.copy(&mut [0; 128]).unwrap(), &frame);
            });
        }
        assert_eq!(self.data.pending(), 0);
    }
    fn reset(&mut self, s: &S, owner: Management, expected: Option<u16>) {
        assert_clean(s);
        s.with_device(|m, _| m.reset());
        self.c.after_reset(s);
        self.fw.after_reset();
        owner.after_reset(|_| panic!());
        let mut cancelled = Vec::new();
        self.data.after_reset(|tag| cancelled.push(tag));
        assert_eq!(cancelled, expected.as_slice());
    }
}
fn service<'a>(tx: &'a mut [u8], rx: &'a mut [u8]) -> Icnss<'a, 4> {
    let msa = Msa {
        base: 0x1_4000_0000,
        size: 0x1_0000,
        permissions: Permissions::Assign(4096),
    };
    let plan = Plan {
        rails: [Some(Vote::SWITCH); 6],
        reference: Some(0),
        ..Plan::EXTERNAL
    };
    Icnss::new(tx, rx, Service::icnss(msa, plan)).unwrap()
}

fn start(s: &S, service: &mut Icnss<'_, 4>, power: &mut Platform, profile: Profile) -> Remote {
    let mut remote = Remote::default();
    s.run(async {
        let mut action = async |key, on| power.change(key, on);
        service
            .start(&mut remote, s, WLAN, &mut action)
            .await
            .unwrap();
        assert_eq!(
            service
                .wait_ready(&mut remote, s, &mut action)
                .await
                .unwrap(),
            Boot::Ready
        );
        service
            .enable(
                &mut remote,
                s,
                &mut action,
                &profile.configuration(),
                Mode::Mission,
            )
            .await
            .unwrap();
    });
    assert!(service.powered());
    assert_eq!(remote.mode, Mode::Mission);
    assert_eq!(service.assignments(), 2);
    remote
}

#[test]
fn mapped_queue_reuse_after_target_restart() {
    reuse(Profile::Ath10k);
}
#[test]
fn adrastea_mapped_traffic_on_all_three_downlinks_after_restart_and_wake() {
    reuse(Profile::Adrastea {
        steering: true,
        max_msdus: 8,
        extended: false,
    });
}

fn reuse(profile: Profile) {
    let s = Sim::new(Model::new(ModelConfig::firmware()), BusAddr(0x2_4400_0000));
    let mut power = Platform::default();
    let mut tx = [0; MAX_MESSAGE];
    let mut rx = [0; MAX_MESSAGE];
    let mut service = service(&mut tx, &mut rx);
    let mut tables = Memory::new();
    let (buffers, plan) = layout(&s, profile);
    let mut lease = Lease::new(&tables.domain, &plan).unwrap();
    tables.install(&s, &mut lease);
    let mut client = Client::new(&s, buffers, &tables.domain, &lease, profile);
    let mut remote = start(&s, &mut service, &mut power, profile);
    let owner = client.start(&s);
    client.traffic(&s, 1);
    let pins = service.irq_handle(4, 32).unwrap();
    let stale = pins.decode(36);
    let prior = client.c.irq_handle().take_irq(Engine::Data).unwrap();
    s.with_device(|m, _| m.inject(Fault::Pause));
    let tag = client.transmit(&s, 33);
    remote.inject(id::INI, Inject::Restart);
    assert_eq!(
        s.run(service.logging(&mut remote, &s, false)),
        Err(qcom_icnss::Fault::Restart.into())
    );
    client.c.quiesce(&s).unwrap();
    s.run(service.restart_ack(&mut remote, &s)).unwrap();
    assert!(remote.restart_ack);
    assert_eq!(client.data.pending(), 1);
    client.reset(&s, owner, Some(tag));
    tables.revoke(&s, &mut lease);
    s.run(service.after_reset(&s, &mut async |key, on| power.change(key, on)))
        .unwrap();
    assert_eq!(power.held, []);
    tables.install(&s, &mut lease);
    let mut remote = start(&s, &mut service, &mut power, profile);
    let mut owner = client.start(&s);
    assert!(!service.on_irq(&s, stale));
    assert_eq!(client.c.on_irq(&s, prior), ath10k::Escalation::None);
    client.traffic(&s, 50);
    // SNOC holds the link up across system sleep. No optional WLFW
    // POWER_SAVE or SOC_WAKE exchange is needed for CE2 wake.
    let mut io = client.work.workspace();
    s.run(owner.suspend(
        &mut client.c,
        &s,
        Sleep::Policy(WakePolicy {
            pause_interface: false,
            flags: WowFlags::SYSTEM | WowFlags::HTC_WAKE,
            tx_pending: false,
        }),
        &client.data,
        &mut io,
        |_| Ok(()),
    ))
    .unwrap();
    assert!(!client.c.wake_pending(&s).unwrap());
    assert!(service.powered());
    assert_eq!(service.mode(), Some(Mode::Mission));
    assert_eq!(service.assignments(), 2);
    s.with_device(|m, cx| {
        assert_eq!(m.radio().policy, [1, 0x28]);
        m.message(cx, WAKE_ENGINE, 0, &[8, 0, 0, 0], None);
    });
    let irq = client.c.irq_handle().take_irq(WAKE_ENGINE).unwrap();
    assert_eq!(
        client.c.on_irq(&s, irq),
        ath10k::Escalation::Service(WAKE_ENGINE)
    );
    assert!(client.c.wake_pending(&s).unwrap());
    let mut wakes = 0;
    s.run(owner.resume(&mut client.c, &s, &mut io, |msg| {
        if msg == Rx::InitialWake {
            wakes += 1;
        }
        Ok(())
    }))
    .unwrap();
    assert_eq!(wakes, 1);
    assert!(
        !remote
            .ids()
            .any(|cmd| matches!(cmd, id::POWER_SAVE | id::SOC_WAKE))
    );
    client.traffic(&s, 91);
    client.c.quiesce(&s).unwrap();
    s.run(service.stop(&mut remote, &s, &mut async |key, on| power.change(key, on)))
        .unwrap();
    client.reset(&s, owner, None);
    tables.revoke(&s, &mut lease);
    tables.stop();
    s.run(service.after_reset(&s, &mut async |key, on| power.change(key, on)))
        .unwrap();
    assert_eq!(power.held, []);
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
}

#[path = "link.rs"]
mod link;
