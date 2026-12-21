//! One simulated bus with separate WLAN and IPA stream IDs. The firmware
//! accesses the shared RAM at identity addresses. The SMMU independently
//! walks hardware tables for the relocated rings and MMIO doorbells.
use super::{
    HEADER,
    common::{DEPTHS, SETTINGS, WDI, config, firmware},
    ignore, tx_header,
};
use ath10k::{
    Controller, Engine, Error, Invalid, ce, htt,
    target::{FRAME, INDEX_BYTES},
    wdi::{self, DoorbellPlan, Doorbells, IpaMapping, Offload, Resources},
};
use ath10k_model::Model;
use hw::{BusAddr, ByteSource, DmaBuffer, Instant, Segment};
use iommu::{
    Access, PageSizes, Prot,
    lease::{Lease, Mapping},
};
use iommu_model::Space;
use qcom_ipa::smmu::{Bank, Context, Pool, Width as Mask};
use sim::{Ctx, Device, Sim, SimDma, SimMmio, Width};
use smmu_v2::{Config, Controller as Smmu, Domain, Policy, Query, Resume, Stream};
use smmu_v2_model::{BYTES, FIRST, Model as Translation};

const WLAN: u16 = FIRST + 5;
const IPA: u16 = FIRST + 7;
const PAGE: u64 = 4096;
const BASE: u64 = 0x0100_0000;
const WINDOW: Segment = Segment::new(BusAddr(BASE * 3), 8192);
const MEMORY: Error = Error::Invalid(Invalid::Memory);

struct System {
    radio: Model,
    translation: Translation,
}
impl Device for System {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if o < BYTES {
            self.translation.mmio_read(cx, o, w)
        } else {
            self.radio.mmio_read(cx, o, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if o < BYTES {
            self.translation.mmio_write(cx, o, w, v);
        } else {
            self.radio.mmio_write(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.radio.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.radio.irq_asserted() || self.translation.irq_asserted()
    }
}
type Io = SimMmio<System>;
type Mem = SimDma<System>;
type Tables = Domain<Mem, 8>;
struct Lab {
    sim: Sim<System>,
    ctl: Controller<Io, Mem>,
    data: htt::Data<Mem, 2>,
    offload: Offload<Mem>,
}
fn lab() -> Lab {
    let s = Sim::new(
        System {
            radio: Model::new(firmware()),
            translation: Translation::default(),
        },
        BusAddr(BASE),
    );
    let ctl = Controller::new(
        s.mmio(),
        ce::Buffers {
            pipes: Engine::ALL.map(|id| s.alloc(DEPTHS.bytes(id), 64)),
            indices: s.alloc(INDEX_BYTES, 64),
        },
        config(),
    )
    .unwrap();
    let alloc = |n: usize| s.alloc(n.next_multiple_of(PAGE as usize), PAGE);
    let data = htt::Data::new(
        htt::Buffers {
            bank: alloc(SETTINGS.tx_bytes()),
            pool: alloc(SETTINGS.rx.bytes()),
            index: alloc(4),
        },
        SETTINGS,
    )
    .unwrap();
    let sizes = WDI.layout(SETTINGS).unwrap();
    let offload = Offload::new(
        wdi::Buffers {
            tx: alloc(sizes.tx),
            ce: alloc(sizes.ce),
            rx: alloc(sizes.rx),
            returns: alloc(sizes.returns),
            indices: alloc(wdi::INDICES),
            pool: alloc(sizes.pool),
        },
        WDI,
        &data,
    )
    .unwrap();
    Lab {
        sim: s,
        ctl,
        data,
        offload,
    }
}
fn layout(r: Resources, physical: BusAddr) -> IpaMapping {
    let mut aliases = r.shared(BusAddr(0x0280_003c));
    aliases.tx = BusAddr(0x0280_1000);
    aliases.rx = BusAddr(0x0280_2000);
    aliases.ce = BusAddr(0x0280_3000);
    IpaMapping {
        aliases,
        registers: BusAddr(physical.0 - (wdi::CE_DOORBELL as u64 & !4095)),
        coherent: true,
    }
}
fn attach(s: &Sim<System>, smmu: &mut Smmu<Io>, sid: u16, bank: u8) -> Tables {
    let mut domain = Tables::new(s.alloc(4096, PAGE), smmu.domain(bank).unwrap()).unwrap();
    for _ in 0..7 {
        assert!(domain.give(s.alloc(4096, PAGE)).is_ok());
    }
    s.run(smmu.attach(s, Stream::exact(sid), &domain, Policy::DEFAULT))
        .unwrap();
    domain
}
fn query(sid: u16, a: BusAddr, access: Access) -> Query {
    Query {
        sid,
        iova: a.0,
        access,
        privileged: false,
        instruction: false,
    }
}

fn transfer(s: &Sim<System>, map: IpaMapping, native: Doorbells, bells: Doorbells) {
    let header = tx_header(1, HEADER).unwrap();
    s.with_device(|m, cx| {
        let frame = m.radio.wdi_tx(cx, &header, &[0xbd; 42]).unwrap();
        assert_eq!(m.radio.wdi_rx(cx, 1, &frame).unwrap(), frame);
        let w = m.radio.wdi().unwrap();
        assert_eq!(w.bells, [bells.tx, bells.rx]);
        assert_eq!(w.writes.len(), 2);
        for &(a, v) in &w.writes {
            m.translation
                .dma(cx, query(WLAN, a, Access::Write), &mut v.to_le_bytes())
                .unwrap();
        }
        assert_eq!(cx.read_u32_le(native.tx), w.writes[0].1);
        assert_eq!(cx.read_u32_le(native.rx), w.writes[1].1);
        let a = map.aliases;
        let mut desc = [0; 16];
        m.translation
            .dma(cx, query(IPA, a.rx, Access::Read), &mut desc)
            .unwrap();
        assert_eq!(desc.u32_at(12), frame.len() as u32);
        let mut data = [0; 56];
        m.translation
            .dma(
                cx,
                query(IPA, BusAddr(desc.u64_at(0)), Access::Read),
                &mut data,
            )
            .unwrap();
        assert_eq!(data.as_slice(), frame);
        assert_eq!(
            m.translation.translate(cx, query(IPA, a.tx, Access::Read)),
            Ok(w.rings[0].0)
        );
        assert_eq!(
            m.translation.translate(cx, query(IPA, a.ce, Access::Write)),
            Ok(w.rings[1].0)
        );
        m.translation
            .dma(
                cx,
                query(IPA, a.ce_doorbell, Access::Write),
                &mut 1_u32.to_le_bytes(),
            )
            .unwrap();
        assert_eq!(
            cx.read_u32_le(map.registers.offset(wdi::CE_DOORBELL as u64)),
            1
        );
        assert_eq!(m.radio.violations(), [] as [&str; 0]);
    });
}

#[test]
fn two_streams_and_doorbell_round_trip() {
    let Lab {
        sim: s,
        mut ctl,
        mut data,
        mut offload,
    } = lab();
    // WLAN RAM precedes the physical register pages and both table sets.
    let ce = s.alloc(4096, PAGE);
    let gsi = s.alloc(4096, PAGE);
    let mut smmu = Smmu::new(s.mmio(), Config::v500(BYTES));
    s.run(smmu.start(&s)).unwrap();
    let mut wlan = attach(&s, &mut smmu, WLAN, 1);
    let mut ipa = attach(&s, &mut smmu, IPA, 2);
    let ram = [Mapping::cover(
        BASE,
        BASE,
        ce.bus_addr().0 - BASE,
        Prot::RW | Prot::CACHE,
        PAGE,
    )
    .unwrap()];
    let mut own = Lease::new(&wlan, &ram).unwrap();
    s.run(own.activate(&s, &mut wlan, &mut smmu)).unwrap();

    let mut bytes = [0; FRAME];
    ctl.configure(&s).unwrap();
    s.run(ctl.start_htc(&s, &mut bytes)).unwrap();
    s.run(ctl.start_htt(&s, &mut data, &mut bytes, |_| Ok(())))
        .unwrap();
    offload.prepare_for(&ctl, &data, &s).unwrap();
    let mut slots = [Mapping::EMPTY; 8];
    let map = layout(offload.resources(), ce.bus_addr());
    let plan = offload.ipa_plan(&wlan, &ipa, map, &mut slots).unwrap();
    // Verify the page-expanded extents against the actual IPA DMA
    // aperture before either peer gets a doorbell.
    for context in [Context::Ap, Context::Uc] {
        for m in plan {
            let end = Pool {
                start: m.iova + m.len - 1,
                bytes: 1,
            };
            let reserved = Bank::new(&ipa, context, Mask::Bits32, map.coherent, Some(end)).unwrap();
            assert!(matches!(
                reserved.lease(&ipa, plan),
                Err(iommu::lease::Invalid::Overlap)
            ));
        }
    }
    let bank = Bank::new(
        &ipa,
        Context::Ap,
        Mask::Bits32,
        map.coherent,
        Some(Pool {
            start: WINDOW.addr.0,
            bytes: PAGE,
        }),
    )
    .unwrap();
    let mut peer = bank.lease(&ipa, plan).unwrap();
    s.run(peer.activate(&s, &mut ipa, &mut smmu)).unwrap();
    let native = Doorbells {
        tx: gsi.bus_addr().offset(0x40),
        rx: gsi.bus_addr().offset(0x60),
    };
    let door = DoorbellPlan::new(&wlan, WINDOW, native).unwrap();
    assert_eq!(door.mappings().len(), 1);
    let radio = Bank::new(&wlan, Context::Wlan, Mask::Bits32, true, None).unwrap();
    let mut words = radio.lease(&wlan, door.mappings()).unwrap();
    s.run(words.activate(&s, &mut wlan, &mut smmu)).unwrap();
    let bells = door.bells();
    s.run(offload.bind(&mut ctl, &s, &data, bells, &mut bytes, ignore))
        .unwrap();
    s.run(offload.enable(&mut ctl, &s, &mut bytes, ignore))
        .unwrap();
    transfer(&s, map, native, bells);
    // A read-only ready ring remains protected even after a successful
    // read has populated the hardware translation cache.
    assert!(
        s.with_device(|m, cx| m
            .translation
            .translate(cx, query(IPA, map.aliases.rx, Access::Write)))
            .is_err()
    );
    let irq = smmu.irq_handle().unwrap().take_irq(2).unwrap().unwrap();
    smmu.on_irq(&s, irq, Resume::Terminate).unwrap();
    s.run(offload.pause(&mut ctl, &s, &mut bytes, ignore))
        .unwrap();
    ctl.quiesce(&s).unwrap();
    s.with_device(|m, _| m.radio.reset());
    ctl.after_reset(&s);
    data.after_reset(|_| panic!());
    offload.after_reset(&s);
    s.run(words.release(&s, &mut wlan, &mut smmu)).unwrap();
    s.run(peer.release(&s, &mut ipa, &mut smmu)).unwrap();
    s.run(own.release(&s, &mut wlan, &mut smmu)).unwrap();

    for (bank, sid, a, access) in [
        (2, IPA, map.aliases.rx, Access::Read),
        (1, WLAN, bells.tx, Access::Write),
    ] {
        assert!(
            s.with_device(|m, cx| m.translation.translate(cx, query(sid, a, access)))
                .is_err()
        );
        let irq = smmu.irq_handle().unwrap().take_irq(bank).unwrap().unwrap();
        smmu.on_irq(&s, irq, Resume::Terminate).unwrap();
        s.run(smmu.detach(&s, Stream::exact(sid))).unwrap();
    }
    s.run(smmu.stop(&s)).unwrap();
}

#[test]
fn fragmented_backing_and_invalid_aliases() {
    let Lab { offload, .. } = lab();
    let r = offload.resources();
    let mut src = Space::default();
    let dst = Space::default();
    let mut slots = [Mapping::EMPTY; 64];
    let map = layout(r, BusAddr(0x0200_0000));
    assert_eq!(offload.ipa_plan(&src, &dst, map, &mut slots), Err(MEMORY));
    let mut next = 0x2000_0000;
    for segment in [r.tx, r.ce, r.rx, r.returns, r.indices, r.pool, r.receive] {
        let mut addr = segment.addr.0 & !4095;
        while addr < segment.end() {
            src.maps.insert(addr, (next, PAGE, Prot::RW));
            next += 2 * PAGE;
            addr += PAGE;
        }
    }
    let plan = offload.ipa_plan(&src, &dst, map, &mut slots).unwrap();
    assert_eq!(plan.len(), src.maps.len() + 1);
    assert_eq!(plan[0].pa, 0x2000_0000);
    assert_eq!(plan[0].iova, map.aliases.tx.0);
    assert_eq!(plan[0].prot, Prot::READ | Prot::CACHE | Prot::NOEXEC);
    assert_eq!(plan[1].prot, Prot::RW | Prot::CACHE | Prot::NOEXEC);
    assert_eq!(plan[3].prot, Prot::WRITE | Prot::CACHE | Prot::NOEXEC);
    assert_eq!(
        plan.last().unwrap().prot,
        Prot::WRITE | Prot::MMIO | Prot::NOEXEC
    );
    assert_eq!(
        offload.ipa_plan(&src, &dst, map, &mut slots[..7]),
        Err(Invalid::Space.into())
    );
    let huge = Space::new(PageSizes::SZ_2M, 32, false);
    assert_eq!(offload.ipa_plan(&src, &huge, map, &mut slots), Err(MEMORY));
    let mut bad = map;
    bad.aliases.tx = map.aliases.tx.offset(64);
    assert_eq!(offload.ipa_plan(&src, &dst, bad, &mut slots), Err(MEMORY));
    bad = map;
    bad.aliases.ce_doorbell = map.aliases.tx.offset(0x3c);
    assert!(r.peers(bad.aliases, 0).is_ok());
    assert_eq!(offload.ipa_plan(&src, &dst, bad, &mut slots), Err(MEMORY));
    bad = map;
    bad.registers = BusAddr(u64::MAX);
    assert_eq!(offload.ipa_plan(&src, &dst, bad, &mut slots), Err(MEMORY));
    src.maps.insert(r.ce.addr.0, (0x2000_0000, PAGE, Prot::RW));
    assert_eq!(offload.ipa_plan(&src, &dst, map, &mut slots), Err(MEMORY));
}

#[test]
fn two_pages_and_invalid_gsi_apertures() {
    let d = Space::default();
    let native = Doorbells {
        tx: BusAddr(0x1_0000_0ffc),
        rx: BusAddr(0x2_0000_0000),
    };
    let p = DoorbellPlan::new(&d, WINDOW, native).unwrap();
    assert_eq!(
        p.bells(),
        Doorbells {
            tx: WINDOW.addr.offset(4092),
            rx: WINDOW.addr.offset(PAGE)
        }
    );
    assert_eq!(p.mappings().len(), 2);
    assert_eq!(p.mappings()[0].pa, 0x1_0000_0000);
    assert_eq!(p.mappings()[1].pa, native.rx.0);
    for too_small in [
        Segment::new(WINDOW.addr, 8191),
        Segment::new(WINDOW.addr.offset(4), 8192),
        Segment::new(BusAddr(1 << 32), 8192),
    ] {
        assert_eq!(DoorbellPlan::new(&d, too_small, native), Err(MEMORY));
    }
    for tx in [
        native.rx,
        BusAddr(0),
        native.tx.offset(2),
        BusAddr(u64::MAX - 3),
    ] {
        assert_eq!(
            DoorbellPlan::new(&d, WINDOW, Doorbells { tx, ..native }),
            Err(MEMORY)
        );
    }
    assert_eq!(
        DoorbellPlan::new(
            &d,
            Segment::new(BusAddr(0), 8192),
            Doorbells {
                tx: native.rx,
                rx: native.tx
            }
        ),
        Err(MEMORY)
    );
}
