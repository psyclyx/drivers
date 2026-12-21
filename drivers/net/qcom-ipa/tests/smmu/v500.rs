//! SMEM filter table through a real SMMUv2 page table and TLB.
use super::*;
use hw::{Barrier, Fence, Mmio, error::BusError};
use probe::{Faulty, Removal, audit};
use qcom_smem::regs::TCSR;
use sim::{Ctx, Device, Width as AccessWidth};
use smmu_v2::{
    Config as Hardware, Controller, Domain as Tables, Policy, Query, Resume, Stream, regs::GR0,
};
use smmu_v2_model::{BYTES, FIRST, Model as V500};
#[derive(Default)]
struct Platform {
    lock: Model,
    smmu: V500,
}
impl Device for Platform {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: AccessWidth) -> u64 {
        if o < BYTES {
            self.smmu.mmio_read(cx, o, w)
        } else {
            self.lock.mmio_read(cx, o - BYTES, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: AccessWidth, v: u64) {
        if o < BYTES {
            self.smmu.mmio_write(cx, o, w, v);
        } else {
            self.lock.mmio_write(cx, o - BYTES, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.smmu.irq_asserted()
    }
}
const MAP: hw::RegMap = &{
    let mut regs = [GR0[0]; GR0.len() + 1];
    let mut i = 0;
    while i < GR0.len() {
        regs[i] = GR0[i];
        i += 1;
    }
    regs[i] = TCSR[0];
    regs[i].offset += BYTES;
    regs
};
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn exercise(removal: &Removal) -> (Sim<Platform>, Result<(), Kind>) {
    let h = Sim::new(Platform::default(), DMA_BASE);
    let regs = Faulty::new(h.mmio(), removal);
    let result = h
        .run_within(ms(500), async {
            let mut s = Smem::new(regs.window(BYTES), h.alloc(65536, 4096), Config::APPS).unwrap();
            h.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[4], 520));
            s.start(&h).await.map_err(kind)?;
            let filters = Filters::ensure(&h, &mut s, Target::Private(4), FILTER_BYTES)
                .await
                .map_err(kind)?;
            let mut controller = Controller::new(regs.window(0), Hardware::v500(BYTES));
            controller.start(&h).await.map_err(kind)?;
            let mut d =
                Tables::<_, 4>::new(h.alloc(4096, 4096), controller.domain(1).map_err(kind)?)
                    .unwrap();
            for _ in 0..3 {
                assert!(d.give(h.alloc(4096, 4096)).is_ok());
            }
            let stream = Stream { id: FIRST, mask: 7 };
            controller
                .attach(&h, stream, &d, Policy::DEFAULT)
                .await
                .map_err(kind)?;
            let bank = bank(&d, Context::Ap);
            let extras = bank.additional(0x1002_0010, 0x1003_0010, 4).unwrap();
            let table = bank.filters(DMA_BASE.0, filters).unwrap();
            let plan = [extras, table];
            let mut lease = bank.lease(&d, &plan).unwrap();
            lease
                .activate(&h, &mut d, &mut controller)
                .await
                .map_err(|e| e.bus_kind())?;
            let query = Query {
                sid: FIRST + 1,
                iova: table.segment().addr.0 + 4092,
                access: Access::Read,
                privileged: false,
                instruction: false,
            };
            let mut payload = s.view(filters.item()).unwrap();
            payload.write_bytes(4092, b"activate");
            payload.sync_for_device(4092, 8);
            h.fence(Fence::DmaWrite);
            let mut bytes = [0; 8];
            h.with_device(|m, cx| {
                assert_eq!(
                    m.smmu.translate(
                        cx,
                        Query {
                            iova: extras.segment().addr.0,
                            ..query
                        }
                    ),
                    Ok(0x1003_0010)
                );
                m.smmu.dma(cx, query, &mut bytes).unwrap();
                assert_eq!(&bytes, b"activate");
                bytes.copy_from_slice(b"consumed");
                m.smmu
                    .dma(
                        cx,
                        Query {
                            access: Access::Write,
                            ..query
                        },
                        &mut bytes,
                    )
                    .unwrap();
            });
            h.fence(Fence::DmaRead);
            payload.sync_for_cpu(4092, 8);
            let mut got = [0; 8];
            payload.read_bytes(4092, &mut got);
            assert_eq!(got, bytes);
            lease
                .release(&h, &mut d, &mut controller)
                .await
                .map_err(|e| e.bus_kind())?;
            assert!(h.with_device(|m, cx| m.smmu.translate(cx, query)).is_err());
            let event = controller
                .irq_handle()
                .map_err(kind)?
                .take_irq(1)
                .map_err(kind)?
                .unwrap();
            controller
                .on_irq(&h, event, Resume::Terminate)
                .map_err(kind)?;
            controller.detach(&h, stream).await.map_err(kind)?;
            controller.stop(&h).await.map_err(kind)?;
            s.stop(&h);
            Ok(())
        })
        .expect("SMEM lock or TLB retirement hung");
    (h, result)
}
#[test]
fn filter_record_alias_release_and_every_access() {
    let baseline = Removal::after(u64::MAX);
    let (h, result) = exercise(&baseline);
    result.unwrap();
    let records = h.records();
    assert_eq!(audit::fences(&records, MAP).next(), None);
    assert_eq!(audit::sync(&records, MAP).next(), None);
    println!("SMEM + SMMU {} accesses", baseline.accesses());
    assert!(baseline.accesses() > 80);
    for i in 0..=baseline.accesses() {
        let removal = Removal::after(i);
        match exercise(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "access {i}"),
            Err(kind) => assert_eq!(kind, Kind::Gone, "access {i}"),
        }
    }
}
