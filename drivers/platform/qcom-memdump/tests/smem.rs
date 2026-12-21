//! Publication through a live SMEM item located via TCSR.
use hw::{BusAddr, DmaBuffer, Kind, Segment, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_memdump::mini::{
    Config, Controller, Encryption, Entry, Name,
    wire::{self, ITEM, TOC},
};
use qcom_memdump::rtb::{Event, Sample, Trace};
use qcom_memdump_model::rtb::{self, Counter};
use qcom_smem::{Config as SmemConfig, Controller as Smem, Target, regs::TCSR};
use qcom_smem_model::{Model, firmware};
use sim::{DMA_BASE, Sim};
const IDENTITY: Config<'static> = Config {
    slots: 8,
    encryption: Encryption::Required,
    table_virtual: 0x0010_0000,
    banner_virtual: 0x0011_0000,
    banner_physical: BusAddr(0x0012_0000),
    banner: "example host",
};
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let outcome = s
        .run_within(ms(5000), async {
            let mut shared =
                Smem::new(m, s.alloc(16_384, 4096), SmemConfig::APPS).map_err(|e| e.kind())?;
            let offset = s.with_bus(|bus| {
                let mem = bus.region_mut(DMA_BASE);
                let parts = firmware::partitioned(mem, &[2], 650);
                let mut img = [0; TOC];
                img[0] = 1;
                img[4] = 1;
                img[48..].fill(0x39);
                firmware::uncached(mem, parts[0], ITEM, &img, 0)
            });
            shared.start(&s).await.map_err(|e| e.kind())?;
            let item = shared
                .get(&s, Target::Global, ITEM)
                .await
                .map_err(|e| e.kind())?
                .unwrap();
            assert_eq!(item.offset(), offset);
            let toc = shared.view(item).map_err(|e| e.kind())?;
            let layout = IDENTITY.layout().unwrap();
            let metadata = s.alloc(layout.bytes, 64);
            let base = metadata.bus_addr();
            let mut publisher = Controller::new(toc, metadata, IDENTITY).map_err(|e| e.0.kind())?;
            let p = s.alloc(4096, 4096);
            let record = Entry {
                name: Name::new("test").unwrap(),
                virtual_addr: 0x2000,
                payload: Segment::new(p.bus_addr(), 4096),
            };
            let mut trace = s.alloc(4096, 4096);
            let phys = trace.bus_addr();
            let mut ring = Trace::<_, 8>::new(&s, &mut trace).map_err(|e| e.kind())?;
            let desc = ring.entry(0x10_000).map_err(|e| e.kind())?;
            publisher
                .publish(&s, &[record, desc])
                .map_err(|e| e.kind())?;
            let mut clock = Counter {
                time: 0x1234_90ab_cdef,
                ticks: 400,
            };
            let event = Sample {
                event: Event::Log,
                caller: 11,
                no_pc: false,
                data: 42,
            };
            assert_eq!(ring.log(&s, &mut clock, 3, event).unwrap(), Some(11));
            ring.freeze(&s);
            s.with_bus(|bus| {
                let buf = bus.region(DMA_BASE);
                let start = offset + wire::BASE;
                assert_eq!(&buf[start..start + 8], &base.0.to_le_bytes());
                let data = bus.region(base);
                assert_eq!(&data[..12], b"KELF_HEADER\0");
                assert_eq!(&data[wire::REGION..wire::REGION + 5], b"test\0");
                let region = &data[2 * wire::REGION..3 * wire::REGION];
                assert_eq!(&region[..9], b"KRTB_BUF\0");
                assert_eq!(&region[24..32], &phys.0.to_le_bytes());
                assert_eq!(&region[32..40], &4096u64.to_le_bytes());
                let log = bus.region(phys);
                let anchor = rtb::read(log, 3).unwrap();
                assert_eq!(
                    (anchor.kind, anchor.caller, anchor.data),
                    (0x86, 0x90ab_cdef, 0x1234)
                );
                let msg = rtb::read(log, 11).unwrap();
                assert_eq!(
                    (msg.kind, msg.caller, msg.data, msg.cycles),
                    (3, 11, 42, 401)
                );
                assert_eq!(&data[layout.elf..layout.elf + 4], b"\x7fELF");
            });
            publisher.publish(&s, &[]).map_err(|e| e.kind())?;
            publisher.stop(&s).map_err(|e| e.kind())?;
            assert!(publisher.into_buffers().is_ok());
            s.with_bus(|bus| {
                let data = &bus.region(DMA_BASE)[offset..offset + TOC];
                assert_eq!(data[wire::INIT], 0);
                assert_eq!(
                    &data[wire::ENABLE..wire::ENABLE + 4],
                    &wire::DISABLED.to_le_bytes()
                );
                assert_eq!(&data[48..], &[0x39; TOC - 48]);
            });
            shared.stop(&s);
            Ok(())
        })
        .expect("stalled SMEM");
    (s, outcome)
}
#[test]
fn global_directory() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, TCSR).count(), 0);
    assert_eq!(audit::sync(&trace, TCSR).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} SMEM accesses", plan.accesses());
    for n in 0..=plan.accesses() {
        let plan = Removal::after(n);
        match run(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0),
            Err(e) => assert_eq!(e, Kind::Gone, "n={n}"),
        }
    }
}
