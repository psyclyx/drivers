//! Published DMA and DBGC monitor accesses on the same retained memory.
mod common;
use arm_pmu::{Config as Core, Controller as Pmu, Id, regs::INST_RETIRED};
use arm_pmu_model::{Level, Model as PmuModel, ModelConfig, Port};
use common::{CONFIG, world};
use exynos_dbgc::{
    Controller as Service, Error,
    ehld::{
        Config as Policy, Monitor,
        snapshot::{self, HEADER},
    },
    plugins::ELD,
};
use exynos_dbgc_model::{CONFIG as MAILBOX, Firmware};
use exynos_snapshot::{Config, Controller, Event, Exit, Item, Mode, Region, kinfo, wire};
use exynos_snapshot_model::{Injection, Model};
use hw::{BusAddr, NopHal, dma::HostDma, testing::assert_send, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
#[test]
fn publication() {
    let (s, mut memory) = world();
    let mut c = Controller::new(&mut memory, CONFIG).unwrap();
    assert!(c.previous(&s).unwrap().is_none());
    c.start(&s).unwrap();
    c.interconnect(&s, "transaction error").unwrap();
    c.record(
        &s,
        1,
        260,
        Event::Thermal {
            sensor: 1,
            temperature: 65,
            cooler: 4,
            level: 2,
        },
    )
    .unwrap();
    c.context(&s, 1, &[1; 512], &[3; 512]).unwrap();
    c.watchdog(&s, 99).unwrap();
    c.finish(
        &s,
        Exit::Panic {
            online: 3,
            message: "panic",
        },
    )
    .unwrap();
    let next = Controller::new(c.into_buffers().ok().unwrap(), CONFIG).unwrap();
    assert_eq!(next.previous(&s).unwrap().unwrap().saved, 2);
    let mut page = s.alloc(4096, 4096);
    let mut generic = [0; kinfo::GENERIC];
    generic[17] = 8;
    let metadata = kinfo::Info {
        release: "os",
        names_len: 1024,
        suspend: 0,
        va_bits: 48,
        page_offset: 0,
        page_end: 0,
        phys_offset: 0,
        image_offset: 0,
        frequencies: &["DSU"],
    };
    kinfo::publish(&s, &mut page, &generic, &metadata).unwrap();
    kinfo::update(&s, &mut page, &metadata).unwrap();
    assert_eq!(audit::fences(&s.records(), HEADER).count(), 0);
    assert_eq!(audit::sync(&s.records(), HEADER).collect::<Vec<_>>(), []);
}

fn run(plan: &Removal) -> Result<(), Error> {
    let header = Sim::new(Model::default(), DMA_BASE);
    let mut regions = [Region {
        item: Item::Header,
        virt: 0x1600_0000,
        memory: header.alloc(wire::HEADER, 4096),
    }];
    let mut dss = Controller::new(
        &mut regions,
        Config {
            cpus: 1,
            mode: Mode::Full,
            events: None,
        },
    )
    .unwrap();
    dss.start(&header).unwrap();
    let words = Faulty::new(header.mmio(), plan);
    let pmu = Sim::new(PmuModel::new(ModelConfig::default()), DMA_BASE);
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut p = Pmu::new(Port(pmu.mmio()), Core::CORE);
    p.start(&pmu).unwrap();
    let result = s
        .run_within(ms(1000), async {
            let mut c = Service::new(s.mmio(), MAILBOX)?;
            c.start(&s).await?;
            let channel = c.open(&s, ELD).await?;
            let mut m = Monitor::<_, Id, 1>::new(
                &words,
                channel,
                Policy {
                    possible: 1,
                    interval_ms: 50,
                    warnings: 2,
                },
            )?;
            m.online(&mut c, &s, 0, &mut p).await?;
            m.start(&mut c, &s).await?;
            let mut tick = m.sampler(0)?;
            pmu.with_device(|d, _| d.emit(INST_RETIRED, 37, Level::User));
            tick.tick(&p)?;
            tick.idle()?;
            tick.inactive()?;
            tick.wake(1000)?;
            header.with_device(|d, cx| d.inject(cx, Injection::Report(0, 3)));
            let irq = m.irq_handle(0)?;
            assert_eq!(irq.take_irq()?.unwrap().raw, 3);
            // This read observes removal even if the preceding acknowledgement was lost.
            assert!(irq.take_irq()?.is_none());
            dss.context(&header, 0, &[], &[5; 64]).unwrap();
            dss.finish(
                &header,
                Exit::Panic {
                    message: "fault",
                    online: 1,
                },
            )
            .unwrap();
            header.with_device(|d, cx| {
                assert_eq!(d.boot(cx).unwrap().reason, wire::SAVED);
                assert_eq!(
                    cx.read_u32_le(DMA_BASE.offset(wire::EHLD as u64)),
                    3 | snapshot::HANDLED
                );
                assert_eq!(cx.read_u32_le(DMA_BASE.offset(wire::PMU as u64)), 1000);
            });
            m.stop(&mut c, &s).await?;
            m.offline(&mut c, &s, 0, &mut p).await?;
            c.close(&s, channel).await?;
            c.stop(&s).await?;
            Ok(())
        })
        .expect("monitor stalled");
    assert_eq!(audit::fences(&header.records(), HEADER).count(), 0);
    assert_eq!(audit::sync(&header.records(), HEADER).count(), 0);
    result
}
#[test]
fn shared_monitor_removal() {
    let plan = Removal::after(u64::MAX);
    run(&plan).unwrap();
    println!("{} shared header operations", plan.accesses());
    for at in 0..=plan.accesses() {
        let plan = Removal::after(at);
        match run(&plan) {
            Ok(()) => assert_eq!(plan.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone, "at {at}"),
        }
    }
}
#[test]
fn send() {
    let mut memory = [Region {
        item: Item::Header,
        virt: 0x8000_0000,
        memory: HostDma::new(vec![0; wire::HEADER], BusAddr(0x1000)),
    }];
    let mut c = Controller::new(
        &mut memory,
        Config {
            cpus: 1,
            events: None,
            mode: Mode::Full,
        },
    )
    .unwrap();
    assert_send(&c);
    println!("borrowed controller {} bytes", core::mem::size_of_val(&c));
    c.start(&NopHal).unwrap();
    assert_send(&c);
}
