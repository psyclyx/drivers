//! Register ordering and surprise removal on every access boundary.
use dma::gpi::{Clock, Operation, Protocol, Request, Spi, Transfer, Tx};
use hw::{DmaBuffer, Segment};
use probe::{Faulty, Removal, audit};
use qcom_gpi::{Buffers, Config, Controller, Error, regs::GPII};
use qcom_gpi_model::Model;
use sim::{DMA_BASE, Sim};
const SPI: Spi = Spi {
    select: 1,
    bits: 8,
    cpol: true,
    cpha: false,
    loopback: false,
    active_high: false,
    fragment: false,
    delay: 0,
    setup: 3,
    gap: 4,
};
const CLK: Clock = Clock {
    index: 1,
    divider: 12,
};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let buffers = Buffers {
                tx: s.alloc(64, 64),
                rx: s.alloc(64, 64),
                events: s.alloc(64, 64),
            };
            s.with_device(|model, _| {
                model.spi = spi_model::TargetBus::default().with(1, spi_model::Loopback);
            });
            let mut controller = Controller::new(&m, buffers, Config::new(3, Protocol::Spi))?;
            controller.start(&s).await?;
            let mut src = s.alloc(16, 16);
            let dest = s.alloc(16, 16);
            src.write_u32_le(0, 0xabcd_0123);
            src.sync_for_device(0, 4);
            let req = Request::Transfer(Transfer {
                clock: CLK,
                operation: Operation::Spi(SPI),
                tx: Some(Tx::Buffer(Segment::new(src.bus_addr(), 4))),
                rx: Some(Segment::new(dest.bus_addr(), 4)),
            });
            controller.submit(&s, req)?;
            let irq = controller.irq_handle()?.take_irq()?;
            controller.on_irq(irq)?;
            for _ in 0..2 {
                controller.poll(&s)?;
            }
            assert!(!controller.queues().pending());
            dest.sync_for_cpu(0, 4);
            assert_eq!(dest.read_u32_le(0), 0xabcd_0123);
            controller.pause(&s).await?;
            controller.resume(&s).await?;
            controller.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GPII).count(), 0);
    assert_eq!(audit::sync(&trace, GPII).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
