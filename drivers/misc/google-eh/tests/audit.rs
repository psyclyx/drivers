//! Register ordering and surprise removal on every access boundary.
use google_eh::{Config, Controller, Error, Layout, PAGE, Source, regs::EH};
use google_eh_model::{Injection, Model, buffers};
use hw::{DmaBuffer, Segment};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, writeback: bool) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let cfg = Config {
                depth: 4,
                layout: Layout::Split,
                commands: 2,
                ..Config::LINUX
            };
            let mut controller = Controller::new(m, buffers(&s, cfg, writeback), cfg)?;
            controller.start(&s).await?;
            let mut src = s.alloc(PAGE, PAGE as u64);
            src.write_bytes(0, &[17; PAGE]);
            src.sync_for_device(0, PAGE);
            let ticket = controller
                .submit(&s, Segment::new(src.bus_addr(), PAGE as u32))?
                .unwrap();
            controller.wait_ready(&s).await?;
            let mut stream = [0; 256];
            let done = controller.poll(&s)?.unwrap();
            assert_eq!(done.ticket, ticket);
            let len = done.copy(&mut stream)?;
            let dst = s.alloc(PAGE, PAGE as u64);
            dst.sync_for_device(0, PAGE);
            let tag = controller
                .decompress(
                    &s,
                    Source::Bytes(&stream[..len]),
                    Segment::new(dst.bus_addr(), PAGE as u32),
                    None,
                )?
                .unwrap();
            controller.wait_command(&s, tag).await?;
            dst.sync_for_cpu(0, PAGE);
            assert_eq!(dst.read_u32_le(0), 0x1111_1111);
            s.with_device(|d, _| d.inject(Injection::Error(8)));
            controller.on_irq(&s, controller.take_irq()?)?;
            controller.suspend(&s).await?;
            controller.resume(&s).await?;
            controller.stop(&s).await?;

            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for writeback in [false, true] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(&plan, writeback);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, EH).count(), 0);
        assert_eq!(audit::sync(&trace, EH).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal, writeback).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
