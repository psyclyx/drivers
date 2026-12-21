//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use psci::{Affinity, Config, Controller, Entry, Error, Hardware, Mode, PowerState};
use psci_model::{BOOT, CONDUIT, Conduit, Model, PEER};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut monitor = Conduit::new(&s, m);
            let mut c = Controller::new(Config::LINUX);
            let caps = c.start(&s, &mut monitor)?;
            assert!(caps.statistics());
            let pc = Entry::new(0x1000_0000_0000, 0xaaaa_bbbb_cccc_dddd).unwrap();
            c.set_mode(&mut monitor, Mode::Os)?;
            c.cpu_on(&mut monitor, PEER, pc)?;
            assert_eq!(c.affinity(&mut monitor, PEER, 0)?, Affinity::Pending);
            c.wait_for(&s, &mut monitor, PEER, Affinity::On).await?;
            assert_eq!(c.hardware(&mut monitor, PEER, 0)?, Hardware::On);
            let state = PowerState::decode(caps.format, 0x4000_0156).unwrap();
            c.cpu_suspend(&mut monitor, state, Some(pc))?;
            assert_eq!(c.count(&mut monitor, BOOT, 0x4000_0156)?, 1);
            assert_eq!(c.residency_us(&mut monitor, BOOT, 0x4000_0156)?, 10);
            c.stop(&s, &mut monitor)?;
            s.with_device(|d, _| {
                assert!(d.valid);
                assert_eq!(d.mode, Mode::Platform);
                assert_eq!(d.started, Some((PEER, pc)));
            });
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
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&trace, CONDUIT).count(), 0);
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
