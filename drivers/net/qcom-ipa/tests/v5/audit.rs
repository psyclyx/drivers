//! Surprise removal at every access of a 5.5 session.
use super::*;
use hw::time::ms;
use probe::{Faulty, Removal};
use qcom_gsi as gsi;
use qcom_ipa::{
    Commands, Result,
    modem::recovery::{Recovery, Restart},
};

fn run(plan: &Removal) -> (System, Result<()>) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let map = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(200), async {
            let sram = Window::new(&map, SRAM);
            // Without guards every loss shows as a missing register.
            let mut partitions = soc::PARTITIONS;
            for p in &mut partitions {
                p.guards = 0;
            }
            let mut config = f::config(&pipes);
            config.layout.partitions = &partitions;
            let mut c = Controller::versioned(&map, sram, config, Version::V5_5)?;
            c.configure(&s)?;
            c.wait_uc(&s).await?;
            let mut g = gsi::Controller::versioned(
                Window::new(s.mmio(), GSI),
                gsi::Config::LINUX,
                gsi::Version::V5,
            );
            g.handoff(&s).await.unwrap();
            c.handoff(&s, &g)?;
            let mut slots = [Slot::new(); 16];
            let mut queue = f::group(&s, s.mmio(), 2, [f::ring(&s, COMMAND, &mut slots)]);
            g.setup(&s, &mut queue).await.unwrap();
            g.start(&s, &mut queue).await.unwrap();
            let mut cmd = Commands::new(queue, f::buffers(&s))?;
            c.initialize(&s, &mut cmd).await?;
            let mut slots = [Slot::new(); 8];
            let mut queue = f::group(&s, s.mmio(), 3, [f::ring(&s, LAN, &mut slots)]);
            g.setup(&s, &mut queue).await.unwrap();
            g.start(&s, &mut queue).await.unwrap();
            let mut buffers = pool::<1>(&s, 128);
            let pipe = c.config().pipe(LAN.id)?;
            let mut lan = Data::new(queue, [pipe], &mut buffers)?;
            lan.post(&s, 0, 0)?;
            c.start(&s, lan.queue())?;
            c.interrupts_wide(high(LAN.id), high(URGENT_DOWN.id))?;
            c.drop_after(URGENT_DOWN.id, Some(500))?;
            c.service(&s)?;
            {
                let mut groups = [lan.queue_mut().group(), cmd.queue_mut().group()];
                assert_eq!(c.suspend(&s, &mut g, &mut groups).await?, None);
                s.with_device(|m, cx| assert!(!m.raw(cx, LAN.id, b"wake")));
                assert!(c.pending_wake()?.is_some());
                c.resume(&s, &mut g, &mut groups).await?;
            }
            c.service(&s)?;
            c.notifications();
            s.with_device(|m, _| m.aggregate(high(URGENT_DOWN.id)));
            let plan = Restart {
                managed: 1 << WAN_UP.id,
                close_high: 0b10,
                ..Restart::new(soc::MODEM, 94)
            };
            Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, plan)?
                .finish(&s, |_| {})
                .await?;
            c.rearm_modem(plan.ee, 0)?;
            c.restore_status(plan.managed)?;
            c.quiesce(&s).await?;
            g.release(&s, lan.queue_mut()).await.unwrap();
            lan.cancelled()?;
            g.release(&s, cmd.queue_mut()).await.unwrap();
            g.shutdown(&s).unwrap();
            c.shutdown(&s)
        })
        .expect("bounded AP teardown");
    (s, result)
}
#[test]
fn dma_order_and_removal_at_every_access() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(probe::audit::fences(&trace, fixture::MAP5).next(), None);
    assert_eq!(probe::audit::sync(&trace, fixture::MAP5).next(), None);
    println!("IPA 5.5 sweep over {} MMIO accesses", plan.accesses());
    assert!(plan.accesses() >= 300);
    for count in 0..=plan.accesses() {
        let lost = Removal::after(count);
        match run(&lost).1 {
            Ok(()) => assert_eq!(lost.lost_reads(), 0, "after {count}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {count}"),
        }
    }
}
