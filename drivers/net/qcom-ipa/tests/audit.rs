//! Drive the AP controller, control mailbox and SRAM over removable MMIO
//! with a live GSI engine. The GSI crate independently sweeps that engine.
use hw::{Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::{self as gsi, Slot};
use qcom_ipa::{
    Area, Buffer, Commands, Controller, Data, Error, Result,
    modem::recovery::{Recovery, Restart},
    monitor::{self, Monitor},
    statistics::Plan,
};
use qcom_ipa_model::{
    GSI, MAILBOX, SRAM,
    fixture::{self as f, DOWN},
};

fn run(plan: &Removal) -> (f::System, Result<()>) {
    let pipes = f::pipes();
    let mut partitions = f::PARTITIONS;
    for p in &mut partitions {
        if p.area != Area::End {
            p.guards = 0;
        }
    }
    let mut config = f::config(&pipes);
    config.layout.partitions = &partitions;
    let s = f::system(&pipes);
    let map = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(100), async {
            let mut c = Controller::new(&map, Window::new(&map, SRAM), config)?;
            c.configure(&s)?;
            c.wait_uc(&s).await?;
            let mut monitor = Monitor::new(
                Window::new(&map, MAILBOX),
                s.alloc(monitor::BYTES * monitor::SLOTS, 64),
                s.alloc(monitor::SCRATCH, 64),
            )?;
            monitor.setup(&mut c, &s).await?;
            s.with_device(|m, cx| assert!(m.monitor(cx, 4, 1, 2, 1234)));
            c.service(&s)?;
            assert!(monitor.poll(&s)?.is_some());
            let mut g = gsi::Controller::new(Window::new(s.mmio(), GSI), gsi::Config::LINUX);
            g.handoff(&s).await.unwrap();
            c.handoff(&s, &g)?;
            let mut slots = [Slot::new(); 16];
            let mut queue = f::group(&s, s.mmio(), 2, [f::ring(&s, pipes[0], &mut slots)]);
            g.setup(&s, &mut queue).await.unwrap();
            g.start(&s, &mut queue).await.unwrap();
            let mut cmd = Commands::new(queue, f::buffers(&s))?;
            c.initialize(&s, &mut cmd).await?;
            let mut slots = [Slot::new(); 8];
            let mut queue = f::group(&s, s.mmio(), 3, [f::ring(&s, pipes[1], &mut slots)]);
            g.setup(&s, &mut queue).await.unwrap();
            g.start(&s, &mut queue).await.unwrap();
            let mut pool = [Buffer::new(s.alloc(128, 64))];
            let mut lan = Data::new(queue, [pipes[1]], &mut pool)?;
            lan.post(&s, 0, 0)?;
            c.start(&s, lan.queue())?;
            c.interrupts(1 << DOWN, 1 << DOWN)?;
            c.drop_after(DOWN, Some(500))?;
            let drops = Plan::Drops(1 << DOWN);
            c.statistics(&s, &mut cmd, drops, &mut []).await?;
            c.sample(&s, &mut cmd, drops, true).await?;
            cmd.decode(drops, DOWN, None)?;
            c.drain(&s, &mut cmd, &mut lan, 73, |_| {}).await?;
            c.notifications();
            c.interrupts(1 << f::LAN, 0)?;
            {
                let mut groups = [lan.queue_mut().group(), cmd.queue_mut().group()];
                assert_eq!(c.suspend(&s, &mut g, &mut groups).await?, None);
                assert_eq!(c.pending_wake()?, None);
                s.with_device(|m, cx| assert!(!m.raw(cx, f::LAN, b"wake")));
                assert!(c.pending_wake()?.is_some());
                c.resume(&s, &mut g, &mut groups).await?;
            }
            c.service(&s)?;
            c.notifications();
            let plan = Restart {
                managed: 1 << f::UP,
                close: 1 << f::DOWN,
                ..Restart::new(f::EE, 94)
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
fn ap_dma_order_and_surprise_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, f::MAP).next(), None);
    assert_eq!(audit::sync(&trace, f::MAP).next(), None);
    println!("IPA sweep over {} MMIO accesses", plan.accesses());
    assert!(plan.accesses() >= 160);
    for count in 0..=plan.accesses() {
        let lost = Removal::after(count);
        match run(&lost).1 {
            Ok(()) => assert_eq!(lost.lost_reads(), 0, "after {count}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {count}"),
        }
    }
}
