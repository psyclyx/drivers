//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;

use common::{IPC, fast, layout};
use google_aoc::{Controller, Error, Image, regs::REQUEST};
use google_aoc::{
    heap::{PAGE, Sizes},
    mapped::Storage,
};
use google_aoc_model::{Manager, Model, image, mailbox};
use ipc::{Cyclic, Packet, cyclic::Flow};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, s.alloc(4 * 4096, 4096), fast())?;
            let heaps = c.reserve_heaps(
                0x4000_0000,
                Sizes {
                    sensor: PAGE,
                    playback: PAGE,
                    capture: PAGE,
                },
            )?;
            let raw = image(IPC as u32);
            let table = layout();
            let mut p = Manager::loaded(&s, DMA_BASE, IPC, &table);
            c.stage(&s, &Image::parse(&raw)?).await?;
            c.start(&s, &mut p, &heaps.parameters()).await?;
            let mut mapped = c.mapped(&s, 1, Flow::Output, Storage::Heap)?;
            let seen = mapped.snapshot()?;
            mapped.write_output(seen, 0, b"hello")?;
            mapped.publish(seen, 5)?;
            let irq = mailbox();
            let mb = gs_mailbox::Mailbox::new(irq.mmio(), gs_mailbox::Config::AOC).unwrap();
            assert!(c.open(0, &mb, 2, &s)?.try_send(b"request")?);
            c.stop(&s, &mut p).await?;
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
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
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

fn control(plan: &Removal) -> (Sim<gs_mailbox_model::Model>, Result<(), Error>) {
    use aoc_command::control::Transition;
    use google_aoc::control::{Client, Completion, Config, Phase, Slot};
    use google_aoc_model::{Layout, control::Model as Peer, duplex};
    let s = mailbox();
    let result = s
        .run_within(hw::time::ms(500), async {
            let mb = gs_mailbox::Mailbox::new(Faulty::new(s.mmio(), plan), gs_mailbox::Config::AOC)
                .unwrap();
            let mut c = Controller::new(hw::testing::ZeroMmio, s.alloc(16 * 4096, 4096), fast())?;
            c.reserve_heaps(
                0x2000_0000,
                Sizes {
                    sensor: 4 * PAGE,
                    playback: 4 * PAGE,
                    capture: 4 * PAGE,
                },
            )?;
            let table = Layout::new(&[duplex("control", google_aoc::Kind::Queue, 40, 1)]);
            s.with_bus(|b| table.publish(&mut b.region_mut(DMA_BASE)[IPC..]));
            c.handoff(&s, IPC)?;
            let mut slots = [Slot::EMPTY];
            let mut client = Client::new(&mut c, &mut slots, Config::LINUX)?;
            let mut port = c.open(0, &mb, 5, &s)?;
            let mut peer = Peer::default();
            let mut tick = || {
                s.with_bus(|b| {
                    assert!(peer.tick(&mut b.region_mut(DMA_BASE)[IPC..], &table.services[0]));
                });
            };
            client.begin_sensor(PAGE)?;
            let exercise = async {
                assert_eq!(client.step(&mut port)?, None);
                tick();
                let Completion::Mapped(a) = client.finish(&mut port).await? else {
                    panic!()
                };
                client.begin_unmap(a)?;
                assert_eq!(client.step(&mut port)?, None);
                tick();
                assert_eq!(client.finish(&mut port).await?, Completion::Released(a));
                for t in [Transition::Sleep, Transition::Wake] {
                    client.begin_transition(t)?;
                    assert_eq!(client.finish(&mut port).await?, Completion::Sent);
                    tick();
                }
                Ok(())
            };
            let result = exercise.await;
            if result.is_err() {
                assert_eq!(client.phase(), Phase::Uncertain);
                assert!(client.cancel_unsent().is_err());
            }
            result
        })
        .expect("control stalled");
    (s, result)
}
#[test]
fn control_dma_order_and_mailbox_removal() {
    use gs_mailbox::regs::MBOX;
    let plan = Removal::after(u64::MAX);
    let (s, r) = control(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
    assert!(plan.accesses() > 10);
    println!("control {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match control(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

struct Reset {
    req: Sim<Model>,
    pcu: Sim<google_aoc_model::pcu::Model>,
    service: Sim<gs_acpm_model::Firmware>,
}
impl Reset {
    fn run(plan: &Removal) -> (Self, Result<(), Error>) {
        use google_aoc::recovery::Config;
        use hw::{Bound, time::ms};
        let req = Sim::new(Model::default(), DMA_BASE);
        let pcu = Sim::new(google_aoc_model::pcu::Model::default(), DMA_BASE);
        let service = Sim::new(gs_acpm_model::Firmware::default(), DMA_BASE);
        let result = pcu
            .run_within(ms(1000), async {
                let mut ctl =
                    Controller::new(Faulty::new(req.mmio(), plan), req.alloc(4096, 4096), fast())?;
                let table = layout();
                common::update(&req, |b| table.publish(b));
                ctl.handoff(&req, IPC)?;
                let mut manager = Manager::loaded(&req, DMA_BASE, IPC, &table);
                manager.state = 2;
                ctl.watchdog(&req);
                let cfg = Config {
                    ticks: 4100,
                    sensors: 2,
                    reset: Bound::new(ms(4), ms(1)),
                    ..Config::LINUX
                };
                ctl.begin_restart(&req, &mut manager, cfg).await?;
                let mmio = Faulty::new(service.mmio(), plan);
                let lost = |e: gs_acpm::Error| {
                    if e.kind() == hw::Kind::Gone {
                        Error::Gone
                    } else {
                        Error::Device(google_aoc::Fault::Bus(e.kind()))
                    }
                };
                let mut router = gs_acpm_model::bind(&mmio, gs_acpm_model::CONFIG).map_err(lost)?;
                router.start(&service).map_err(lost)?;
                let mut port = router.channel::<4, _>(3, &service).map_err(lost)?;
                let take = || {
                    if pcu.with_device(|m, _| m.take()) {
                        service.with_device(|m, _| assert!(m.post(3, &[0; 4])));
                    }
                    port.take().map(|v| v.is_some()).map_err(|e| e.kind())
                };
                ctl.restart(&pcu, &Faulty::new(pcu.mmio(), plan), take, async |_, _| {
                    Ok(true)
                })
                .await?;
                ctl.stop(&req, &mut manager).await?;
                Ok(())
            })
            .expect("PCU reset hung");
        (Self { req, pcu, service }, result)
    }
}
#[test]
fn pcu_reset_removal() {
    use google_aoc::regs::PCU;
    let plan = Removal::after(u64::MAX);
    let (world, result) = Reset::run(&plan);
    result.unwrap();
    for (records, map) in [
        (world.req.records(), REQUEST),
        (world.pcu.records(), PCU),
        (world.service.records(), gs_acpm::regs::MBOX),
    ] {
        assert_eq!(audit::fences(&records, map).count(), 0);
        assert_eq!(audit::sync(&records, map).count(), 0);
    }
    assert!(plan.accesses() > 10);
    println!("PCU {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match Reset::run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
