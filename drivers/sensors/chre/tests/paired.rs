//! MessageContainer exchange over a pair of independent AoC queues.
mod common;
use aoc_channel_model::fixture::kind;
use chre::{Code, Message, Notice, Step, wire::Envelope};
use chre_model::Model as Hub;
use common::{CLIENT, Memory, reject};
use google_aoc::{Config as Boot, Controller as Aoc, Kind as ServiceKind, Route, regs::REQUEST};
use google_aoc_model::{Layout, Model, duplex, mailbox};
use gs_mailbox::{Config, Mailbox};
use hw::{Kind, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut input = duplex("chre_data_rx", ServiceKind::Queue, 1028, 1);
    let mut output = duplex("chre_data_tx", ServiceKind::Queue, 1028, 1);
    input.down = (0, 0);
    output.up = (0, 0);
    let table = Layout::new(&[input, output]);
    let mut hub = Hub::default();
    let mut memory = Memory::new();
    let mut ctrl = memory.attach();
    let result = s
        .run_within(ms(100), async {
            let mut aoc = Aoc::new(s.mmio(), s.alloc(4096, 4096), Boot::LINUX).map_err(kind)?;
            s.with_bus(|b| {
                let bytes = b.region_mut(DMA_BASE);
                table.publish(bytes);
                bytes[132..140].copy_from_slice(&20u64.to_le_bytes());
            });
            aoc.handoff(&s, 0).map_err(kind)?;
            let irqs = mailbox();
            let mb = Mailbox::new(Faulty::new(irqs.mmio(), plan), Config::AOC).map_err(kind)?;
            let rx = Route::new(aoc.find(b"chre_data_rx").map_err(kind)?.index, &mb, 4);
            let tx = Route::new(aoc.find(b"chre_data_tx").map_err(kind)?.index, &mb, 1);
            let host_message = || {
                s.with_bus(|bus| table.services[1].down.recv(bus.region_mut(DMA_BASE)))
                    .unwrap()
            };
            let post = |hub: &mut Hub| {
                let mut buf = [0; 1020];
                let n = hub.try_recv(&mut buf).unwrap().unwrap();
                s.with_bus(|bus| {
                    assert!(
                        table.services[0]
                            .up
                            .send(bus.region_mut(DMA_BASE), &buf[..n])
                    );
                });
            };
            ctrl.start(&s).map_err(kind)?;
            hub.inject(CLIENT, Message::QueryTime)?;
            post(&mut hub);
            let mut want_time = false;
            let step = ctrl
                .advance(
                    &mut aoc.pair(rx, tx, &s).map_err(kind)?,
                    &s,
                    &mut |notice| {
                        assert!(matches!(
                            notice,
                            Notice::Incoming(Envelope {
                                client: CLIENT,
                                message: Message::QueryTime
                            })
                        ));
                        want_time = true;
                        Code::OK
                    },
                )
                .map_err(kind)?;
            assert_eq!(step, Step::Received);
            assert!(want_time);
            let sample = aoc
                .correlate(&s, 4, || (80_000_020, 900_000_000))
                .map_err(kind)?;
            let offset = sample.host_offset(20_000_000).unwrap();
            let mut link = aoc.pair(rx, tx, &s).map_err(kind)?;
            ctrl.notify(&mut link, &s, Message::Time(offset))
                .await
                .map_err(kind)?;
            assert!(hub.try_send(&host_message())?);
            assert_eq!(hub.clock, Some(-100_000_000));
            ctrl.begin(&s, Message::QueryHub).map_err(kind)?;
            assert_eq!(
                ctrl.advance(&mut link, &s, &mut reject).map_err(kind)?,
                Step::Sent
            );
            assert!(hub.try_send(&host_message())?);
            post(&mut hub);
            let info = ctrl
                .finish(&mut link, &s, &mut reject)
                .await
                .map_err(kind)?;
            assert!(matches!(info,Message::Hub(data) if data.reliable));
            ctrl.stop(&s).map_err(kind)
        })
        .expect("paired AoC services hung");
    (s, result)
}
#[test]
fn clock_sync_and_directory() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() >= 4);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
