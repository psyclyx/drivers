//! Boot, control-service grants, sleep notifications and PCU recovery.
use aoc_command::control::Transition;
use google_aoc::{
    Config, Controller, Image, Kind,
    control::{Client, Completion, Config as Control, Slot},
    heap::Sizes,
    recovery::Config as Recovery,
};
use google_aoc_model::{
    Layout, Manager, Model, control::Model as Peer, duplex, image, mailbox, pcu::Model as Pcu,
};
use gs_mailbox::Mailbox;
use hw::DmaBuffer;
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let irq = mailbox();
    let mb = Mailbox::new(irq.mmio(), gs_mailbox::Config::AOC).unwrap();
    let mut ctl = Controller::new(sim.mmio(), sim.alloc(13 * 4096, 4096), Config::LINUX).unwrap();
    let layout = ctl
        .reserve_heaps(
            0x2000_0000,
            Sizes {
                sensor: 16384,
                playback: 16384,
                capture: 16384,
            },
        )
        .unwrap();
    let raw = image(256);
    let table = Layout::new(&[duplex("control", Kind::Queue, 40, 2)]);
    let mut manager = Manager::loaded(&sim, DMA_BASE, 256, &table);
    sim.run(ctl.stage(&sim, &Image::parse(&raw).unwrap()))
        .unwrap();
    sim.run(ctl.start(&sim, &mut manager, &layout.parameters()))
        .unwrap();
    let mut peer = Peer::default();
    let mut tick =
        || sim.with_bus(|bus| peer.tick(&mut bus.region_mut(DMA_BASE)[256..], &table.services[0]));
    let mut slots = [Slot::EMPTY];
    let mut client = Client::new(&mut ctl, &mut slots, Control::LINUX).unwrap();
    let index = client.service().index;
    client.begin_sensor(4096).unwrap();
    let mut port = ctl.open(index, &mb, 0, &sim).unwrap();
    assert_eq!(client.step(&mut port), Ok(None));
    assert!(tick());
    let Completion::Mapped(a) = sim.run(client.finish(&mut port)).unwrap() else {
        panic!()
    };
    assert_eq!(client.sensor(&mut ctl, a).unwrap().len(), 4096);
    let mut port = ctl.open(index, &mb, 0, &sim).unwrap();
    for t in [Transition::Sleep, Transition::Wake] {
        client.begin_transition(t).unwrap();
        assert_eq!(sim.run(client.finish(&mut port)), Ok(Completion::Sent));
        assert!(tick());
    }
    client.begin_unmap(a).unwrap();
    assert_eq!(client.step(&mut port), Ok(None));
    assert!(tick());
    assert_eq!(
        sim.run(client.finish(&mut port)),
        Ok(Completion::Released(a))
    );
    ctl.watchdog(&sim);
    sim.run(ctl.begin_restart(&sim, &mut manager, Recovery::LINUX))
        .unwrap();
    let pcu = Sim::new(Pcu::default(), DMA_BASE);
    pcu.run(ctl.restart(
        &pcu,
        &pcu.mmio(),
        || Ok(pcu.with_device(|m, _| m.take())),
        async |_, _| Ok(true),
    ))
    .unwrap();
    sim.run(ctl.stop(&sim, &mut manager)).unwrap();
    println!("AoC boot, grants, sleep and PCU restart passed");
}
