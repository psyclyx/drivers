//! Stage a multi-image DSP set and drive its hardware manager.
use core::num::NonZeroU8;
use google_gsa::{
    Config, Controller, Image,
    manager::{Channel, Command, LINUX, Status},
};
use google_gsa_model::{Gsa, ModelConfig, manager::Endpoint};
use sim::{DMA_BASE, Sim};
fn main() {
    let device = Gsa::new(ModelConfig {
        dsp_images: NonZeroU8::new(3).unwrap(),
    });
    let sim = Sim::new(device, DMA_BASE);
    let mut mailbox = Controller::new(sim.mmio(), sim.alloc(4096, 4096), Config::LINUX).unwrap();
    mailbox.start(&sim).unwrap();
    sim.run(mailbox.acquire(&sim)).unwrap();
    let mut manager = Channel::new(Endpoint::new(&sim, Image::Dsp), Image::Dsp, LINUX).unwrap();
    for (i, state) in [Status::Loading, Status::Loading, Status::Loaded]
        .into_iter()
        .enumerate()
    {
        let body = 0x1_0000_0000 + 0x10000 * i as u64;
        sim.run(mailbox.load(&sim, Image::Dsp, &[i as u8; 4096], body))
            .unwrap();
        assert_eq!(sim.run(manager.command(&sim, Command::Get)), Ok(state));
    }
    for (command, state) in [
        (Command::Start, Status::Running),
        (Command::Suspend, Status::Suspended),
        (Command::Resume, Status::Running),
        (Command::Shutdown, Status::Loaded),
    ] {
        assert_eq!(sim.run(manager.command(&sim, command)), Ok(state));
    }
    sim.run(manager.unload(&sim)).unwrap();
    assert_eq!(
        sim.run(manager.command(&sim, Command::Get)),
        Ok(Status::Inactive)
    );
    sim.run(mailbox.release(&sim)).unwrap();
    mailbox.stop(&sim).unwrap();
    let count = sim.with_device(|g, _| {
        assert_eq!(g.services.bodies(Image::Dsp), &[] as &[u64]);
        g.services.log.len()
    });
    println!(
        "DSP manager loaded three images, completed {count} exchanges and released all mappings"
    );
}
