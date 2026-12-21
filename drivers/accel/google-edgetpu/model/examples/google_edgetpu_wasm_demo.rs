//! Boot through the secure services and submit one isolated VII request.
use gcip::vii;
use gcip_runtime::{Access, Grant};
use gcip_runtime_model::Platform;
use google_edgetpu::{Boot, Config, Context, Controller, Services, Silicon, Work};
use google_edgetpu_model::{
    Model, ModelConfig,
    fixture::{self, Options},
    space,
};
use google_gsa::{Config as GsaConfig, Controller as Gsa, manager::Channel};
use google_gsa_model::manager::Endpoint;
use gsa::Image;
use hw::{BusAddr, Segment, Window};
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let config = Config::rio(Silicon::Rio, 0b110);
    let options = Options::default();
    let registers = fixture::registers(sim.mmio(), options.peers);
    let (buffers, file) = fixture::buffers::<16>(&sim, &config, options);
    let mut tpu = Controller::<_, _, 16, 2, 8>::new(registers, buffers, config).unwrap();
    let mut loader = Gsa::new(
        Window::new(sim.mmio(), space::GSA),
        sim.alloc(4096, 4096),
        GsaConfig::LINUX,
    )
    .unwrap();
    loader.start(&sim).unwrap();
    sim.run(loader.acquire(&sim)).unwrap();
    let mut manager = Channel::new(
        Endpoint::bind(&sim, |d| &mut d.gsa, Image::Tpu),
        Image::Tpu,
        GsaConfig::LINUX.reply,
    )
    .unwrap();
    let mut platform = Platform::default();
    let mut ports = Services {
        resources: &mut platform,
        loader: &mut loader,
        manager: &mut manager,
    };
    let image = file.parse().unwrap();
    let info = sim
        .run(tpu.start(&sim, &mut ports, &Boot::new(&image)))
        .unwrap();
    let input = Grant::new(0x6_0000_0000, 0x3_0000_0000, 8192, Access::Read).unwrap();
    let client = sim
        .run(tpu.open(
            &sim,
            ports.resources,
            Context {
                pasid: 1,
                vcid: 2,
                privilege: 0,
                payload: &[input],
            },
        ))
        .unwrap();
    let command = vii::Command {
        code: 1,
        priority: 3,
        buffers: Some(Segment::new(BusAddr(input.device()), 64)),
        flags: 0,
        qos: 1,
        clusters: 5,
        atomic: false,
    };
    let ticket = tpu
        .submit(
            &sim,
            client,
            Work {
                command,
                writable: false,
            },
        )
        .unwrap();
    let done = sim.run(tpu.wait(&sim)).unwrap();
    assert_eq!(ticket, done.ticket);
    assert_eq!(done.response.code, 0);
    sim.run(tpu.close(&sim, ports.resources, client)).unwrap();
    sim.run(tpu.stop(&sim, &mut ports)).unwrap();
    sim.run(loader.release(&sim)).unwrap();
    loader.stop(&sim).unwrap();
    assert!(platform.idle());
    sim.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        println!(
            "Rio firmware change {} completed {} client command through {} kernel commands",
            info.change,
            m.user.commands().len(),
            m.control.commands().len()
        );
    });
}
