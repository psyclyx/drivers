//! Exercise a protected MCU boot, isolated client and UCI completion.
use gcip::uci::Power;
use gcip_runtime::{Access, Grant};
use gcip_runtime_model::Platform;
use google_gsa::{Config as GsaConfig, Controller as Gsa, manager::Channel};
use google_gsa_model::manager::Endpoint;
use google_gxp::{Boot, Config, Context, Controller, Services, Silicon, Work};
use google_gxp_model::{
    Model, ModelConfig,
    fixture::{self, Files},
    space,
};
use gsa::Image;
use hw::{BusAddr, Segment, Window};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let config = Config::callisto(Silicon::SlowNoc, 0b110, 256);
    let registers = fixture::registers(sim.mmio(), true);
    let buffers = fixture::buffers::<16>(&sim, &config, true);
    let mut dsp = Controller::<_, _, 16, 2>::new(registers, buffers, config).unwrap();
    let mut loader = Gsa::new(
        Window::new(sim.mmio(), space::GSA),
        sim.alloc(4096, 4096),
        GsaConfig::LINUX,
    )
    .unwrap();
    loader.start(&sim).unwrap();
    sim.run(loader.acquire(&sim)).unwrap();
    let mut manager = Channel::new(
        Endpoint::bind(&sim, |d| &mut d.gsa, Image::Dsp),
        Image::Dsp,
        GsaConfig::LINUX.reply,
    )
    .unwrap();
    let mut platform = Platform::default();
    let mut ports = Services {
        resources: &mut platform,
        loader: &mut loader,
        manager: &mut manager,
    };
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let info = sim
        .run(dsp.start(&sim, &mut ports, &Boot::new(&images)))
        .unwrap();
    let input = Grant::new(0x80000, 0x3_0000_0000, 8192, Access::Read).unwrap();
    let client = sim
        .run(dsp.open(
            &sim,
            ports.resources,
            Context {
                id: 1,
                cores: 2,
                scratch: &[],
                payload: &[input],
            },
        ))
        .unwrap();
    let work = Work::core(
        Segment::new(BusAddr(input.device()), 64),
        2,
        Power { dsp: 2, memory: 3 },
    )
    .unwrap();
    let ticket = dsp.submit(&sim, client, work).unwrap();
    let done = sim.run(dsp.wait(&sim)).unwrap();
    assert_eq!(ticket, done.ticket);
    assert_eq!(done.response.code, 0);
    sim.run(dsp.close(&sim, ports.resources, client)).unwrap();
    sim.run(dsp.stop(&sim, &mut ports)).unwrap();
    sim.run(loader.release(&sim)).unwrap();
    loader.stop(&sim).unwrap();
    assert!(platform.idle());
    sim.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        println!(
            "GXP firmware change {} completed {} client command through {} kernel commands",
            info.change,
            m.user.commands().len(),
            m.control.commands().len()
        );
    });
}
