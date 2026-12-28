//! Reset a WCN786x, play LDAC over its first port and shut it down.
use btfm_swr::{Change, Codec, Config, Controller, Dai, Params, Variant};
use btfm_swr_model::{ModelConfig, Radio};
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Frame, Mapping, Number, Port, Protocol, Schedule, Timing};

fn main() {
    let radio = Variant::for_soc(0x4021_0200).unwrap();
    let mut bus = Radio::new(ModelConfig::new(radio.id()));
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(radio, Config::LINUX);
    sim.run(c.reset(&mut bus, &sim, Number::FIRST)).unwrap();
    sim.run(c.bind(&mut bus, &sim, Number::FIRST)).unwrap();
    let ldac = Params {
        hz: 48_000,
        channels: 1,
        codec: Codec::Double,
    };
    let change = Change::Open(Dai::Playback, ldac);
    let request = c.requests(change).unwrap().next().unwrap();
    let map = [Mapping {
        target: request.target,
        port: Port::FIRST,
        channels: 1,
    }];
    let timing = Timing::new(200, 0);
    let path = request
        .connect(
            request.resolve(&map).unwrap(),
            Protocol::Pcm,
            timing,
            timing,
        )
        .unwrap();
    let frame = Frame::new(50, 16).unwrap();
    let paths = [path];
    let plan = Schedule::new(9_600_000, frame, &paths).unwrap();
    sim.run(c.open(&mut bus, &sim, Dai::Playback, ldac, plan))
        .unwrap();
    println!(
        "port {} carries {} Hz on channels {:#x}",
        request.port.get(),
        request.rate,
        bus.channels(request.port)
    );
    let idle = Schedule::new(9_600_000, frame, &[]).unwrap();
    sim.run(c.stop(&mut bus, &sim, idle)).unwrap();
    println!("{} reset, {:?}", bus.resets, c.state());
}
