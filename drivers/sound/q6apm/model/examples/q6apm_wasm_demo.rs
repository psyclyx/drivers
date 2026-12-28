//! Play one 10 ms period through a two-part graph with the bit
//! clock of the primary I2S interface.
use audioreach::{
    graph::{
        Capability, Connection, Container, Direction as Path, Module, Open, Performance, Position,
        Scenario, SubGraph,
    },
    media::{Channels, Format, Pcm},
    param::{I2s, Parameter, Setting, id},
    prm::clock,
};
use q6apm::{BitClock, Config, Controller, Direction, Graph, Mark, Stream, Votes};
use q6apm_model::{Model, Port};
use sim::{DMA_BASE, Sim};
const WRITE: u32 = 0x6001;
const SINK: u32 = 0x6002;
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut packet = [0; 1024];
    let mut events = [None; 8];
    let mut c = Controller::new(Config::LINUX, &mut packet, &mut events).unwrap();
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    s.run(c.start(&s)).unwrap();
    let source = [Module {
        module: id::WR_SHARED_MEM_EP,
        instance: WRITE,
        inputs: 0,
        outputs: 1,
    }];
    let sink = [Module {
        module: id::I2S_SINK,
        instance: SINK,
        inputs: 1,
        outputs: 0,
    }];
    let container = |id, capability, position, modules| Container {
        id,
        capability,
        position,
        stack: 8192,
        domain: 2,
        modules,
    };
    let stream = [container(
        0x5001,
        Capability::Processing,
        Position::Stream,
        &source,
    )];
    let device = [container(
        0x5002,
        Capability::Endpoint,
        Position::GlobalDevice,
        &sink,
    )];
    let part = |id, containers| SubGraph {
        id,
        performance: Performance::LowLatency,
        direction: Path::Rx,
        scenario: Scenario::Playback,
        containers,
    };
    let sub_graphs = [part(0x4001, &stream), part(0x4002, &device)];
    let mut graph = Graph::<2>::new(Open {
        sub_graphs: &sub_graphs,
        connections: &[Connection {
            from: (WRITE, 1),
            to: (SINK, 2),
        }],
    })
    .unwrap();
    let pcm = Pcm {
        rate: 48000,
        bits: 16,
        channels: Channels::standard(2).unwrap(),
    };
    let settings = [
        Setting::new(WRITE, Parameter::Media(Format::Pcm(pcm))),
        Setting::new(
            SINK,
            Parameter::I2s(I2s {
                lpaif: 0,
                index: 0,
                line: 1,
                master: true,
            }),
        ),
        Setting::new(SINK, Parameter::Endpoint(pcm.rate, pcm.bits, 2, 1)),
    ];
    let bit = BitClock::new(clock::PRI_MI2S_IBIT, pcm.rate, pcm.bits, true).unwrap();
    let mut votes = Votes::<2>::new();
    let mut stream = Stream::<_, 2>::new(
        s.alloc(4096, 4096),
        WRITE,
        Direction::Playback,
        1920,
        pcm.frame(),
    )
    .unwrap();
    let period: [u8; 1920] = core::array::from_fn(|i| i as u8);
    s.run(async {
        votes.acquire_i2s(&s, &mut c, bit).await?;
        graph.open(&s, &mut c).await?;
        stream.open(&s, &mut c).await?;
        graph.set(&s, &mut c, &settings).await?;
        graph.prepare(&s, &mut c).await?;
        graph.start(&s, &mut c).await?;
        stream.try_write(&s, &mut c, &graph, &period, Mark::default())?;
        graph.drain(&s, &mut c, WRITE).await?;
        graph.stop(&s, &mut c).await?;
        graph.close(&s, &mut c).await?;
        stream.close(&s, &mut c, &graph).await?;
        votes.release_i2s(&s, &mut c, bit).await
    })
    .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.output, period);
        println!(
            "Played {} frames at a {} Hz bit clock in {} GPR requests",
            m.output.len() / 4,
            bit.rate.rate,
            m.peer.requests.len()
        );
    });
}
