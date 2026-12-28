//! Synthetic graphs and a running client.
#![allow(dead_code)]
use audioreach::{
    graph::{
        Capability, Connection, Container, Direction, Module, Open, Performance, Position,
        Scenario, SubGraph,
    },
    media::{Channels, Format, Pcm},
    param::{I2s, Parameter, Setting, id},
};
use hw::{
    Bound,
    time::{ms, us},
};
use q6apm::{Config, Controller, Notice, Timeouts};
use q6apm_model::{Model, Port};
use sim::{DMA_BASE, Sim};
pub(crate) const WRITE: u32 = 0x6001;
pub(crate) const SINK: u32 = 0x6002;
pub(crate) const READ: u32 = 0x6003;
pub(crate) const SOURCE: u32 = 0x6004;
pub(crate) const PULL: u32 = 0x6005;
const fn module(module: u32, instance: u32, inputs: u32, outputs: u32) -> Module {
    Module {
        module,
        instance,
        inputs,
        outputs,
    }
}
const fn container(id: u32, modules: &'static [Module]) -> Container<'static> {
    Container {
        id,
        capability: Capability::Processing,
        position: Position::Stream,
        stack: 8192,
        domain: gpr::domain::ADSP,
        modules,
    }
}
const fn sub_graph(
    id: u32,
    direction: Direction,
    containers: &'static [Container<'static>],
) -> SubGraph<'static> {
    SubGraph {
        id,
        performance: Performance::LowLatency,
        direction,
        scenario: Scenario::Playback,
        containers,
    }
}
const fn link(from: u32, to: u32) -> Connection {
    Connection {
        from: (from, 1),
        to: (to, 2),
    }
}
pub(crate) const PLAYBACK: Open<'static> = Open {
    sub_graphs: &[
        sub_graph(
            0x4001,
            Direction::Rx,
            &[container(
                0x5001,
                &[module(id::WR_SHARED_MEM_EP, WRITE, 0, 1)],
            )],
        ),
        sub_graph(
            0x4002,
            Direction::Rx,
            &[container(0x5002, &[module(id::I2S_SINK, SINK, 1, 0)])],
        ),
    ],
    connections: &[link(WRITE, SINK)],
};
pub(crate) const CAPTURE: Open<'static> = Open {
    sub_graphs: &[sub_graph(
        0x4003,
        Direction::Tx,
        &[container(
            0x5003,
            &[
                module(id::I2S_SOURCE, SOURCE, 0, 1),
                module(id::RD_SHARED_MEM_EP, READ, 1, 0),
            ],
        )],
    )],
    connections: &[link(SOURCE, READ)],
};
pub(crate) const RING: Open<'static> = Open {
    sub_graphs: &[sub_graph(
        0x4004,
        Direction::Rx,
        &[container(
            0x5004,
            &[module(id::SH_MEM_PULL_MODE, PULL, 0, 1)],
        )],
    )],
    connections: &[],
};
pub(crate) const PUSH: Open<'static> = Open {
    sub_graphs: &[sub_graph(
        0x4005,
        Direction::Tx,
        &[container(
            0x5005,
            &[module(id::SH_MEM_PUSH_MODE, PULL, 1, 0)],
        )],
    )],
    connections: &[],
};
pub(crate) fn pcm() -> Pcm {
    Pcm {
        rate: 48000,
        bits: 16,
        channels: Channels::standard(2).unwrap(),
    }
}
/// Format of the stream and the primary I2S interface of the amplifiers.
pub(crate) fn settings() -> [Setting<'static>; 3] {
    [
        Setting::new(WRITE, Parameter::Media(Format::Pcm(pcm()))),
        Setting::new(
            SINK,
            Parameter::I2s(I2s {
                lpaif: 0,
                index: 0,
                line: 1,
                master: true,
            }),
        ),
        Setting::new(SINK, Parameter::Endpoint(48000, 16, 2, 1)),
    ]
}
pub(crate) fn config() -> Config {
    let poll = Bound::new(us(800), us(20));
    Config {
        timeouts: Timeouts {
            send: poll,
            reply: poll,
            state: poll,
            ready: Bound::new(ms(10), us(100)),
            vote: poll,
            render: poll,
            position: poll,
        },
        ..Config::LINUX
    }
}
pub(crate) struct Memory {
    packet: [u8; 1024],
    events: [Option<Notice>; 20],
}
impl Default for Memory {
    fn default() -> Self {
        Self {
            packet: [0; 1024],
            events: [None; 20],
        }
    }
}
impl Memory {
    pub(crate) fn attach(&mut self, cfg: Config) -> Controller<'_> {
        Controller::new(cfg, &mut self.packet, &mut self.events).unwrap()
    }
    pub(crate) fn start(&mut self, s: &Sim<Model>) -> Controller<'_> {
        let mut c = self.attach(config());
        s.run(c.bind(&mut Port(s)).start(s)).unwrap();
        c
    }
}
pub(crate) fn sim() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
