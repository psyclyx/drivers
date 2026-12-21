//! Synthetic session definitions shared by controller tests.
#![allow(dead_code)]
use hw::{Bound, time::us};
use q6::{
    Layout,
    voice::{Codec, Control, Device, Event, Format, id},
};
use q6voice::{Config, Controller, Graph, Timeouts};
use q6voice_model::{Model, Port};
use sim::{DMA_BASE, Sim};
pub(crate) const APP: u16 = 2;
pub(crate) const VOIP: Control<'static> = Control::voip(Codec::voip(id::AMR_WB));
pub(crate) const MONO: Format<'static> = Format {
    rate: 48_000,
    bits: 16,
    channels: &[3],
};
pub(crate) const GRAPH: Graph<'static> = Graph {
    device: Device {
        tx: 0xb031,
        rx: 0xb030,
        tx_topology: id::TX_DM_FLUENCE,
        rx_topology: id::RX_DEFAULT,
        reference: None,
    },
    tx: MONO,
    rx: MONO,
    reference: None,
};
pub(crate) fn sink(_: Event<'_>) {}
pub(crate) fn host() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
pub(crate) fn cfg() -> Config {
    let bound = Bound::new(us(300), us(20));
    Config {
        timeouts: Timeouts {
            space: bound,
            reply: bound,
        },
        layout: Layout::Instances,
        cvp_api: 2,
        ..Config::LINUX
    }
}
pub(crate) fn attach(scratch: &mut [u8]) -> Controller<'_> {
    Controller::control_only(APP, Control::MODEM, cfg(), scratch).unwrap()
}
pub(crate) fn opened<'a>(s: &Sim<Model>, scratch: &'a mut [u8]) -> Controller<'a> {
    let mut c = attach(scratch);
    s.run(async {
        let mut port = Port(s);
        let mut client = c.bind(&mut port, sink);
        client.start(s).await.unwrap();
        client.open(s).await.unwrap();
    });
    c
}
pub(crate) fn ops(s: &Sim<Model>) -> Vec<u32> {
    s.with_device(|m, _| m.link.requests.iter().map(|x| x.header.opcode).collect())
}

pub(crate) type Memory = sim::SimDma<Model>;
pub(crate) const TABLES: usize = 0;
pub(crate) const PAGES: usize = 1;
pub(crate) const PCM: usize = 2;
pub(crate) const ACTIVITY: usize = 3;
pub(crate) struct Pool {
    pub(crate) scratch: [u8; 768],
    pub(crate) descriptor: Memory,
    pub(crate) windows: [q6voice::Window<Memory>; 4],
}
impl Pool {
    pub(crate) fn new(s: &Sim<Model>) -> Self {
        use q6voice::{Role, Window};
        Self {
            scratch: [0; 768],
            descriptor: s.alloc(128, 128),
            windows: [Role::Tables, Role::Exchange, Role::Pcm, Role::Activity]
                .map(|role| Window::new(s.alloc(8192, 4096), role).unwrap()),
        }
    }
    pub(crate) fn attach(&mut self) -> Controller<'_, Memory> {
        Controller::new(
            APP,
            VOIP,
            cfg(),
            &mut self.scratch,
            Some(&mut self.descriptor),
            &mut self.windows,
        )
        .unwrap()
    }
    pub(crate) fn setup(&mut self, s: &Sim<Model>) -> Controller<'_, Memory> {
        let mut c = self.attach();
        s.run(async {
            let mut p = Port(s);
            let mut b = c.bind(&mut p, sink);
            b.start(s).await.unwrap();
            b.open(s).await.unwrap();
            for i in 0..4 {
                b.map(s, i).await.unwrap();
            }
            b.shared(s, PAGES).await.unwrap();
            b.graph(s, GRAPH).await.unwrap();
        });
        c
    }
}
