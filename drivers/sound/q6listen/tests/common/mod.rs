//! Generic LSM session definitions for driver tests.
#![allow(dead_code)]
use hw::{Bound, time::us};
use q6::{
    Id, Layout,
    lsm::{Open, Session, Stage},
};
use q6listen::{
    Block, Command, Config, Controller, Event, Lab, Model as Image, Role, Slot, Step, Timeouts,
    Window,
};
use q6listen_model::{Model, Port};
use sim::{DMA_BASE, Sim};
pub(crate) const fn session(id: u8) -> Session {
    match Session::new(id) {
        Ok(v) => v,
        Err(_) => panic!("invalid session"),
    }
}
pub(crate) const S: Session = session(2);
pub(crate) const T: Session = session(7);
pub(crate) const STAGES: [Stage; 2] = [
    Stage {
        topology: 19,
        island: true,
    },
    Stage {
        topology: 23,
        island: false,
    },
];
pub(crate) const OPEN: Command<'static> = Command::Open(Open::Stages(&STAGES));
pub(crate) const TABLES: usize = 0;
pub(crate) const SOUND: usize = 1;
pub(crate) const SECOND: usize = 2;
pub(crate) const LAB: usize = 3;
pub(crate) const BLOCK: Block = Block::prefix(LAB, 640);
pub(crate) const NEXT: Block = Block {
    offset: 640,
    ..BLOCK
};
pub(crate) const PARAM: Id = Id {
    module: 35,
    instance: 1,
    parameter: 103,
};
pub(crate) const REMOVE: Id = Id {
    parameter: 104,
    ..PARAM
};
pub(crate) const fn model(stage: u8, id: u32) -> Image {
    Image::Graph {
        register: PARAM,
        deregister: REMOVE,
        stage,
        id,
    }
}
pub(crate) fn sink(_: Event<'_>) {}
pub(crate) fn cfg() -> Config {
    let bound = Bound::new(us(400), us(20));
    Config {
        timeouts: Timeouts {
            space: bound,
            reply: bound,
            capture: bound,
        },
        batch: 4,
        api: 3,
        layout: Layout::Instances,
        quantum: 64,
    }
}
pub(crate) fn host() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
pub(crate) fn ops(s: &Sim<Model>) -> Vec<u32> {
    s.with_device(|m, _| m.link.requests.iter().map(|r| r.header.opcode).collect())
}
pub(crate) fn basic<'a>(s: &Sim<Model>, scratch: &'a mut [u8]) -> Controller<'a> {
    let mut c = Controller::control_only(cfg(), scratch).unwrap();
    c.start(s).unwrap();
    c
}
pub(crate) type Memory = sim::SimDma<Model>;
pub(crate) struct Pool {
    pub(crate) windows: [Window<Memory>; 4],
    pub(crate) slots: [Slot; 3],
    pub(crate) scratch: [u8; 512],
}
impl Pool {
    pub(crate) fn new(s: &Sim<Model>) -> Self {
        Self {
            windows: [Role::Tables, Role::Sound, Role::Sound, Role::LookAhead]
                .map(|role| Window::new(s.alloc(8192, 4096), role).unwrap()),
            slots: [Slot::new(); 3],
            scratch: [0; 512],
        }
    }
    pub(crate) fn start(&mut self, s: &Sim<Model>, config: Config) -> Controller<'_, Memory> {
        let mut c = Controller::new(
            config,
            &mut self.windows,
            &mut self.slots,
            &mut self.scratch,
        )
        .unwrap();
        c.start(s).unwrap();
        c
    }
    pub(crate) fn open(&mut self, s: &Sim<Model>) -> Controller<'_, Memory> {
        let mut c = self.start(s, cfg());
        s.run(c.bind(&mut Port(s), sink).execute(s, S, OPEN))
            .unwrap();
        c
    }
    pub(crate) fn capture(&mut self, s: &Sim<Model>) -> Controller<'_, Memory> {
        let mut c = self.open(s);
        s.run(async {
            let mut port = Port(s);
            let mut client = c.bind(&mut port, sink);
            client.lookahead(s, S, Lab::LINUX).await.unwrap();
            client.execute(s, S, Command::Map(LAB)).await.unwrap();
            client.execute(s, S, Command::Start).await.unwrap();
            s.with_device(|m, _| m.detect(S, 88, &[1]));
            assert_eq!(client.step(s), Ok(Step::Event));
        });
        c
    }
}
