//! Authorized endpoint and heap fixtures.
#![allow(dead_code)]
use hw::{
    Bound,
    time::{ms, us},
};
use ipc_model::Socket;
use qcom_memshare::{Client, Config, Controller, Key, Outcome, Policy, Processor, Profile, Result};
use qcom_memshare_model::{Heap, Model, packet};
use qmi::memshare::{self as wire, Alignment, Allocate, Blocks, Query, Release, Request, Response};
use qmi::{Header, Message, Status};
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};
pub(crate) const KEY: Key = Key {
    client: 5,
    processor: Processor::Modem,
};
pub(crate) const PEER: u32 = 41;
pub(crate) const PROFILE: Profile<u32> = Profile {
    peer: PEER,
    key: KEY,
    vmid: 9,
    maximum: 6000,
    policy: Policy::Dynamic,
    guard: true,
};
pub(crate) const CONFIG: Config = Config {
    reply: Bound::new(us(400), us(20)),
    ..Config::LINUX
};
pub(crate) const ALLOC: Request<'static> = Request::Allocate(Allocate {
    key: KEY,
    bytes: 5001,
    sequence: 7,
    contiguous: Some(true),
    alignment: Alignment::new(4096),
});
pub(crate) const QUERY: Request<'static> = Request::Query(Query {
    client: KEY.client,
    processor: None,
});
pub(crate) fn free(blocks: &[wire::Block]) -> Request<'_> {
    Request::Free(Release {
        blocks: Blocks::new(blocks).unwrap(),
        client: Some(KEY.client),
        processor: Some(KEY.processor),
    })
}
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) type Dma = SimDma<FlatRegs>;
pub(crate) struct Rig<'a> {
    pub(crate) s: &'a Sim<FlatRegs>,
    pub(crate) c: Controller<'a, u32, Dma>,
    pub(crate) heap: Heap<'a, FlatRegs>,
    pub(crate) monitor: Model<'a, FlatRegs>,
    pub(crate) socket: Socket<u32>,
}
impl<'a> Rig<'a> {
    pub(crate) fn new(
        s: &'a Sim<FlatRegs>,
        clients: &'a mut [Client<u32, Dma>],
        scratch: &'a mut Dma,
    ) -> Self {
        Self {
            s,
            c: Controller::new(clients, scratch, CONFIG).unwrap(),
            heap: Heap::new(s),
            monitor: Model::new(s),
            socket: Socket::new(2, wire::MAX_REQUEST),
        }
    }
    pub(crate) fn start(&mut self) -> Result<()> {
        self.s
            .run(self.c.start(&mut self.monitor, &mut self.heap, self.s))
    }
    pub(crate) fn stop(&mut self) -> Result<()> {
        self.s
            .run(self.c.stop(&mut self.monitor, &mut self.heap, self.s))
    }
    pub(crate) fn powerup(&mut self) -> Result<()> {
        self.s.run(self.c.after_powerup(
            &mut self.monitor,
            &mut self.heap,
            self.s,
            Processor::Modem,
        ))
    }
    pub(crate) fn service(&mut self) -> Result<Option<Outcome>> {
        self.s
            .run_within(
                ms(2),
                self.c.service(
                    &mut self.monitor,
                    &mut self.heap,
                    &mut self.socket,
                    self.s,
                    &mut [0; wire::MAX_REQUEST],
                ),
            )
            .expect("hung")
    }
    pub(crate) fn submit(&mut self, peer: u32, r: Request<'_>) {
        assert_eq!(self.socket.post(peer, &packet(r, 8)), Ok(true));
    }
    pub(crate) fn request(&mut self, peer: u32, r: Request<'_>) -> Outcome {
        self.submit(peer, r);
        let result = self.service().unwrap().unwrap();
        let (to, b) = self.socket.outgoing.pop_front().unwrap();
        assert_eq!(to, peer);
        let msg = Message::parse(&b).unwrap();
        assert!(msg.header.matches(Header::request(8, r.id())));
        let reply = Response::parse(msg).unwrap();
        if let Outcome::Rejected(k) = result {
            assert_eq!(reply.status(), Status::failure(k));
        } else {
            assert_eq!(reply.status(), Status::OK);
        }
        if let Outcome::Allocated(_, seq, block) = result {
            let Response::Allocation(value) = reply else {
                unreachable!()
            };
            assert_eq!(value.sequence, Some(seq));
            assert_eq!(value.blocks.unwrap().get(0), Some(block));
        }
        result
    }
}
macro_rules! fixture{
    ($name:ident, $($profile:expr),+ $(,)?)=>{
        let sim=$crate::common::world();
        let mut clients=[$(qcom_memshare::Client::new($profile)),+];
        let mut scratch=sim.alloc(qcom_memshare::SCRATCH,64);
        let mut $name=$crate::common::Rig::new(&sim,&mut clients,&mut scratch);
    };
}
pub(crate) use fixture;
