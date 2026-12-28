//! A client with its hypervisor.
#![allow(dead_code)]
use gunyah::{Buffers, Receiver, Rm, Sender, Timeouts};
use gunyah_model::{Model, Port, RM_RECEIVE, RM_SEND};
use gunyah_rm::event::Event;
use hw::time::ms;
use sim::{DMA_BASE, Sim};

pub(crate) struct Memory {
    request: Vec<u8>,
    reply: Vec<u8>,
    event: Vec<u8>,
}
impl Memory {
    pub(crate) fn new() -> Self {
        Self {
            request: vec![0; 9000],
            reply: vec![0; 1000],
            event: vec![0; 1000],
        }
    }
    pub(crate) fn sized(request: usize, reply: usize, event: usize) -> Self {
        Self {
            request: vec![0; request],
            reply: vec![0; reply],
            event: vec![0; event],
        }
    }
    pub(crate) fn split(&mut self) -> Buffers<'_> {
        Buffers {
            request: &mut self.request,
            reply: &mut self.reply,
            event: &mut self.event,
        }
    }
}
pub(crate) fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
pub(crate) fn client<'b, F: FnMut(Event<'_>)>(
    port: &Port,
    memory: &'b mut Memory,
    on: F,
) -> Rm<'b, Port, F> {
    let tx = Sender::new(port.clone(), RM_SEND);
    let rx = Receiver::new(port.clone(), RM_RECEIVE);
    Rm::new(tx, rx, memory.split(), Timeouts::DEFAULT, on).unwrap()
}
/// Drive `f`, for at most a minute of virtual time.
pub(crate) fn run<F: Future>(sim: &Sim<Model>, f: F) -> F::Output {
    sim.run_within(ms(60_000), f).expect("hung")
}
