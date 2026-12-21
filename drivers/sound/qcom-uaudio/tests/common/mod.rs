//! Shared USB stream service fixture.
#![allow(dead_code)]
use hw::{
    Bound,
    time::{ms, us},
};
use qcom_uaudio::{
    Bus, Config, Controller, Direction, Outcome, Request, Slot, Timeouts, Token, wire,
};
use qcom_uaudio_model::{CONFIG, Channel, Host, Model, ModelConfig, PLAY, Space};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const CAP: Request = Request {
    token: Token {
        direction: Direction::Capture,
        ..PLAY.token
    },
    ..PLAY
};
pub(crate) const fn config() -> Config {
    let bound = Bound::new(ms(2), us(100));
    Config {
        timeouts: Timeouts {
            reply: bound,
            release: bound,
        },
        ..CONFIG
    }
}
pub(crate) type Service<'a> = Controller<'a, Space, Channel>;
#[derive(Default)]
pub(crate) struct Memory {
    pub(crate) domain: Space,
    pub(crate) flush: Channel,
}
impl Memory {
    pub(crate) fn controller<'a>(&'a mut self, slots: &'a mut [Slot]) -> Service<'a> {
        Controller::new(
            slots,
            Bus {
                domain: &mut self.domain,
                invalidator: &mut self.flush,
            },
            config(),
        )
        .unwrap()
    }
}
pub(crate) struct World {
    pub(crate) sim: Sim<FlatRegs>,
    pub(crate) host: Host,
    pub(crate) port: Model,
}
impl World {
    pub(crate) fn new() -> Self {
        Self {
            sim: Sim::new(FlatRegs::new(0), DMA_BASE),
            host: Host::default(),
            port: Model::new(ModelConfig::default()),
        }
    }
    pub(crate) fn step(&mut self, c: &mut Service<'_>) -> qcom_uaudio::Result<Option<Outcome>> {
        self.sim
            .run_within(
                ms(100),
                c.service(
                    &mut self.host,
                    &mut self.port,
                    &self.sim,
                    &mut [0; wire::REQUEST],
                ),
            )
            .expect("hung")
    }
    pub(crate) fn issue(&mut self, c: &mut Service<'_>, req: Request, id: u16) -> Outcome {
        self.port.post(req, id);
        self.step(c).unwrap().unwrap()
    }
    pub(crate) fn disconnect(&mut self, c: &mut Service<'_>) -> qcom_uaudio::Result<()> {
        self.sim
            .run_within(
                ms(100),
                c.disconnect(
                    &mut self.host,
                    &mut self.port,
                    &self.sim,
                    &mut [0; wire::REQUEST],
                    PLAY.token.card,
                ),
            )
            .expect("hung")
    }
    pub(crate) fn shutdown(&mut self, c: &mut Service<'_>) {
        self.sim.run(c.shutdown(&mut self.host, &self.sim)).unwrap();
    }
}
pub(crate) const fn stop(req: Request) -> Request {
    Request {
        enable: false,
        ..req
    }
}
