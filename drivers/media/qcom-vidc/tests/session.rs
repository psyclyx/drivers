//! Controller, HFI, PAS and video frame ownership.
mod common;
use common::{Core, alloc, cfg, decoder, instance, open, stage, world};
use hw::{DmaBuffer, Kind, time::us};
use qcom_vidc::{
    Buffers, Error, Event, Fault, Firmware, Id, Invalid, Operation as Op, Phase, Pixel, Request,
    Resources, Setup, State, Step, Vote, Wait, regs as r,
    transport::{self, SCRATCH_WORDS},
};
use qcom_vidc_model::{Faults, Model, Picture, Power};
use sim::{Sim, SimDma, SimMmio};
use vidc_hfi::{Flags, Flush, MessageId, Opcode, Status};
use video::{Codec, Port, Rate, Session, Size};
type World = Sim<Model>;
type Driver<'a> = Core<'a, SimMmio<Model>>;
fn encoder() -> Setup {
    Setup::encoder(
        Codec::H264,
        Size {
            width: 128,
            height: 128,
        },
        Pixel::Nv12Narrow,
        Rate::new(30, 1).unwrap(),
        2_000_000,
    )
}
fn active<'a>(s: &World, buf: &'a mut [u32]) -> (Driver<'a>, Power) {
    let mut c = open(s, s.mmio(), buf).unwrap();
    let mut p = Power::default();
    s.run(common::bring_up(s, &mut c, &mut p)).unwrap();
    (c, p)
}
fn next<F: video::Memory>(s: &World, c: &mut Core<'_, SimMmio<Model>, F>) -> Event {
    s.run(c.wait_next(s)).unwrap().event
}
fn issue<F: video::Memory>(s: &World, c: &mut Core<'_, SimMmio<Model>, F>, id: Id, op: Op) {
    s.run(c.execute(s, id, op, |_| {})).unwrap();
    assert!(s.with_device(|m, _| m.violation()).is_none());
}
fn start(s: &World, c: &mut Driver<'_>, setup: Setup) -> Id {
    let id = c.register(instance(s, setup)).unwrap();
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        issue(s, c, id, op);
    }
    id
}
fn finish(s: &World, c: &mut Driver<'_>, id: Id) {
    for op in [Op::Stop, Op::Release, Op::End] {
        issue(s, c, id, op);
    }
    c.unregister(id).unwrap();
}
fn ended(s: &World, c: &mut Driver<'_>, p: &mut Power) {
    s.run(c.stop(s, p)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(s.with_device(|m, _| m.violation()), None);
    assert_eq!(c.vote(), Vote::default());
}
#[path = "session/control.rs"]
mod control;
#[path = "session/pas.rs"]
mod pas;

#[path = "session/frames.rs"]
mod frames;

#[path = "session/protocol.rs"]
mod protocol;

#[path = "session/security.rs"]
mod security;
