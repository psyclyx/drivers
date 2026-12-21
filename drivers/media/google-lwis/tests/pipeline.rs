//! Hand a running receiver to LWIS. Route a real modeled frame start
//! to a synchronous counter snapshot, then release I²C and SPI updates
//! on the corresponding end event and completion fence.
use camera_ctrl::{Config as Camera, Controller as ControlBus, Width as Format};
use camera_ctrl_model::{CameraModel, ModelConfig as CameraConfig};
use csi2::{Lanes, Link, PacketId, Phy, Raw};
use exynos_csis::{Config as Receiver, Controller as LinkController, Revision, Stream, regs as r};
use exynos_csis_model::{CsisModel, Frame, ModelConfig, SIZE};
use google_lwis::{
    Block, Check, Config, Controller, Entry, Guard, Read, Register, Response, Snapshot, Width, zuma,
};
use hw::time::us;
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use lwis::{
    Broker, Context, Control, EventId, Fence, FenceStatus, Input, Request, Scheduler, Tracker,
    Trigger,
};
use sim::{DMA_BASE, Sim};
use spi::{Client, Mode};
use spi_model::{SimSpi, TargetBus as SpiTargets};

const OWNER: u16 = 14;
const FENCE: Fence = Fence(18);
const CONTEXT: u8 = 7;
const OUTPUT: u8 = 6;
const CLIENT: Client = Client {
    cs: 1,
    max_hz: 5_000_000,
    mode: Mode::Mode0,
};
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    Count,
    Exposure,
    Focus,
}

fn receiver(s: &Sim<CsisModel>, frame: Frame) -> Block<sim::SimMmio<CsisModel>> {
    let lanes = Lanes::new(Phy::Dphy, &[0, 1]).unwrap();
    let config = Receiver::new(Revision::V80, Link::new(lanes, 1_000_000_000).unwrap())
        .output(OUTPUT, Stream::new(frame.id, frame.width, frame.height))
        .unwrap();
    let mut link = LinkController::new(s.mmio(), config).unwrap();
    s.run(link.start(s)).unwrap();
    Block::new(link.into_inner(), SIZE, Width::W32, Guard::present(0))
}
fn update_sensor(s: &Sim<CsisModel>) {
    let target = Addr::new(0x24);
    let mut bus =
        SimI2c::new(TargetBus::new().with(target, CameraModel::new(CameraConfig::default())));
    let cfg = Camera::new(target, Format::U16, Format::U16);
    let reg = cfg.reg(0x200);
    let mut c = ControlBus::new(cfg).unwrap();
    s.run(c.start(&mut bus, s)).unwrap();
    s.run(c.write(&mut bus, s, reg.set(0x0203))).unwrap();
    assert_eq!(s.run(c.read(&mut bus, s, reg)), Ok(0x0203));
    s.run(c.stop(&mut bus, s)).unwrap();
}
fn update_actuator(s: &Sim<CsisModel>) {
    let mut bus = SimSpi::new(
        SpiTargets::default().with(CLIENT.cs, CameraModel::new(CameraConfig::default())),
    );
    let cfg = Camera::new(CLIENT, Format::U16, Format::U16);
    let mut c = ControlBus::new(cfg).unwrap();
    s.run(c.start(&mut bus, s)).unwrap();
    s.run(c.write(&mut bus, s, cfg.reg(0x123).set(0x345)))
        .unwrap();
    assert_eq!(bus.bus.messages, [(1, vec![0x81, 0x23, 3, 0x45])]);
    s.run(c.stop(&mut bus, s)).unwrap();
}

#[test]
fn csis_to_lwis_to_camera_controls() {
    let s = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let frame = Frame {
        id: PacketId::new(2, Raw::Bits10.dt()).unwrap(),
        width: 160,
        height: 48,
    };
    let banks = zuma::csis(CONTEXT, 0, 0).unwrap();
    let mut bits = [0; 4];
    let mut c =
        Controller::new([receiver(&s, frame)], &mut bits, Config::new(OWNER, &banks)).unwrap();
    c.start(&s).unwrap();
    let fs = zuma::isp_fe::CSIS_FS_INT
        .event(OWNER, CONTEXT, OUTPUT)
        .unwrap();
    let fe = zuma::isp_fe::CSIS_FE_INT
        .event(OWNER, CONTEXT, OUTPUT)
        .unwrap();
    let mut rows = [Tracker::new(fe), Tracker::new(fs)];
    let mut broker = Broker::new(OWNER, &mut rows).unwrap();
    for id in [fs, fe] {
        broker
            .set(&mut c.source(&s), id, 3, Control::ONCE | Control::QUEUE)
            .unwrap();
    }
    let mut queue = Scheduler::<Action, 3, 3>::new();
    let mut counter = Request::new(Action::Count, Trigger::On(Input::next(fs)));
    counter.context = Context::Event;
    let mut exposure = Request::new(Action::Exposure, Trigger::On(Input::next(fe)));
    exposure.fences = &[FENCE];
    let focus = Request::new(Action::Focus, Trigger::On(Input::Fence(FENCE)));
    for job in [counter, exposure, focus] {
        queue
            .submit(
                s.now(),
                job,
                |id| broker.counter(id).unwrap(),
                |_| FenceStatus::Pending,
            )
            .unwrap();
    }
    s.with_device(|m, cx| m.schedule(cx, us(50), frame));
    s.advance(us(50));
    assert!(s.irq_asserted());
    let irq = c.irq_handle();
    for (index, id) in [(2, fs), (3, fe)] {
        let mut storage = [Snapshot::EMPTY];
        let events = c.on_irq(&s, irq.take_irq(index, &mut storage)).unwrap();
        for n in events {
            assert_eq!(n.id, id);
            let d = broker
                .emit(&mut c.source(&s), n.id, s.now(), n.overflow)
                .unwrap();
            assert!(d.queued(3));
            assert_eq!(queue.event(d.event), Ok(1));
        }
    }
    assert!(!s.irq_asserted());
    let dispatch = queue.dispatch(s.now(), Context::Event).unwrap();
    assert_eq!(dispatch.program, Some(Action::Count));
    let count = Register::dword(0, r::COUNT.at(usize::from(OUTPUT), 4).offset);
    let mut result = Response {
        records: &mut [Read::EMPTY],
        bytes: &mut [0; 4],
    };
    c.execute_now(&s, &[Entry::Read(count)], &mut result)
        .unwrap();
    assert_eq!(result.records[0].scalar(result.bytes), Some(1));
    assert_eq!(result.records[0].at, dispatch.triggered);
    queue.finish(dispatch.ticket, true).unwrap();
    assert!(queue.dispatch(s.now(), Context::Event).is_none());
    let dispatch = queue.dispatch(s.now(), Context::Worker).unwrap();
    assert_eq!(dispatch.program, Some(Action::Exposure));
    update_sensor(&s);
    let completion = queue.finish(dispatch.ticket, true).unwrap();
    assert!(queue.dispatch(s.now(), Context::Worker).is_none());
    queue
        .signal(s.now(), completion.fences[0], FenceStatus::Success)
        .unwrap();
    let dispatch = queue.dispatch(s.now(), Context::Worker).unwrap();
    assert_eq!(dispatch.program, Some(Action::Focus));
    update_actuator(&s);
    queue.finish(dispatch.ticket, true).unwrap();
    assert_eq!(queue.active(), 0);
    broker.close(&mut c.source(&s), 3).unwrap();
    let clear = |r: hw::Reg<u32>, mask: u32| {
        Entry::Modify(Check::new(Register::dword(0, r.offset), u64::from(mask), 0))
    };
    c.execute_now(
        &s,
        &[clear(r::PHY, r::LANES), clear(r::COMMON, r::ENABLE)],
        &mut Response::empty(),
    )
    .unwrap();
    c.stop(&s).unwrap();
    assert!(!s.with_device(|m, _| m.enabled()));
    assert_eq!(fs, EventId::irq(OWNER, 5696 + 7 * 32 + 6));
}
