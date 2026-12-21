//! GPIO data-ready delivery to a USI worker. The first target uses
//! arbitrary registers. The second models the public VL53L8 SPI result
//! format. Both use synthetic data and caller-selected routing.

use camera_ctrl::vl53l8::{Controller as Reader, Fields, Grid, Layout, TargetStatus};
use camera_ctrl::{Addressing, Buffers, Command, Config as Target, Controller as Camera, Width};
use camera_ctrl_model::vl53l8::{Echo, Model as RangeModel, ModelConfig as RangeConfig, Report};
use camera_ctrl_model::{CameraModel, ModelConfig as ProtocolModel};
use exynos_pinctrl::{Controller as Pins, Group, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config as Port, Controller as Usi, Protocol, regs::SPI};
use exynos_usi_model::{ModelConfig as UsiConfig, UsiModel};
use google_lwis::{Bank, Config, Controller, Snapshot, zuma::tof};
use gpio::{Gpio, Trigger as Edge};
use hw::time::{ms, us};
use lwis::{Broker, Context, Control, FenceStatus, Input, Request, Scheduler, Tracker, Trigger};
use probe::audit;
use sim::{DMA_BASE, Sim, SimMmio};
use spi::{Client, Mode};
use spi_model::TargetBus;

const CLIENT: Client = Client {
    cs: 1,
    mode: Mode::Mode3,
    max_hz: 3_000_000,
};
const WINDOW: u32 = 0x147c;
const LEN: usize = 1031;
const OWNER: u16 = 19;

fn host(peripheral: impl spi_model::Target) -> (Sim<UsiModel>, Usi<SimMmio<UsiModel>>) {
    let protocol = Protocol::Spi {
        cs: CLIENT.cs,
        feedback: 1,
        setup: us(1),
    };
    let mut device = UsiModel::new(UsiConfig { protocol });
    device.spi = TargetBus::default().with(CLIENT.cs, peripheral);
    let sim = Sim::new(device, DMA_BASE);
    let mut host = Usi::new(sim.mmio(), Port::zumapro(protocol, CLIENT.max_hz * 4)).unwrap();
    sim.run(host.start(&sim)).unwrap();
    (sim, host)
}

fn deliver<P: Copy>(
    sim: &Sim<UsiModel>,
    program: P,
    raise: impl FnOnce() -> bool,
    run: impl FnOnce(P),
) {
    // LWIS owns no GPIO controller mapping. Deliver a claimed edge to
    // the GPIO bank and use the serial adapter only in worker context.
    let banks = [Bank::gpio(tof::IRQ.mapping(0).unwrap())];
    let mut storage = [0];
    let mut events =
        Controller::<SimMmio<UsiModel>, 0>::new([], &mut storage, Config::new(OWNER, &banks))
            .unwrap();
    events.start(sim).unwrap();
    let event = tof::IRQ.event(OWNER, 0, 0).unwrap();
    let mut rows = [Tracker::new(event)];
    let mut broker = Broker::new(OWNER, &mut rows).unwrap();
    broker
        .set(
            &mut events.source(sim),
            event,
            2,
            Control::ONCE | Control::QUEUE,
        )
        .unwrap();

    let mut queue = Scheduler::<P, 1, 1>::new();
    let request = Request::new(program, Trigger::On(Input::next(event)));
    queue
        .submit(
            sim.now(),
            request,
            |id| broker.counter(id).unwrap(),
            |_| FenceStatus::Pending,
        )
        .unwrap();
    let group = Group::CustomAlive;
    let line = group.pin(0, 0).unwrap();
    let pins = Sim::new(PinModel::new(group), DMA_BASE);
    let mut gpio = Pins::new(pins.mmio(), group);
    let saved = gpio.save(line).unwrap();
    pins.with_device(|d, _| d.input(line, true));
    gpio.interrupt(line, Edge::Falling, Some(0)).unwrap();
    assert!(!pins.irq_asserted());
    let before = sim.records().len();
    assert!(queue.dispatch(sim.now(), Context::Worker).is_none());

    let active = raise();
    pins.with_device(|d, _| d.input(line, !active));
    assert!(pins.irq_asserted());
    assert!(gpio.irq_handle().take_irq(line).unwrap());
    assert!(!gpio.get(line).unwrap());
    assert!(!pins.irq_asserted());
    let mut slots = [Snapshot::EMPTY];
    let irq = events.irq_handle();
    let snapshot = irq.take_irq(0, &mut slots);
    let notice = events.on_irq(sim, snapshot).unwrap().next().unwrap();
    assert_eq!(notice.id, event);
    let pending = broker
        .emit(
            &mut events.source(sim),
            notice.id,
            sim.now(),
            notice.overflow,
        )
        .unwrap();
    assert!(pending.queued(2));
    assert_eq!(queue.event(pending.event), Ok(1));
    assert!(queue.dispatch(sim.now(), Context::Event).is_none());
    assert_eq!(sim.records().len(), before);

    let dispatch = queue.dispatch(sim.now(), Context::Worker).unwrap();
    run(dispatch.program.unwrap());
    queue.finish(dispatch.ticket, true).unwrap();
    assert_eq!(queue.active(), 0);
    // A new edge is real at the pin, but the one-shot LWIS event has
    // been retired. It must not submit another read.
    pins.with_device(|d, _| d.input(line, true));
    assert!(!pins.irq_asserted());
    pins.with_device(|d, _| d.input(line, false));
    assert!(gpio.take_irq(line).unwrap());
    assert_eq!(events.poll(sim, 0, &mut slots).unwrap().count(), 0);
    gpio.mask(line).unwrap();
    gpio.restore(saved).unwrap();
    broker.close(&mut events.source(sim), 2).unwrap();
    events.stop(sim).unwrap();
    assert_eq!(audit::fences(&pins.records(), PINCTRL).count(), 0);
    assert_eq!(audit::sync(&pins.records(), PINCTRL).count(), 0);
}

#[test]
fn falling_edge_wakes_a_spi_worker_without_register_banks() {
    let reply: [u8; LEN] = core::array::from_fn(|i| ((i * 37) ^ (i >> 4)) as u8);
    let mut peripheral = CameraModel::new(ProtocolModel::default());
    peripheral.load(WINDOW, &reply);
    let (sim, mut host) = host(peripheral);
    let cfg = Target::new(CLIENT, Width::U16, Width::U8);
    let mut camera = Camera::new(cfg).unwrap();
    sim.run(camera.start(&mut host, &sim)).unwrap();

    sim.run(camera.write(&mut host, &sim, cfg.reg(0x13a).set(0x57)))
        .unwrap();
    deliver(
        &sim,
        WINDOW,
        || true,
        |offset| {
            let mut answer = [0; LEN];
            let commands = [Command::ReadBatch {
                offset,
                len: LEN,
                addressing: Addressing::Single,
            }];
            let result = sim.run_within(
                ms(30),
                camera.execute(
                    &mut host,
                    &sim,
                    &commands,
                    Buffers {
                        output: &mut answer,
                        scratch: &mut [],
                    },
                ),
            );
            assert_eq!(result, Some(Ok(LEN)));
            assert_eq!(answer, reply);
        },
    );
    sim.with_device(|model, _| {
        let messages = &model.spi.messages;
        assert_eq!(messages.len(), 2);
        assert_eq!(messages[0], (CLIENT.cs, vec![0x81, 0x3a, 0x57]));
        assert_eq!(messages[1].0, CLIENT.cs);
        assert_eq!(&messages[1].1[..2], &[0x14, 0x7c]);
        assert_eq!(&messages[1].1[2..], &[0; LEN]);
    });

    sim.run(camera.stop(&mut host, &sim)).unwrap();
    host.stop(&sim);
    assert_eq!(audit::fences(&sim.records(), SPI).count(), 0);
    assert_eq!(audit::sync(&sim.records(), SPI).count(), 0);
}

#[test]
fn vl53l8_results_through_the_lwis_data_ready_event() {
    let (sim, mut host) = host(RangeModel::new(RangeConfig::default()));
    let layout = Layout::new(Grid::Eight, 4, Fields::FULL).unwrap();
    let mut reader = Reader::new(CLIENT, 256, layout).unwrap();
    sim.run(reader.start(&mut host, &sim)).unwrap();
    let mut sample = Report::new(layout, 84, 0x1947);
    sample.temperature = 24;
    sample.zones[63].count = 4;
    for (target, distance) in sample.zones[63]
        .echoes
        .iter_mut()
        .zip([2355, 2755, 3155, 3555])
    {
        *target = Echo {
            status: 5,
            distance,
            signal: 0x1f00_0045,
            sigma: 221,
            reflectance: 63,
        };
    }
    sample.motion[136..].copy_from_slice(&0x3271_ffa0u32.to_be_bytes());
    let raw = sample.encode();
    let mut output = vec![0; layout.bytes()];
    deliver(
        &sim,
        layout,
        || {
            sim.with_device(|m, _| {
                assert!(!m.spi.irq_asserted(CLIENT.cs));
                m.spi
                    .target::<RangeModel>(CLIENT.cs)
                    .unwrap()
                    .publish(raw.clone());
                m.spi.irq_asserted(CLIENT.cs)
            })
        },
        |format| {
            assert_eq!(reader.layout(), format);
            let once = hw::Bound::new(ms(0), us(0));
            let frame = sim
                .run_within(ms(30), reader.read(&mut host, &sim, once, &mut output))
                .expect("stuck SPI worker")
                .unwrap();
            assert_eq!(frame.stream_count(), 84);
            assert_eq!(frame.id(), 0x1947);
            assert_eq!(frame.temperature(), 24);
            assert_eq!(frame.hit(0, 0), None);
            let hit = frame.hit(63, 3).unwrap();
            assert_eq!(
                TargetStatus::from_raw(hit.status),
                Some(TargetStatus::Valid)
            );
            assert_eq!(hit.distance_q2, 3555);
            assert_eq!(hit.signal_q11, Some(0x1f00_0045));
            assert_eq!(hit.sigma_q7, Some(221));
            assert_eq!(hit.reflectance_q1, Some(63));
            assert_eq!(frame.motion().unwrap().level(31), Some(0x3271_ffa0));
            sim.with_device(|m, _| m.spi.target::<RangeModel>(CLIENT.cs).unwrap().release_irq());
        },
    );
    assert_eq!(output, raw);
    sim.run(reader.stop(&mut host, &sim)).unwrap();
    host.stop(&sim);
    sim.with_device(|m, _| {
        let target = m.spi.target::<RangeModel>(CLIENT.cs).unwrap();
        assert_eq!(target.violations(), 0);
        assert_eq!(target.page(), 2);
        assert!(!m.spi.irq_asserted(CLIENT.cs));
        assert_eq!(m.spi.active(), None);
        assert_eq!(m.spi.messages.len(), 6 + layout.bytes().div_ceil(256));
        for (i, (cs, command)) in m.spi.messages[5..m.spi.messages.len() - 1]
            .iter()
            .enumerate()
        {
            assert_eq!(*cs, CLIENT.cs);
            assert_eq!(command[..2], [(i as u8), 0]);
            assert_eq!(command.len(), 2 + (layout.bytes() - i * 256).min(256));
        }
    });
    assert_eq!(audit::fences(&sim.records(), SPI).count(), 0);
    assert_eq!(audit::sync(&sim.records(), SPI).count(), 0);
}
