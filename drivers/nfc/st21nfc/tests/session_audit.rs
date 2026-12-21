//! Full managed session with the Exynos HSI2C FIFO, interrupt
//! level gating, receive fragmentation and a credit return.
use exynos_pinctrl::{Controller as Bank, Group, Mode, Pin, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Controller as Host, regs::HSI2C};
use exynos_usi_model::{I2C_CONFIG, ModelConfig, UsiModel};
use gpio::{
    Bias, Interrupt, Level, Line,
    output::{Pair, Pin as Route},
};
use hw::{Kind, error::BusError};
use i2c_model::TargetBus;
use nci::{Command, Tag, op};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Port,
    irq::{Event, IrqHandle, Mode as Delivery, Source},
    wire::Power,
};
use st21nfc_model::{Script, St21};
type Pad = Route<Pin, Pin>;
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
async fn traffic(
    h: &Sim<UsiModel>,
    c: &mut Controller,
    io: &mut Port<'_, impl i2c::I2c, Sim<UsiModel>, impl FnMut() -> st21nfc::Result<bool>>,
    pins: &mut impl Interrupt<Pin = Pad, Error = Kind>,
    lines: IrqHandle<Pad>,
    sync: impl Fn(),
) -> st21nfc::Result<()> {
    h.with_device(|m, _| {
        let peer = m.i2c.target_mut::<St21>(ADDRESS).unwrap();
        peer.script(
            Script::expect(op::DISCOVER, &[1, 0, 1])
                .reply(&[0])
                .packet(Tag::Notification(op::ACTIVATED), true, &[7, 2, 4, 0, 2, 1])
                .packet(Tag::Notification(op::ACTIVATED), false, &[0, 0, 0, 0, 0]),
        );
        peer.connection(0, 2, 1, true);
    });
    let mut notes = [0; 64];
    let mut session = c.session(&mut notes)?;
    let discover = Command::new(op::DISCOVER, &[1, 0, 1]).unwrap();
    let mut reply = [0; 8];
    let response = session.command(io, discover, &mut reply, |_| {}).await?;
    assert_eq!(response.status, 0);
    // Activation arrived before the worker had time to enable IRQs.
    sync();
    assert_eq!(
        session.arm_data(pins, lines, Delivery::Rising)?,
        Level::Pending
    );
    assert!(session.pump(io, |_| panic!()).await?);
    assert!(session.pump(io, |_| {}).await?);
    assert_eq!(session.active().unwrap().id, 7);
    sync();
    assert_eq!(
        session.arm_data(pins, lines, Delivery::Rising)?,
        Level::Armed
    );
    session.transmit(io, 0, &[5, 6, 7], |_| {}).await?;
    sync();
    assert!(pins.take_irq(lines.data.pin).map_err(|e| {
        assert_eq!(e, Kind::Gone);
        st21nfc::Error::Gone
    })?);
    session.on_irq(lines.mask_data(pins)?.unwrap())?;
    assert!(session.pump(io, |_| {}).await?);
    assert_eq!(session.connection(0).unwrap().available(), Some(1));
    sync();
    assert_eq!(
        session.arm_data(pins, lines, Delivery::Level)?,
        Level::Armed
    );
    session.suspend(pins, h, lines)?;
    let wake = Tag::Notification(0xf05);
    h.with_device(|m, _| m.i2c.target_mut::<St21>(ADDRESS).unwrap().queue(wake, &[]));
    sync();
    session.on_irq(lines.mask_data(pins)?.unwrap())?;
    assert!(session.resume(pins, h, lines)?);
    assert!(
        session
            .pump(io, |packet| assert_eq!(packet.tag, wake))
            .await?
    );
    sync();
    assert!(!session.resample(pins, lines)?);
    Ok(())
}
fn run(plan: &Removal) -> (Sim<UsiModel>, Result<(), hw::Kind>) {
    let mut device = UsiModel::new(ModelConfig {
        protocol: I2C_CONFIG.protocol,
    });
    device.i2c = TargetBus::new().with(ADDRESS, St21::new(st21nfc_model::ModelConfig::default()));
    let h = Sim::new(device, DMA_BASE);
    let main = Group::Alive;
    let wake = Group::FarAlive;
    let rst = main.pin(0, 0).unwrap();
    let idle = main.pin(0, 1).unwrap();
    let data = wake.pin(0, 2).unwrap();
    let g = Sim::new(PinModel::new(main), DMA_BASE);
    let w = Sim::new(PinModel::new(wake), DMA_BASE);
    let sync = || {
        let active = h.with_device(|m, _| m.i2c.irq_asserted(ADDRESS));
        w.with_device(|m, _| m.input(data, !active));
    };
    let result = h
        .run_within(hw::time::ms(500), async {
            let mut bus =
                Host::new(Faulty::new(h.mmio(), plan), I2C_CONFIG).map_err(|e| e.kind())?;
            bus.start(&h).await.map_err(|e| e.kind())?;
            let regs = Faulty::new(g.mmio(), plan);
            let inputs = Faulty::new(w.mmio(), plan);
            let mut primary = Bank::new(&regs, main);
            let mut secondary = Bank::new(&inputs, wake);
            for pin in [rst, idle] {
                primary
                    .configure(pin, Mode::Input, Bias::None, 2)
                    .map_err(kind)?;
            }
            secondary
                .configure(data, Mode::Input, Bias::Up, 2)
                .map_err(kind)?;
            let pidle_irq = primary.irq_handle();
            let data_irq = secondary.irq_handle();
            let mut pins = Pair(&mut primary, &mut secondary);
            let line = |pin| Line {
                pin,
                active_low: true,
            };
            let reset = line(Route::First(rst));
            let lines = IrqHandle {
                data: line(Route::Second(data)),
                pidle: Some(line(Route::First(idle))),
            };
            let mut c = Controller::new(Config::new(ADDRESS));
            c.configure(&mut pins, lines, reset).map_err(kind)?;
            c.pulse(reset, &mut pins, &h).await?;
            {
                let mut scratch = [0; 258];
                let mut io = Port::new(&mut bus, &h, &mut scratch).sample(lines.data, |pin| {
                    assert_eq!(pin, Route::Second(data));
                    sync();
                    data_irq.level(data)
                });
                c.start_on(&mut io, |_| {}).await.map_err(kind)?;
                c.arm_pidle(&mut pins, lines).map_err(kind)?;
                assert_eq!(c.power(), Power::Active);
                for high in [true, false] {
                    g.with_device(|m, _| m.input(idle, high));
                    assert!(pidle_irq.take_irq(idle).map_err(kind)?);
                    let event = lines
                        .sample(Source::Idle, |pin| {
                            assert_eq!(pin, Route::First(idle));
                            pidle_irq.level(idle)
                        })
                        .map_err(kind)?
                        .unwrap();
                    assert_eq!(event, Event::Active(!high));
                    c.on_irq(event).map_err(kind)?;
                }
                traffic(&h, &mut c, &mut io, &mut pins, lines, sync)
                    .await
                    .map_err(kind)?;
            }
            assert_eq!(c.power(), Power::Reader);
            lines.mask(&mut pins).map_err(kind)?;
            c.stop(&h);
            bus.stop(&h);
            Ok(())
        })
        .expect("bounded session");
    for records in [g.records(), w.records()] {
        assert_eq!(audit::fences(&records, PINCTRL).count(), 0);
        assert_eq!(audit::sync(&records, PINCTRL).count(), 0);
    }
    (h, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (h, r) = run(&plan);
    r.unwrap();
    h.with_device(|m, _| {
        let peer = m.i2c.target_mut::<St21>(ADDRESS).unwrap();
        assert_eq!(peer.invalid, 0);
        assert_eq!(peer.data, [(0, vec![5, 6, 7])]);
    });
    let trace = h.records();
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
    assert!(plan.accesses() > 100);
    println!("HSI2C + GPIO {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let one = Removal::after(k);
        match run(&one).1 {
            Ok(()) => assert_eq!(one.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
