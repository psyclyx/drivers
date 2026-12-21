//! GPIO events, reset ownership, sleep and interrupted I²C transfers.
use core::pin::pin;
use gpio::Line;
use hw::{Diag, Sleep, exec::step, time::ms};
use i2c::{Adapter, I2c};
use i2c_model::{SimI2c, TargetBus};
use nci::Tag;
use nfc::{
    Domains,
    Endpoint::{Controller as Nfcc, Element},
    Package,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Error, Invalid, State,
    irq::{Event, IrqHandle, Source},
    reset::Lines,
    wire::Power,
};
use st21nfc_model::{
    ModelConfig, St21,
    pins::{Change, Pads, Pin},
};
const PINS: Lines<Pin> = Lines {
    reset: Line {
        pin: Pin::Reset,
        active_low: true,
    },
    data: Line {
        pin: Pin::Data,
        active_low: false,
    },
};
const IRQ: IrqHandle<Pin> = IrqHandle {
    data: PINS.data,
    pidle: Some(Line {
        pin: Pin::Active,
        active_low: false,
    }),
};
fn setup() -> (Sim<FlatRegs>, Controller, Pads, SimI2c) {
    let bus = SimI2c::new(TargetBus::new().with(ADDRESS, St21::new(ModelConfig::default())));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Controller::new(Config::new(ADDRESS)),
        Pads::default(),
        bus,
    )
}
#[test]
fn invalid_intervals_fail_before_gpio_or_transfer() {
    for i in 0..3 {
        let (h, _, mut g, mut b) = setup();
        let mut config = Config::new(ADDRESS);
        let timeouts = &mut config.timeouts;
        [
            &mut timeouts.response,
            &mut timeouts.loader,
            &mut timeouts.close,
        ][i]
            .poll = ms(0);
        assert_eq!(timeouts.validate(), Err(Invalid::Timing.into()));
        let mut c = Controller::new(config);
        let mut buf = [0; 258];
        let mut io = st21nfc::Port::new(&mut b, &h, &mut buf).gate(|| panic!());
        assert_eq!(
            h.run(c.start_on(&mut io, |_| {})),
            Err(Invalid::Timing.into())
        );
        assert_eq!(c.state(), State::Attached);
        assert_eq!(
            h.run(c.maintenance(&mut g, PINS.reset).inspect(&mut io, |_| {})),
            Err(Invalid::Timing.into())
        );
        assert_eq!(g.log.len(), 0);
        c.handoff(&h);
        assert_eq!(
            h.run(c.close(&mut io, st21nfc::Shutdown::Off, |_| {})),
            Err(Invalid::Timing.into())
        );
        assert!(!c.must_reset());
        assert_eq!(h.now(), hw::Instant::ZERO);
    }
    let mut timeouts = Config::new(ADDRESS).timeouts;
    timeouts.response = hw::Bound::new(ms(0), ms(0));
    assert_eq!(timeouts.validate(), Ok(()));
}
#[test]
fn data_and_wake() {
    let (h, mut c, mut g, mut b) = setup();
    let mut buf = [0; 258];
    h.run(c.pulse(PINS.reset, &mut g, &h)).unwrap();
    assert_eq!(
        g.log,
        [
            Change::Reset(false),
            Change::Reset(true),
            Change::Reset(false),
            Change::Reset(true)
        ]
    );
    assert_eq!(h.now().since(hw::Instant::ZERO), ms(50));
    h.run(c.start(&mut b, &h, &mut buf, |_| {})).unwrap();
    assert_eq!(IRQ.take_irq(&g, Source::Data), Ok(None));
    g.ready = true;
    c.on_irq(IRQ.take_irq(&g, Source::Data).unwrap().unwrap())
        .unwrap();
    assert!(c.pending());
    assert_eq!(c.suspend(&g, &h, IRQ), Err(Invalid::Pending.into()));
    g.ready = false;
    c.suspend(&g, &h, IRQ).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert!(h.run(c.receive(&mut b, &h, &mut buf)).is_err());
    g.ready = true;
    g.active = true;
    b.bus
        .target_mut::<St21>(ADDRESS)
        .unwrap()
        .queue(Tag::Notification(0xf05), &[]);
    c.on_irq(Event::Ready).unwrap();
    assert!(c.resume(&g, &h, IRQ).unwrap());
    assert_eq!(c.power(), Power::Active);
    let packet = h.run(c.receive(&mut b, &h, &mut buf)).unwrap().unwrap();
    assert_eq!(packet.tag, Tag::Notification(0xf05));
    g.ready = false;
    assert!(!c.resample(&g, IRQ).unwrap());
    assert_eq!(c.power(), Power::Reader);
    g.active = false;
    c.on_irq(IRQ.take_irq(&g, Source::Idle).unwrap().unwrap())
        .unwrap();
    assert_eq!(c.power(), Power::Idle);
}

#[test]
fn recovery_and_shared_reset() {
    let (h, mut c, mut g, _) = setup();
    let mut package = Package::new(Domains::Shared);
    package.claim(Nfcc).unwrap();
    package.claim(Element).unwrap();
    let mut ese = st54spi::Controller::new(st54spi::Config::new(
        st54spi_model::CLIENT,
        st54spi::Power::St54LEnable,
    ))
    .unwrap();
    let mut pins = st54spi_model::Control::default();
    ese.shared(&mut package).handoff(&h).unwrap();
    assert_eq!(
        h.run(c.pulse_shared(&mut package, PINS.reset, &mut g, &h)),
        Err(Invalid::Package(nfc::Error::Busy).into())
    );
    assert_eq!(g.log.len(), 0);
    assert!(ese.shared(&mut package).stop(&mut pins, &h).unwrap());
    h.run(c.recover_shared(&mut package, PINS, &mut g, &h))
        .unwrap();
    assert_eq!(
        g.log,
        [
            Change::Reset(false),
            Change::Drive(true),
            Change::Reset(true),
            Change::Drive(false),
            Change::Drive(true),
            Change::Drive(false),
            Change::Input
        ]
    );
    assert_eq!(h.now().since(hw::Instant::ZERO), ms(100));
    assert_eq!(g.driven, None);
    assert_eq!(package.resetting(), None);
    assert_eq!(c.state(), State::Reset);
    assert!(!c.must_reset());
}

#[test]
fn cancelled_and_failed_recovery() {
    for time in [0, 10, 20, 40, 60, 80] {
        let (h, mut c, mut g, mut b) = setup();
        let mut package = Package::new(Domains::Separate);
        package.claim(Nfcc).unwrap();
        {
            let mut future = pin!(c.recover_shared(&mut package, PINS, &mut g, &h));
            assert!(step(future.as_mut()).is_pending());
            for end in [10, 20, 40, 60, 80].into_iter().take_while(|&n| n <= time) {
                h.advance_to(hw::Instant::ZERO + ms(end));
                assert!(step(future.as_mut()).is_pending());
            }
        }
        assert_eq!(c.irq_driven(), time >= 10);
        assert_eq!(package.resetting(), Some(Nfcc));
        assert!(package.claim(Element).is_err());
        assert_eq!(
            h.run(c.start(&mut b, &h, &mut [0; 258], |_| {})),
            Err(Error::Invalid(Invalid::Interrupted))
        );
        c.release_irq(&mut g, PINS).unwrap();
        assert_eq!(g.driven, None);
        h.run(c.recover_shared(&mut package, PINS, &mut g, &h))
            .unwrap();
        assert!(!c.must_reset());
    }
    for change in [
        Change::Reset(false),
        Change::Reset(true),
        Change::Drive(true),
        Change::Drive(false),
        Change::Input,
    ] {
        let (h, mut c, mut g, _) = setup();
        g.fail = Some(change);
        assert!(h.run(c.recover(PINS, &mut g, &h)).is_err());
        assert_eq!(c.irq_driven(), change == Change::Input);
        assert!(c.must_reset());
        h.run(c.recover(PINS, &mut g, &h)).unwrap();
        assert!(!c.must_reset());
    }
}

struct Interruption {
    bus: SimI2c,
    at: u64,
}
impl Adapter for Interruption {
    type Error = i2c::ErrorKind;
    fn functionality(&self) -> i2c::Func {
        self.bus.functionality()
    }
}
impl I2c for Interruption {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [i2c::Msg<'_>],
    ) -> Result<(), Self::Error> {
        self.bus.transfer(h, msgs).await?;
        if self.bus.transfers == self.at {
            core::future::pending::<()>().await;
        }
        Ok(())
    }
}
#[test]
fn partial_transfer_requires_reset() {
    for at in 1..=3 {
        let (h, mut c, mut g, mut b) = setup();
        c.handoff(&h);
        b.bus
            .target_mut::<St21>(ADDRESS)
            .unwrap()
            .raw(&[126, 0x60, 1, 2, 0x42, 126]);
        let mut wire = Interruption { bus: b, at };
        let mut buf = [0; 258];
        {
            let mut future = pin!(c.receive(&mut wire, &h, &mut buf));
            assert!(step(future.as_mut()).is_pending());
        }
        assert!(c.must_reset());
        assert_eq!(
            h.run(c.receive(&mut wire, &h, &mut buf)),
            Err(Invalid::Interrupted.into())
        );
        c.stop(&h);
        assert!(h.run(c.start(&mut wire, &h, &mut buf, |_| {})).is_err());
        h.run(c.pulse(PINS.reset, &mut g, &h)).unwrap();
        assert!(!c.must_reset());
    }
}
