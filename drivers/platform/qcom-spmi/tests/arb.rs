//! PPID handoff, observer, writes, timeout and IRQ tests.
mod common;
use common::{PON, SOURCE, config, world};
use gpio::Trigger;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use proptest::prelude::*;
use qcom_spmi::{Config, Controller, Error, Fault, Invalid, State, Unsupported, wire};
use qcom_spmi_model::{ArbModel, Fault as Injection, ModelConfig, Qpnp, windows};
use sim::{DMA_BASE, Sim};
use spmi::Peripheral;
use spmi_model::Ram;

#[test]
fn ownership_and_data() {
    let mut d = world();
    let foreign = Peripheral::new(2, 0x10).unwrap();
    d.assign(511, foreign, 2, true);
    d.bus.attach(foreign, Ram([0x54; 256]));
    let sim = Sim::new(d, DMA_BASE);
    let regs = sim.mmio();
    let mut c = Controller::new(windows(&regs), Config::HOLI);
    c.start(&sim).unwrap();
    sim.run_within(ms(20), async {
        assert_eq!(foreign.byte(&mut c, &sim, 0x40).await, Ok(0x54));
        // Channel 1 belongs to somebody else.
        assert_eq!(c.writer(PON), Ok(7));
        assert_eq!(
            c.writer(foreign),
            Err(Error::Unsupported(Unsupported::Owner(foreign.id())))
        );
        assert_eq!(
            foreign.write(&mut c, &sim, 0x40, &[255]).await,
            Err(Error::Unsupported(Unsupported::Owner(foreign.id())))
        );
        assert_eq!(
            PON.write(&mut c, &sim, 0xff, &[0, 0]).await,
            Err(Error::Invalid(Invalid::Transfer))
        );
        for len in 1..=8 {
            let src = [0xff, 0xff, 0xff, 0xff, 0x48, 0, 0x67, 0x52];
            let mut out = [0; 8];
            PON.write(&mut c, &sim, 0xf8, &src[..len]).await.unwrap();
            PON.read(&mut c, &sim, 0xf8, &mut out[..len]).await.unwrap();
            assert_eq!(&out[..len], &src[..len]);
        }
        c.stop(&sim).unwrap();
        assert_eq!(
            PON.byte(&mut c, &sim, 0).await,
            Err(Error::Invalid(Invalid::State))
        );
    })
    .unwrap();
}
#[test]
fn reject_early() {
    let sim = Sim::new(
        ArbModel::new(ModelConfig {
            version: 0x3000_0000,
            ee: 0,
        }),
        DMA_BASE,
    );
    let regs = sim.mmio();
    let mut c = Controller::new(windows(&regs), Config::HOLI);
    assert_eq!(
        c.start(&sim),
        Err(Error::Unsupported(Unsupported::Version(0x3000_0000)))
    );
    assert_eq!(c.state(), State::Failed);
    sim.with_device(|d, _| d.vanish());
    assert_eq!(c.start(&sim), Err(Error::Gone));
}
#[test]
fn completion_after_timeout() {
    let sim = Sim::new(world(), DMA_BASE);
    let regs = sim.mmio();
    let mut c = Controller::new(windows(&regs), config());
    c.start(&sim).unwrap();
    sim.run_within(ms(10), async {
        for (inj, expected) in [
            (Injection::Denied, Fault::Denied),
            (Injection::Failure, Fault::Failure),
            (Injection::Dropped, Fault::Dropped),
        ] {
            sim.with_device(|d, _| d.inject(inj));
            assert_eq!(
                PON.byte(&mut c, &sim, 4).await,
                Err(Error::Device(expected))
            );
        }
        sim.with_device(|d, _| d.inject(Injection::Stall));
        assert!(matches!(
            PON.write(&mut c, &sim, 0x40, &[9]).await,
            Err(Error::Timeout { .. })
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            PON.byte(&mut c, &sim, 4).await,
            Err(Error::Invalid(Invalid::State))
        );
        sim.with_device(|d, _| d.release());
        c.recover(&sim).await.unwrap();
        assert_eq!(PON.byte(&mut c, &sim, 0x40).await, Ok(9));
        sim.with_device(|d, _| assert_eq!(d.bus.log.len(), 2));
    })
    .unwrap();
}
#[test]
fn edge_and_level() {
    let sim = Sim::new(world(), DMA_BASE);
    let regs = sim.mmio();
    let mut c = Controller::new(windows(&regs), config());
    c.start(&sim).unwrap();
    let levels = |v| sim.with_device(|d, _| d.bus.target::<Qpnp<Ram>>(PON).unwrap().input(v));
    sim.run_within(ms(10), async {
        c.enable(&sim, SOURCE, Trigger::Rising).await.unwrap();
        assert_eq!(c.stop(&sim), Err(Error::Invalid(Invalid::State)));
        let irq = c.irq_handle(SOURCE).unwrap();
        assert_eq!(irq.take_irq(), Ok(None));
        levels(2);
        assert!(sim.irq_asserted());
        let event = irq.take_irq().unwrap().unwrap();
        assert_eq!(event.source(), SOURCE);
        c.on_irq(&sim, event).await.unwrap();
        assert!(!sim.irq_asserted());
        c.enable(&sim, SOURCE, Trigger::High).await.unwrap();
        let irq = c.irq_handle(SOURCE).unwrap();
        c.on_irq(&sim, irq.take_irq().unwrap().unwrap())
            .await
            .unwrap();
        assert!(sim.irq_asserted());
        levels(0);
        c.on_irq(&sim, irq.take_irq().unwrap().unwrap())
            .await
            .unwrap();
        assert!(!sim.irq_asserted());
        c.disable(&sim, SOURCE).await.unwrap();
        c.stop(&sim).unwrap();
    })
    .unwrap();
}
#[test]
fn futures() {
    let mut c = Controller::new(windows(&ZeroMmio), config());
    let hal = NopHal::new();
    let mut buf = [0; 8];
    {
        let f = PON.read(&mut c, &hal, 0x40, &mut buf);
        assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = c.enable(&hal, SOURCE, Trigger::Both);
        assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.recover(&hal);
        assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn encoding(apid in 0..512u16,ee in 0..8u8,read in any::<bool>(),reg in any::<u8>(),len in 1usize..=8,v in any::<u32>(),old in any::<[u8;3]>()){
        let offset=if read{u32::from(ee)*65536+u32::from(apid)*128}else{u32::from(apid)*65536};
        prop_assert_eq!(wire::summary(apid),(usize::from(apid/32),2u32.pow(u32::from(apid%32))));
        prop_assert_eq!(wire::offset(apid,ee,read),offset as usize);
        prop_assert_eq!(wire::command(read,reg,len),u32::from(read)*0x0800_0000+u32::from(reg)*16+len as u32-1);
        if let Some(e)=wire::Entry::decode(v,ee.into()){
            prop_assert_eq!(e.owner,ee);prop_assert_eq!(u32::from(e.page.id()),v/256%4096);
        }
        let mask=1<<ee;
        prop_assert_eq!(wire::sense(old,ee,Trigger::High),[old[0]&!mask,old[1]|mask,old[2]&!mask]);
    }
}
