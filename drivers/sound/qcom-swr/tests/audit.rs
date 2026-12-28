//! Boot, register I/O, data path, mode zero and stop with the
//! manager removed after every MMIO access.
mod common;
use common::{config, id, model, number, route};
use hw::{Window, regmap::lookup, time::ms};
use probe::{Faulty, Record, Removal, audit};
use qcom_swr::{
    Controller, Cpu, Error, Result, Version,
    regs::{HCTL_WINDOW, SWRM},
};
use qcom_swr_model::{GATE, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
use soundwire::{Bus, Protocol, Timing};

fn run(cpu: Cpu, removal: &Removal) -> (Sim<Model>, Result<()>) {
    let mut cfg = config();
    let mut hardware = ModelConfig::default();
    if cpu == Cpu::Environment {
        cfg.cpu = cpu;
        hardware.cpu = cpu;
        hardware.revision = Version::V2p0 as u32;
    }
    let s = Sim::new(model(hardware), DMA_BASE);
    let m = Faulty::new(s.mmio(), removal);
    let mut c =
        Controller::<_, 2>::new(Window::new(&m, 0), Some(Window::new(&m, GATE)), cfg).unwrap();
    let result = s
        .run_within(ms(100), async {
            c.start(&s).await?;
            let irq = c.irq_handle()?;
            let first = irq.take_irq()?.expect("attach");
            c.on_irq(first)?.check()?;
            let source = c.discover(&s, id()).await?;
            let device = source.number;
            assert_eq!(device, number(1));
            c.write(&s, device, 0x3010, 0x5a).await?;
            assert_eq!(c.read(&s, device, 0x3010).await?, 0x5a);
            let mut path = route(1, 1);
            path.manager.timing = Timing::new(4, 2);
            path.peripheral.timing = path.manager.timing;
            path.protocol = Protocol::Pdm;
            path.prepare = false;
            let routes = [path];
            let schedule = c.config().clock.schedule(9_600_000, &routes)?;
            c.configure(&s, schedule).await?;
            c.disable(&s).await?;
            c.suspend(&s).await?;
            s.with_device(|m, _| m.request_wake());
            if let Some(snapshot) = irq.take_irq()? {
                c.on_irq(snapshot)?.check()?;
            }
            c.wake(&s, &[(source, 4)]).await?.check()?;
            s.with_device(|m, _| m.power_loss());
            c.offline(&s);
            c.start(&s).await?;
            assert_eq!(c.on_irq(first), Err(Error::Gone));
            let new = c.irq_handle()?.take_irq()?.expect("reattach");
            let pending = c.on_irq(new)?;
            pending.check()?;
            assert_eq!(pending.attached, 1 << source.number.get());
            assert_eq!(c.discover(&s, id()).await?, source);
            c.stop(&s).await
        })
        .expect("hung");
    (s, result)
}
fn sweep(cpu: Cpu) {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(cpu, &plan);
    result.unwrap();
    let mut main = Vec::new();
    let mut gate = Vec::new();
    for mut event in s.records() {
        if let Record::Mmio(io) = &mut event.record {
            if io.offset >= GATE {
                io.offset -= GATE;
                assert!(lookup(HCTL_WINDOW, io.offset).is_some());
                gate.push(event);
                continue;
            }
            assert!(lookup(SWRM, io.offset).is_some());
        }
        main.push(event);
    }
    assert_eq!(gate.len(), 9);
    for (trace, map) in [(main, SWRM), (gate, HCTL_WINDOW)] {
        assert_eq!(audit::sync(&trace, map).count(), 0);
        assert_eq!(audit::fences(&trace, map).count(), 0);
    }
    assert!(plan.accesses() > 40);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(cpu, &removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn audit_and_removal() {
    sweep(Cpu::Primary);
}
#[test]
fn second_generation_audit_and_removal() {
    sweep(Cpu::Environment);
}
