//! Capture data and ownership across CTI edges, faults and shutdown.
use core::pin::pin;
use hw::{
    Mmio, NopHal, Reg, Window,
    exec::step,
    testing::{ZeroMmio, assert_send},
    time::us,
};
use proptest::prelude::*;
use qcom_dcc::{
    Bus, Controller, Counters, Error, Fault, Invalid, List, Read, Source, State, Trigger,
    Unsupported, Wait,
    regs::{self, extended},
};
use qcom_dcc_model::{Fault as Inject, Model, ModelConfig, RAM};
use sim::{DMA_BASE, Sim};

fn counter_reads() -> [Read; 2] {
    let bank = Counters::new(Bus::Ahb, 0x2040, 0x44).unwrap();
    [
        bank.read(Reg::new(4), 2).unwrap(),
        bank.read(Reg::new(0x40), 1).unwrap(),
    ]
}
fn world() -> Sim<Model> {
    let mut device = Model::default();
    for (addr, value) in [(0x2044, 17), (0x2048, 77), (0x2080, 101)] {
        device.counter(Bus::Ahb, addr, value);
    }
    Sim::new(device, DMA_BASE)
}

#[test]
fn cti_and_resume() {
    let h = world();
    let mut cfg = ModelConfig::default().host();
    cfg.trigger = Trigger::Cti;
    let reads = counter_reads();
    let lists = [List::new(2, &reads).unwrap()];
    let mut c = Controller::new(h.mmio(), Window::new(h.mmio(), RAM), &lists, cfg).unwrap();
    assert_eq!(h.records().len(), 0);
    let dev = h.run(c.start(&h)).unwrap();
    assert!(dev.timer && dev.extended);
    assert_eq!(c.held(), 4);
    assert_eq!(
        h.mmio().read(extended::DCC_LL_BASE.at(2, regs::STRIDE)),
        cfg.ram_offset / 4
    );
    assert_eq!(
        h.mmio()
            .read(extended::DCC_TRANS_TIMEOUT.at(2, regs::STRIDE)),
        63
    );
    h.with_device(|d, cx| {
        d.edge(true, cx.now());
        d.counter(Bus::Ahb, 0x2044, 22);
        d.edge(false, cx.now());
    });
    let mut out = [42; 4];
    assert_eq!(h.run(c.capture(&h, Source::Latched, &mut out)), Ok(3));
    assert_eq!(out, [17, 77, 101, 42]);
    assert_eq!(h.run(c.capture(&h, Source::Software, &mut out)), Ok(3));
    assert_eq!(out, [22, 77, 101, 42]);
    assert_eq!(
        h.mmio().read(extended::DCC_LL_CFG.at(2, regs::STRIDE)),
        0x300
    );
    h.run(c.suspend(&h)).unwrap();
    assert_eq!(c.held(), 0);
    assert_eq!(c.state(), State::Suspended);
    h.with_device(|d, _| assert!(d.ram().iter().all(|v| *v == 0)));
    h.run(c.start(&h)).unwrap();
    assert_eq!(
        h.run(c.capture(&h, Source::Software, &mut out[..2])),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(c.state(), State::Armed);
    h.run(c.stop(&h)).unwrap();
    h.run(c.stop(&h)).unwrap();
}
#[test]
fn unavailable_slot_changes_nothing() {
    for bad in [0, 33, 255] {
        let cfg = ModelConfig {
            lists: bad,
            ..ModelConfig::default()
        };
        let h = Sim::new(Model::new(cfg), DMA_BASE);
        let reads = counter_reads();
        let lists = [List::new(0, &reads).unwrap()];
        let mut c =
            Controller::new(h.mmio(), Window::new(h.mmio(), RAM), &lists, cfg.host()).unwrap();
        assert_eq!(
            h.run(c.start(&h)),
            Err(Unsupported::Lists(u32::from(bad)).into())
        );
        assert_eq!(c.held(), 0);
    }
    let h = world();
    let reads = counter_reads();
    let slots = [List::new(2, &reads).unwrap(), List::new(3, &reads).unwrap()];
    let mut c = Controller::new(
        h.mmio(),
        Window::new(h.mmio(), RAM),
        &slots,
        ModelConfig::default().host(),
    )
    .unwrap();
    h.with_device(|d, _| d.inject(Inject::Lock(3, true)));
    assert_eq!(h.run(c.start(&h)), Err(Fault::InUse(3).into()));
    assert_eq!(c.held(), 0);
    h.run(c.stop(&h)).unwrap();
    assert_eq!(h.mmio().read(extended::DCC_LL_LOCK.at(3, regs::STRIDE)), 1);
    assert_eq!(h.mmio().read(extended::DCC_LL_LOCK.at(2, regs::STRIDE)), 0);
}
#[test]
fn failed_start_cleanup() {
    let h = world();
    let reads = counter_reads();
    let lists = [List::new(0, &reads).unwrap(), List::new(7, &reads).unwrap()];
    let mut c = Controller::new(
        h.mmio(),
        Window::new(h.mmio(), RAM),
        &lists,
        ModelConfig::default().host(),
    )
    .unwrap();
    for (skip, mask) in [
        (extended::DCC_LL_LOCK.at(7, regs::STRIDE).offset, 1),
        (RAM, 129),
        (extended::DCC_FD_BASE.offset, 129),
        (extended::DCC_LL_CFG.offset, 129),
    ] {
        h.with_device(|d, _| d.inject(Inject::Drop(skip)));
        assert!(matches!(
            h.run(c.start(&h)),
            Err(Error::Device(Fault::Write(_) | Fault::Program(_)))
        ));
        assert_eq!(c.held(), mask);
        assert_eq!(c.state(), State::Failed);
        h.run(c.stop(&h)).unwrap();
        assert_eq!(c.held(), 0);
    }
    h.run(c.start(&h)).unwrap();
    h.with_device(|d, _| d.inject(Inject::Lock(7, false)));
    assert_eq!(h.run(c.stop(&h)), Err(Fault::Ownership(7).into()));
    assert_eq!(c.held(), 129);
    h.with_device(|d, _| d.vanish());
    assert_eq!(h.run(c.stop(&h)), Err(Error::Gone));
}
#[test]
fn bus_error_and_timeout() {
    let h = world();
    let reads = counter_reads();
    let lists = [List::new(0, &reads).unwrap()];
    let mut c = Controller::new(
        h.mmio(),
        Window::new(h.mmio(), RAM),
        &lists,
        ModelConfig::default().host(),
    )
    .unwrap();
    h.run(c.start(&h)).unwrap();
    let mut out = [0; 3];
    h.with_device(|d, _| d.inject(Inject::Bus(0, 2)));
    assert_eq!(
        h.run(c.capture(&h, Source::Software, &mut out)),
        Err(Fault::Bus(0, 2).into())
    );
    assert_eq!(h.mmio().read(extended::DCC_LL_BUS_ACCESS_STATUS), 0);
    assert_eq!(h.mmio().read(extended::DCC_LL_CFG), 0);
    h.with_device(|d, _| d.inject(Inject::Busy(true)));
    assert!(matches!(
        h.run_within(us(130), c.stop(&h)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        }))
    ));
    assert_eq!(c.held(), 1);
    h.with_device(|d, _| d.inject(Inject::Busy(false)));
    h.run(c.stop(&h)).unwrap();
    h.run(c.start(&h)).unwrap();
    h.run(c.capture(&h, Source::Software, &mut out)).unwrap();
    assert_eq!(out, [17, 77, 101]);
    h.run(c.stop(&h)).unwrap();
}
#[test]
fn cancel_while_counters_are_active() {
    let h = world();
    let reads = counter_reads();
    let lists = [List::new(0, &reads).unwrap()];
    let mut c = Controller::new(
        h.mmio(),
        Window::new(h.mmio(), RAM),
        &lists,
        ModelConfig::default().host(),
    )
    .unwrap();
    h.run(c.start(&h)).unwrap();
    let mut out = [0; 3];
    {
        let mut f = pin!(c.capture(&h, Source::Software, &mut out));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(c.state(), State::Sampling);
    assert_eq!(c.held(), 1);
    assert_eq!(h.mmio().read(extended::DCC_LL_CFG), 0);
    assert_eq!(h.run(c.start(&h)), Err(Invalid::State.into()));
    h.run(c.stop(&h)).unwrap();
    assert_eq!(c.held(), 0);
    h.run(c.start(&h)).unwrap();
    h.run(c.stop(&h)).unwrap();
}
#[test]
fn boundaries() {
    let cfg = ModelConfig::default().host();
    let bank = Counters::new(Bus::Apb, u32::MAX - 15, 16).unwrap();
    assert_eq!(
        Counters::new(Bus::Apb, u32::MAX - 15, 20),
        Err(Invalid::Window.into())
    );
    for (o, n) in [(0, 0), (1, 1), (0, u32::MAX), (12, 2), (usize::MAX, 1)] {
        assert_eq!(bank.read(Reg::new(o), n), Err(Invalid::Span.into()));
    }
    let reads = [bank.read(Reg::new(0), 4).unwrap()];
    let list = List::new(31, &reads).unwrap();
    assert!(List::new(32, &reads).is_err());
    assert!(List::new(0, &[]).is_err());
    assert!(Controller::new(ZeroMmio, ZeroMmio, &[list, list], cfg).is_err());
    assert!(Controller::new(ZeroMmio, ZeroMmio, &[list], qcom_dcc::Config::linux(4, 24)).is_err());
    assert!(Controller::new(ZeroMmio, ZeroMmio, &[list], qcom_dcc::Config::linux(4, 28)).is_ok());
    let mut code = vec![];
    list.encode(|v| code.push(v));
    assert_eq!(code, [0x2fff_ffff, 0xc000_8400, 0xc000_0000]);
}
#[test]
fn send() {
    let reads = counter_reads();
    let lists = [List::new(0, &reads).unwrap()];
    let mut c = Controller::new(ZeroMmio, ZeroMmio, &lists, ModelConfig::default().host()).unwrap();
    let h = NopHal::new();
    let f = c.start(&h);
    assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let mut out = [0; 3];
    let f = c.capture(&h, Source::Software, &mut out);
    assert_send(&f);
    println!("capture {}", size_of_val(&f));
    drop(f);
    let f = c.stop(&h);
    assert_send(&f);
    println!("stop {}", size_of_val(&f));
}

// All device reads are independent of the input representation. The
// model walks actual packed words and rejects any unregistered address.
fn sample(reads: &[Read], d: Model, expected: &[u32]) {
    let cfg = d.config().host();
    let h = Sim::new(d, DMA_BASE);
    let lists = [List::new(4, reads).unwrap()];
    let mut c = Controller::new(h.mmio(), Window::new(h.mmio(), RAM), &lists, cfg).unwrap();
    assert_eq!(c.size().values as usize, expected.len());
    let mut out = vec![0; expected.len()];
    h.run(c.start(&h)).unwrap();
    let count = h.run(c.capture(&h, Source::Software, &mut out)).unwrap();
    assert_eq!(count, expected.len());
    assert_eq!(out, expected);
    h.run(c.stop(&h)).unwrap();
}
proptest! {
    #[test]
    fn mixed_counter_lists(seq in prop::collection::vec((0usize..1000,1u32..264,any::<bool>()),1..12)) {
        let mut d=Model::new(ModelConfig{words:4096,..ModelConfig::default()});
        let mut reads=vec![];
        let mut expected=vec![];
        for (offset,n,bridge) in seq {
            let bus=if bridge {Bus::Apb}else{Bus::Ahb};
            let bank=Counters::new(bus,0x8000,0x2000).unwrap();
            reads.push(bank.read(Reg::new(offset*4),n).unwrap());
            for i in 0..n {
                let addr=0x8000+4*(offset as u32+i);
                let value=addr^if bridge{0x7654_3210}else{0x4321_8765};
                d.counter(bus,addr,value);
                expected.push(value);
            }
        }
        sample(&reads,d,&expected);
    }
}
