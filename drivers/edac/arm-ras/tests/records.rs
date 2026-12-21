//! Error records, W1C, interrupted handoff and power loss.
use arm_ras::{
    Ack, Config, Controller, Error, Fault, Invalid, Kryo, Order, Source, State, Syndrome, Unit,
    Unsupported,
    regs::{self as r, Status},
};
use arm_ras_model::{Injection, Model, ModelConfig, Operation, Record};
use arm_sysreg_model::Port;
use sim::{DMA_BASE, Sim, SimMmio};
type Owner = Controller<Port<SimMmio<Model>>>;
fn world(cfg: Config, count: u16) -> (Sim<Model>, Owner) {
    let s = Sim::new(
        Model::new(ModelConfig {
            records: count,
            control: 0x82,
        }),
        DMA_BASE,
    );
    let c = Controller::new(Port(s.mmio()), cfg);
    (s, c)
}
#[test]
fn fault_interrupts() {
    let (s, mut c) = world(Config::kryo(0x410f_d050, true).unwrap(), 2);
    assert!(c.irq_handle().is_err());
    c.start(&s).unwrap();
    let irq = c.irq_handle().unwrap();
    let mut reports = [None; 2];
    s.with_device(|d, _| {
        for rec in &d.records {
            assert_eq!(rec.control, 0x10f);
            assert_eq!(rec.misc[0], 0x7f7f_0000_0000);
        }
        d.raise(0, 0x2000_0007, 0, [0xb000_0002, 0]);
        d.raise(1, 0x12, 0, [0xd000_0004, 0]);
    });
    assert_eq!(irq.take_irq(Source::Local, &mut reports), Ok(1));
    let local = reports[0].unwrap();
    assert_eq!(local.decoded.unit, Unit::L2);
    assert_eq!(local.decoded.way, Some(2));
    assert_eq!(local.syndrome(), Syndrome::CacheTag);
    assert!(local.status.is_set(Status::UE));
    assert_eq!(local.clear(), Some(0x6000_0007));
    assert_eq!(irq.take_irq(Source::Local, &mut reports), Ok(0));
    assert_eq!(reports, [None; 2]);
    assert_eq!(irq.take_irq(Source::Shared, &mut reports), Ok(1));
    let bus = reports[0].unwrap();
    assert_eq!(bus.decoded.unit, Unit::L3);
    assert_eq!(bus.decoded.way, Some(13));
    assert_eq!(bus.clear(), None);
    assert_eq!(bus.syndrome(), Syndrome::Bus);
    assert_eq!(irq.take_irq(Source::Shared, &mut reports), Ok(1));
    c.stop(&s).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.records[0].control, 0x82);
        assert_eq!(d.records[1].control, 0x82);
        assert_eq!(d.records[1].status, 0x4000_0012);
    });
}
#[test]
fn shared_resume() {
    let (s, mut c) = world(Config::kryo(0x410f_d410, true).unwrap(), 2);
    c.start(&s).unwrap();
    s.with_device(|d, _| {
        d.inject(Injection::PowerLoss);
        d.raise(0, 6, 0, [0x3000_0004, 0]);
        d.raise(1, 7, 0, [0xa000_0004, 0]);
    });
    c.resume(&s).unwrap();
    assert!(c.pending());
    assert!(!c.rearm().unwrap());
    let mut out = [None; 2];
    let irq = c.irq_handle().unwrap();
    assert_eq!(
        irq.take_irq(Source::All, &mut out[..1]),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(irq.take_irq(Source::All, &mut out), Ok(2));
    let [shared, private] = out.map(Option::unwrap);
    assert_eq!(shared.decoded.unit, Unit::L3);
    assert_eq!(shared.decoded.way, Some(10));
    assert_eq!(private.decoded.unit, Unit::Data);
    assert_eq!(private.decoded.way, Some(3));
    s.with_device(|d, _| d.inject(Injection::RejectWrite(r::ERXMISC0_EL1)));
    assert_eq!(c.rearm(), Err(Fault::Access(hw::Kind::Device).into()));
    assert!(c.pending());
    assert!(c.rearm().unwrap());
    s.with_device(|d, _| {
        assert!(
            d.records
                .iter()
                .all(|v| v.control == 0x10f && v.misc[0] == r::KRYO_OVERFLOW)
        );
    });
}
#[test]
fn exynos() {
    let (s, mut c) = world(Config::exynos(0x410f_d820).unwrap(), 3);
    c.start(&s).unwrap();
    assert_eq!(c.capacity(), 3);
    s.with_device(|d, _| {
        d.raise(1, 0x0900_0000, 0x4000, [1, 2]);
        d.defer(
            0,
            Record {
                status: 0x84ad_3e0c,
                address: u64::MAX,
                misc: [u64::MAX, 0x8000_0000_0000_0000],
                control: 0,
            },
        );
    });
    let irq = c.irq_handle().unwrap();
    let mut out = [None; 3];
    assert_eq!(
        irq.take_irq(Source::Local, &mut out),
        Err(Invalid::Source.into())
    );
    assert_eq!(irq.take_irq(Source::All, &mut out), Ok(2));
    let external = out[0].unwrap();
    assert_eq!(external.address, Some(u64::MAX));
    assert_eq!(external.misc, Some(u64::MAX));
    assert_eq!(external.misc1, Some(1 << 63));
    assert_eq!(external.syndrome(), Syndrome::Memory);
    assert_eq!(external.decoded.unit, Unit::Dsu);
    assert_eq!(external.decoded.ack, Ack::External);
    assert_eq!(external.clear(), Some(0xc7bd_0000));
    let core = out[1].unwrap();
    assert_eq!(core.address, None);
    assert_eq!(core.misc, None);
    assert_eq!(core.decoded.unit, Unit::Core);
    assert_eq!(core.status.get(Status::CE), 1);
    assert!(core.status.is_set(Status::OF));
    assert_eq!(core.clear(), None);
    s.with_device(|d, _| {
        assert_eq!(d.records[0].status, 0);
        assert_eq!(d.records[0].misc, [0, 0]);
        assert!(
            d.log
                .contains(&Operation::Write(r::ERXSTATUS_EL1.encoding(), 0xc7bd_0000))
        );
        assert!(
            !d.log
                .iter()
                .any(|op| matches!(*op,Operation::Write(x,_) if x==r::ERXCTLR_EL1.encoding()))
        );
    });
    assert_eq!(irq.take_irq(Source::All, &mut out), Ok(1));
    assert_eq!(out[0].unwrap(), core);
    assert_eq!(out[1], None);
    assert_eq!(out[2], None);
}
#[test]
fn interrupted_ack() {
    let (s, mut c) = world(Config::Exynos(Order::CoreDsu), 2);
    c.start(&s).unwrap();
    let irq = c.irq_handle().unwrap();
    let mut reports = [None; 2];
    for reg in [r::ERXSTATUS_EL1, r::ERXMISC0_EL1, r::ERXMISC1_EL1] {
        s.with_device(|d, _| {
            d.raise(1, 0x0400_0008, 0, [1, 2]);
            d.inject(Injection::RejectWrite(reg));
        });
        assert_eq!(
            irq.take_irq(Source::All, &mut reports),
            Err(Fault::Access(hw::Kind::Device).into())
        );
        assert_eq!(reports[0].unwrap().index, 1);
        assert_eq!(reports[0].unwrap().misc1, Some(2));
        assert_eq!(reports[0].unwrap().syndrome(), Syndrome::TlbData);
        let still_valid = usize::from(reg == r::ERXSTATUS_EL1);
        assert_eq!(irq.take_irq(Source::All, &mut reports), Ok(still_valid));
    }
    s.with_device(|d, _| d.vanish());
    assert_eq!(irq.take_irq(Source::All, &mut reports), Err(Error::Gone));
}
#[test]
fn handoff() {
    let (s, mut c) = world(
        Config::Kryo {
            cpu: Kryo::Gold,
            shared: false,
        },
        1,
    );
    s.with_device(|d, _| d.inject(Injection::RejectWrite(r::ERXMISC0_EL1)));
    assert!(c.start(&s).is_err());
    assert_eq!(c.state(), State::Starting);
    c.start(&s).unwrap();
    let irq = c.irq_handle().unwrap();
    assert_eq!(
        irq.take_irq(Source::Shared, &mut [None; 1]),
        Err(Invalid::Source.into())
    );
    s.with_device(|d, _| d.inject(Injection::RejectRead(r::ERRIDR_EL1)));
    assert!(c.resume(&s).is_err());
    assert_eq!(c.state(), State::Resuming);
    c.resume(&s).unwrap();
    s.with_device(|d, _| d.inject(Injection::RejectWrite(r::ERXCTLR_EL1)));
    assert!(c.stop(&s).is_err());
    assert_eq!(c.state(), State::Stopping);
    c.stop(&s).unwrap();
    s.with_device(|d, _| assert_eq!(d.records[0].control, 0x82));
    let (s, mut c) = world(
        Config::Kryo {
            cpu: Kryo::Silver,
            shared: true,
        },
        1,
    );
    assert_eq!(c.start(&s), Err(Unsupported::Records(1).into()));
}
