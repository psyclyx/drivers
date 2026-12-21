//! Trusty restart rules apply independently of the service payload.
mod common;
use common::{bring_up, fast, host, world, world_with};
use hw::time::ms;
use trusty::{Request, Service, Trusty};
use trusty_smc::{
    Config, Controller, Error, Events, Fault, Invalid, IrqHandle, IrqKind, Progress, State,
    Unsupported, wire,
};
use trusty_smc_model::{Conduit, Injection, ModelConfig};
const RESET: Request = Request {
    service: Service::Reset,
    args: [13, 0, 0],
};
#[derive(Default)]
struct Hooks {
    entries: u32,
    exits: u32,
    wakeups: u32,
}
impl Events for Hooks {
    fn prepare(&mut self) {
        self.entries += 1;
    }
    fn returned(&mut self, status: trusty_smc::Result<i32>) {
        assert!(status.is_ok());
        self.exits += 1;
    }
    fn enqueue_nop(&mut self) {
        self.wakeups += 1;
    }
}
#[test]
fn restart() {
    let s = world();
    let mut t = bring_up(&s);
    let mut events = Hooks::default();
    s.with_device(|d, _| {
        for status in [wire::FIQ_INTERRUPTED, wire::INTERRUPTED, wire::CPU_IDLE] {
            d.inject(Injection::Status(status));
        }
    });
    assert_eq!(s.run(t.call_with(&s, &mut events, RESET)), Ok(0));
    assert_eq!(events.entries, 3);
    assert_eq!(events.exits, 3);
    assert_eq!(events.wakeups, 1);
    assert!(t.take_nop());
    assert!(!t.take_nop());
    assert_eq!(s.now().as_nanos(), 5_000_000);
    s.with_device(|d, _| {
        assert!(d.valid);
        assert_eq!(
            d.frames[5..].iter().map(|r| r[0]).collect::<Vec<_>>(),
            [0x3200_0017, 0x3c00_0002, 0x3c00_0000, 0x3c00_0000]
        );
    });
    t.stop(&s).unwrap();
}
#[test]
fn cancellation() {
    let s = world();
    let mut t = bring_up(&s);
    s.with_device(|d, _| d.inject(Injection::Status(wire::CPU_IDLE)));
    assert_eq!(s.run_within(ms(2), t.call(&s, RESET)), None);
    assert_eq!(t.pending(), Some(RESET));
    assert_eq!(
        s.run(t.call(&s, Request::NOP)),
        Err(Error::Invalid(Invalid::Retry))
    );
    assert_eq!(t.suspend(&s), Err(Error::Invalid(Invalid::Retry)));
    assert_eq!(t.stop(&s), Err(Error::Invalid(Invalid::Retry)));
    assert_eq!(s.run(t.call(&s, RESET)), Ok(0));
    assert_eq!(t.pending(), None);
    t.stop(&s).unwrap();
}
#[test]
fn reentry_exhaustion() {
    let s = world();
    let mut cfg = Config::LINUX;
    cfg.retries.fiq = 0;
    cfg.retries.restarts = 0;
    let mut t = host(&s, cfg);
    t.start(&s).unwrap();
    for status in [wire::FIQ_INTERRUPTED, wire::INTERRUPTED] {
        s.with_device(|d, _| d.inject(Injection::Status(status)));
        assert_eq!(
            t.try_call(&s, &mut (), RESET),
            Err(Error::Device(Fault::Interrupted))
        );
        assert_eq!(t.pending(), Some(RESET));
        assert_eq!(t.try_call(&s, &mut (), RESET), Ok(Progress::Complete(0)));
    }
    t.stop(&s).unwrap();
}
#[test]
fn busy() {
    let s = world();
    let mut t = bring_up(&s);
    s.with_device(|d, _| {
        for _ in 0..18 {
            d.inject(Injection::Status(wire::BUSY));
        }
    });
    assert_eq!(s.run(t.call(&s, RESET)), Ok(0));
    assert_eq!(s.now().as_nanos(), 7_000_000);
    s.with_device(|d, _| {
        for _ in 0..100 {
            d.inject(Injection::Status(wire::BUSY));
        }
    });
    assert!(matches!(
        s.run(t.call(&s, RESET)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(
        s.now().as_nanos(),
        7_000_000 + fast().service.limit.as_nanos() as u64
    );
    assert!(t.pending().is_none());
    t.stop(&s).unwrap();
}
#[test]
fn notifications() {
    for api in 0..6 {
        let s = world_with(ModelConfig {
            api,
            ..ModelConfig::default()
        });
        let mut t = bring_up(&s);
        let lane = Conduit::new(&s, s.mmio());
        if api < 2 {
            assert!(matches!(
                t.worker(lane),
                Err(Error::Unsupported(Unsupported::Nop))
            ));
        } else {
            let mut w = t.worker(lane).unwrap();
            s.with_device(|d, _| d.inject(Injection::Status(wire::NOP_INTERRUPTED)));
            assert_eq!(s.run(w.run(&s, &mut (), None)), Ok(0));
            assert_eq!(w.pending(), None);
            let result = s.run(w.run(&s, &mut (), Some((6, 3))));
            if api < 3 {
                assert_eq!(result, Err(Error::Unsupported(Unsupported::Nop)));
            } else {
                assert_eq!(result, Ok(0));
            }
        }
        assert_eq!(s.run(t.call(&s, Request::kick(42, 8))), Ok(0));
        assert_eq!(s.run(t.call(&s, Request::NOP)), Ok(0));
        s.with_device(|d, _| {
            assert!(d.valid);
            assert_eq!(d.kicks.last(), Some(&(42, 8)));
            assert_eq!(d.kicks.len(), if api >= 3 { 2 } else { 1 });
            assert_eq!(
                d.frames.last().unwrap()[0],
                if api >= 2 { 0x3c00_0003 } else { 0x3c00_0001 }
            );
        });
        t.stop(&s).unwrap();
    }
}
#[test]
fn irq_and_panic() {
    let s = world();
    let mut t = bring_up(&s);
    for kind in [IrqKind::Normal, IrqKind::Doorbell, IrqKind::PerCpu] {
        let irq = IrqHandle { kind, number: 27 };
        s.with_device(|d, _| d.lines.push(irq));
        let line = t.next_irq(kind, 0).unwrap().unwrap();
        assert_eq!(line, irq);
        assert_eq!(t.next_irq(kind, 28).unwrap(), None);
        let work = line.take_irq();
        assert_eq!(work.mask, kind != IrqKind::Doorbell);
        t.on_irq(work);
        assert!(t.take_nop());
    }
    let mut buf = [0; 20];
    assert_eq!(t.message(false, &mut buf), Ok(6));
    assert_eq!(&buf[..6], b"Trusty");
    assert_eq!(
        t.message(false, &mut buf[..3]),
        Err(Error::Invalid(Invalid::Buffer))
    );
    s.with_device(|d, _| d.inject(Injection::Status(wire::PANIC)));
    assert_eq!(s.run(t.call(&s, RESET)), Err(Error::Device(Fault::Crashed)));
    assert_eq!(t.state(), State::Failed);
    assert_eq!(t.start(&s), Err(Error::Invalid(Invalid::State)));
    assert_eq!(t.message(true, &mut buf), Ok(5));
    assert_eq!(&buf[..5], b"panic");
}
#[test]
fn bad_version() {
    use hw::{BusAddr, NopHal, dma::HostDma};
    let mut monitor = smccc_model::Model::default();
    monitor.status(8);
    let mut t = Controller::<_, _, 1>::new(
        monitor,
        HostDma::new([0; 8], BusAddr(0)),
        HostDma::new([0; 8], BusAddr(0)),
        Config::LINUX,
    );
    assert_eq!(
        t.start(&NopHal),
        Err(Error::Unsupported(Unsupported::Api(8)))
    );
}
