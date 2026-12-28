//! SM8850 processors: separate device tree image, takeover from the
//! bootloader, the modem's slow shutdown and the secure processor.
use hw::{Barrier, BusAddr, DmaBuffer, Hal, Kind, NopHal, dma::HostDma, time::ms};
use mdt::{Plan, Segment};
use probe::{Faulty, Removal, audit};
use qcom_pas::{
    Buffers, Config, Controller, Error, Fault, Invalid, Lines, Operation, Outcome, Paired, Ports,
    Sideband, Signals, Smp2p, Spss, State, Stop, Subsystem, Unsupported, Wait,
    spss::{self, CODE_SIZE, GENERAL, MASK, SP2SOC},
};
use qcom_pas_model::{
    Firmware, Injection, Link, Model, Power, State as Monitor, spss::SecureProcessor,
};
use scm::{
    Reply, Request, Scm,
    memory::HLOS,
    service::{self, Pas},
};
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};

const ADSP: Subsystem = Subsystem::ADSP;

/// One monitor for both images, with a log of who asked for what.
struct Both<'a> {
    main: Model<'a, FlatRegs>,
    tree: Model<'a, FlatRegs>,
    log: Vec<(u64, scm::Command)>,
    /// Refuse this many shutdowns of the main image.
    refuse: u32,
    /// Refuse with a call status instead of a result.
    status: bool,
}
impl Scm for Both<'_> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        let id = r.words()[0];
        self.log.push((id, r.command));
        if id == u64::from(ADSP.tree.unwrap().0) {
            return self.tree.call(h, r).await;
        }
        if r.command == service::PAS_SHUTDOWN && self.refuse > 0 {
            self.refuse -= 1;
            return if self.status {
                Err(Kind::Device)
            } else {
                Ok(Reply([(-22i64).cast_unsigned(), 0, 0]))
            };
        }
        self.main.call(h, r).await
    }
}

/// The provider's votes have to cover every request.
struct Rig<'a> {
    sim: &'a Sim<FlatRegs>,
    pair: Paired<'static, SimDma<FlatRegs>>,
    monitor: Both<'a>,
    power: Power,
    link: Link,
    main: Plan<'a, 'a>,
    tree: Plan<'a, 'a>,
}
fn controller<'a>(
    s: &'a Sim<FlatRegs>,
    fw: &'a Firmware,
    scratch: &'a mut [Segment<'a>],
    cfg: Config,
) -> (
    Controller<'static, SimDma<FlatRegs>>,
    Model<'a, FlatRegs>,
    Plan<'a, 'a>,
) {
    let image = s.alloc(8192, 4096);
    let plan = fw.plan(image.bus_addr().0, scratch);
    let memory = Buffers {
        image,
        metadata: s.alloc(4096, 4096),
        assignment: None,
        extra: &mut [],
    };
    let monitor = Model::new(s, cfg.pas, plan);
    (Controller::new(memory, cfg).unwrap(), monitor, plan)
}
impl<'a> Rig<'a> {
    fn new(
        sim: &'a Sim<FlatRegs>,
        fw: &'a [Firmware; 2],
        scratch: &'a mut [[Segment<'a>; 1]; 2],
        cfg: Config,
    ) -> Self {
        let [one, two] = scratch;
        let (main, code, main_plan) = controller(sim, &fw[0], one, cfg);
        let (tree, blob, tree_plan) = controller(sim, &fw[1], two, ADSP.tree().unwrap());
        Self {
            sim,
            pair: Paired::new(main, tree).unwrap(),
            monitor: Both {
                main: code,
                tree: blob,
                log: vec![],
                refuse: 0,
                status: false,
            },
            power: Power::default(),
            link: Link::responding(),
            main: main_plan,
            tree: tree_plan,
        }
    }
    fn boot(&mut self, budget: u64) -> Option<qcom_pas::Result<()>> {
        let mut ports = Ports {
            secure: &mut self.monitor,
            power: &mut self.power,
            sideband: &mut self.link,
        };
        let f = self.pair.boot(&mut ports, self.sim, self.tree, self.main);
        self.sim.run_within(ms(budget), f)
    }
    fn stop(&mut self, budget: u64, mode: Stop) -> Option<qcom_pas::Result<Outcome>> {
        let mut ports = Ports {
            secure: &mut self.monitor,
            power: &mut self.power,
            sideband: &mut self.link,
        };
        let f = self.pair.shutdown(&mut ports, self.sim, mode);
        self.sim.run_within(ms(budget), f)
    }
    fn idle(&mut self) {
        assert_eq!(self.power.active, [false; 3]);
        assert_eq!(self.monitor.main.state, Monitor::Idle);
        assert_eq!(self.monitor.tree.state, Monitor::Idle);
        assert!(!self.pair.main().voted(qcom_pas::Vote::Proxy));
    }
}
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn images() -> [Firmware; 2] {
    [
        Firmware::new(0x2_0000, true, b"main", 18),
        Firmware::new(0x3_0000, true, b"tree", 2),
    ]
}

#[test]
fn rows() {
    let all = [
        (Subsystem::ADSP, 1, Some(0x24)),
        (Subsystem::CDSP, 18, Some(0x25)),
        (Subsystem::MODEM, 4, Some(0x26)),
        (Subsystem::SOCCP, 51, Some(0x41)),
        (Subsystem::SPSS, 14, None),
    ];
    for (s, pas, tree) in all {
        assert_eq!(s.config().pas, Pas(pas));
        assert_eq!(s.tree().map(|c| c.pas.0), tree);
        assert_eq!(s.config().pong.is_some(), s.ping != 0);
        assert_eq!(s.config().decrypt.is_some(), s == Subsystem::MODEM);
    }
    let on = Subsystem::MODEM.load_state(true).unwrap();
    let text = b"{class: image, res: load_state, name: modem, val: on}";
    assert_eq!(&on[..text.len()], text);
    assert!(on[text.len()..].iter().all(|b| *b == 0));
    let off = Subsystem::ADSP.load_state(false).unwrap();
    assert!(off.starts_with(b"{class: image, res: load_state, name: adsp, val: off}\0"));
    assert_eq!(Subsystem::SOCCP.load_state(true), None);
}

#[test]
fn tree_first_and_last() {
    let (s, fw) = (sim(), images());
    let mut scratch = [[Segment::EMPTY]; 2];
    let mut r = Rig::new(&s, &fw, &mut scratch, ADSP.config());
    r.boot(100).unwrap().unwrap();
    assert_eq!(r.pair.main().state(), State::Running);
    assert_eq!(r.pair.tree().state(), State::Running);
    let start = service::PAS_AUTH_AND_RESET;
    let starts: Vec<_> = r.monitor.log.iter().filter(|(_, c)| *c == start).collect();
    assert_eq!(starts, [&(0x24, start), &(1, start)]);
    assert_eq!(r.monitor.log[0].0, 0x24);
    assert_eq!(r.boot(100), Some(Err(Error::Invalid(Invalid::State))));
    assert_eq!(r.monitor.main.state, Monitor::Started);
    r.monitor.log.clear();
    assert_eq!(r.stop(100, Stop::Graceful), Some(Ok(Outcome::Acknowledged)));
    let stop = service::PAS_SHUTDOWN;
    assert_eq!(r.monitor.log, [(1, stop), (0x24, stop)]);
    r.idle();
    assert_eq!(r.stop(1, Stop::Graceful), Some(Ok(Outcome::Stopped)));
    let (main, tree) = r.pair.into_parts();
    assert!(main.into_buffers().is_ok() && tree.into_buffers().is_ok());
}

#[test]
fn every_failure_takes_both_down() {
    let commands = [
        service::PAS_INIT_IMAGE,
        service::PAS_MEM_SETUP,
        service::PAS_AUTH_AND_RESET,
    ];
    for tree in [true, false] {
        for c in commands {
            let (s, fw) = (sim(), images());
            let mut scratch = [[Segment::EMPTY]; 2];
            let mut r = Rig::new(&s, &fw, &mut scratch, ADSP.config());
            let m = if tree {
                &mut r.monitor.tree
            } else {
                &mut r.monitor.main
            };
            m.inject(c, Injection::Reject(7));
            let e = Error::Device(Fault::Service(7));
            assert_eq!(r.boot(100), Some(Err(e)), "{tree} {c:?}");
            r.idle();
            r.link = Link::responding();
            r.boot(100).unwrap().unwrap();
        }
    }
}

#[test]
fn a_cancelled_boot_can_be_stopped() {
    for budget in 0..12 {
        let (s, fw) = (sim(), images());
        let mut scratch = [[Segment::EMPTY]; 2];
        let mut r = Rig::new(&s, &fw, &mut scratch, ADSP.config());
        r.power.latency = ms(1);
        if r.boot(budget).is_some() {
            break;
        }
        assert!(budget < 11);
        r.stop(100, Stop::Immediate).unwrap().unwrap();
        r.idle();
    }
}

#[test]
fn a_lost_tree_reply_blocks_both() {
    let (s, fw) = (sim(), images());
    let mut scratch = [[Segment::EMPTY]; 2];
    let mut r = Rig::new(&s, &fw, &mut scratch, ADSP.config());
    let start = service::PAS_AUTH_AND_RESET;
    r.monitor.tree.inject(start, Injection::Lost);
    assert!(r.boot(100).unwrap().is_err());
    assert_eq!(
        r.stop(100, Stop::Immediate),
        Some(Err(Error::Invalid(Invalid::Uncertain)))
    );
    assert_eq!(r.pair.tree().uncertain(), Some(Operation::Start));
    r.pair.tree().resolve(Some(Reply([0; 3]))).unwrap();
    r.stop(100, Stop::Immediate).unwrap().unwrap();
    r.idle();
}

#[test]
fn the_modem_may_refuse_for_a_while() {
    let patient = Config {
        pas: ADSP.pas,
        ..Subsystem::MODEM.config()
    };
    for status in [false, true] {
        let (s, fw) = (sim(), images());
        let mut scratch = [[Segment::EMPTY]; 2];
        let mut r = Rig::new(&s, &fw, &mut scratch, patient);
        r.boot(100).unwrap().unwrap();
        r.monitor.refuse = 150;
        r.monitor.status = status;
        let done = r.stop(16_000, Stop::Graceful);
        assert_eq!(done, Some(Ok(Outcome::Acknowledged)));
        r.idle();

        r.link = Link::responding();
        r.boot(100).unwrap().unwrap();
        r.monitor.refuse = 1000;
        assert!(r.stop(30_000, Stop::Graceful).unwrap().is_err());
        // Memory stays with the processor until it lets go.
        assert_eq!(r.pair.main().state(), State::Failed);
        assert_eq!(r.pair.main().uncertain().is_some(), status);
    }
    // Nobody else gets a second chance.
    let (s, fw) = (sim(), images());
    let mut scratch = [[Segment::EMPTY]; 2];
    let mut r = Rig::new(&s, &fw, &mut scratch, ADSP.config());
    r.boot(100).unwrap().unwrap();
    r.monitor.refuse = 1;
    assert!(r.stop(1000, Stop::Graceful).unwrap().is_err());
}

/// The `slave-kernel` and `master-kernel` entries of a SoCCP.
struct Kernel {
    input: u32,
    output: u32,
    answers: bool,
}
impl ipc::Signals for Kernel {
    type Error = Kind;
    fn take<H: Hal + ?Sized>(&mut self, _: &H) -> impl Future<Output = Result<u32, Kind>> {
        core::future::ready(Ok(core::mem::take(&mut self.input)))
    }
    fn update<B: Barrier + ?Sized>(&mut self, _: &B, mask: u32, value: u32) -> Result<u32, Kind> {
        self.output = self.output & !mask | value;
        if self.answers && self.output & 1 << 8 != 0 {
            self.input |= 1 << 9;
        }
        Ok(self.output)
    }
}

fn attach(input: u32, answers: bool) -> (qcom_pas::Result<()>, State, u32, usize) {
    let (s, fw) = (sim(), images());
    let mut scratch = [[Segment::EMPTY]; 2];
    let row = Subsystem::SOCCP;
    let cfg = Config {
        pas: ADSP.pas,
        ..row.config()
    };
    let mut r = Rig::new(&s, &fw, &mut scratch, cfg);
    r.monitor.main.state = Monitor::Started;
    r.monitor.tree.state = Monitor::Started;
    let port = Kernel {
        input,
        output: 1 << 4,
        answers,
    };
    let mut link = Smp2p::new(port, row.inputs, row.stop).with_ping(row.ping);
    let mut ports = Ports {
        secure: &mut r.monitor,
        power: &mut r.power,
        sideband: &mut link,
    };
    let done = s
        .run_within(ms(10_000), r.pair.attach(&mut ports, &s))
        .unwrap();
    let state = r.pair.main().state();
    let calls = ports.secure.log.len();
    // Whatever happened, it can be stopped and booted again.
    s.run_within(ms(10_000), r.pair.shutdown(&mut ports, &s, Stop::Immediate))
        .unwrap()
        .unwrap();
    r.idle();
    (done, state, link.into_inner().output, calls)
}

#[test]
fn take_over_from_the_bootloader() {
    const READY: u32 = 1 << 1;
    // The ping is lowered again and other outputs stay.
    assert_eq!(attach(READY, true), (Ok(()), State::Running, 1 << 4, 0));
    let (r, state, out, _) = attach(READY, false);
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Pong,
            ..
        })
    ));
    assert_eq!((state, out), (State::Failed, 1 << 4));
    assert!(matches!(
        attach(0, true).0,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    let (r, state, ..) = attach(READY | 1, true);
    assert_eq!(r, Err(Error::Device(Fault::Fatal)));
    assert_eq!(state, State::Crashed);
}

#[test]
fn takeover_needs_a_ping_line_and_known_owners() {
    let (s, fw) = (sim(), images());
    let mut scratch = [[Segment::EMPTY]; 2];
    let mut r = Rig::new(&s, &fw, &mut scratch, Subsystem::SOCCP.config());
    let mut ports = Ports {
        secure: &mut r.monitor,
        power: &mut r.power,
        sideband: &mut r.link,
    };
    assert_eq!(
        s.run_within(ms(10_000), r.pair.attach(&mut ports, &s))
            .unwrap(),
        Err(Error::Unsupported(Unsupported::Ping))
    );
    let memory = Buffers {
        image: s.alloc(4096, 4096),
        metadata: s.alloc(4096, 4096),
        assignment: Some(s.alloc(192, 64)),
        extra: &mut [],
    };
    let cfg = Config {
        vm: Some(9),
        ..Subsystem::SOCCP.config()
    };
    let mut c = Controller::new(memory, cfg).unwrap();
    assert_eq!(
        s.run_within(ms(1), c.attach(&mut ports, &s)).unwrap(),
        Err(Error::Invalid(Invalid::State))
    );
}

fn secure_boot(
    plan: &Removal,
    cause: u32,
    rom: u32,
) -> (Sim<SecureProcessor>, qcom_pas::Result<()>) {
    let s = Sim::new(SecureProcessor::default(), DMA_BASE);
    s.with_device(|d, _| d.set(GENERAL.offset, 1));
    let bus = Faulty::new(s.mmio(), plan);
    let cfg = Subsystem::SPSS.config();
    let fw = Firmware::new(0x2_0000, true, b"spss", 0);
    let image = s.alloc(8192, 4096);
    let mut scratch = [Segment::EMPTY];
    let image_plan = fw.plan(image.bus_addr().0, &mut scratch);
    let r = s
        .run_within(ms(20_000), async {
            let mut sp = Spss::new(&bus);
            assert!(!sp.running()?);
            s.with_device(|d, _| {
                d.rom(rom);
                if rom == 0 {
                    d.report(cause);
                }
            });
            assert!(!s.irq_asserted());
            let memory = Buffers {
                image,
                metadata: s.alloc(4096, 4096),
                assignment: None,
                extra: &mut [],
            };
            let mut c = Controller::new(memory, cfg)?;
            let mut monitor = Model::new(&s, cfg.pas, image_plan);
            let mut power = Power::default();
            let mut ports = Ports {
                secure: &mut monitor,
                power: &mut power,
                sideband: &mut sp,
            };
            let booted = c.boot(&mut ports, &s, image_plan).await;
            if booted.is_ok() {
                assert_eq!(ports.power.active, [false, true, false]);
                s.with_device(|d, _| d.report(spss::WATCHDOG));
                assert!(s.irq_asserted());
                let e = c.poll(&mut ports, &s).await.unwrap_err();
                if e == Error::Gone {
                    return Err(e);
                }
                assert_eq!(e, Error::Device(Fault::Watchdog));
                c.shutdown(&mut ports, &s, Stop::Graceful).await?;
            }
            sp.mask();
            booted
        })
        .expect("hung");
    (s, r)
}

#[test]
fn secure_processor_signals() {
    let none = || Removal::after(u64::MAX);
    let (s, r) = secure_boot(&none(), 0, 0);
    r.unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(MASK.offset), u32::MAX));
    assert!(!s.irq_asserted());
    for (cause, rom, e) in [
        (spss::WATCHDOG, 0, Fault::Watchdog),
        (5, 0, Fault::Fatal),
        (0, 0xef00_0012, Fault::Fatal),
    ] {
        assert_eq!(secure_boot(&none(), cause, rom).1, Err(Error::Device(e)));
    }
    let mmio = s.mmio();
    let sp = Spss::new(&mmio);
    s.with_device(|d, _| d.set(CODE_SIZE.offset, 0x800));
    assert_eq!(sp.image_size(), Ok(8192));
    for bad in [0, 0x801] {
        s.with_device(|d, _| d.set(CODE_SIZE.offset, bad));
        assert_eq!(sp.image_size(), Err(Error::Invalid(Invalid::Window)));
    }
    assert_eq!(sp.report().spare[2], spss::WATCHDOG);
}

#[test]
fn secure_processor_audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = secure_boot(&plan, 0, 0);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SP2SOC).count(), 0);
    assert_eq!(audit::sync(&trace, SP2SOC).count(), 0);
    println!("SPSS {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match secure_boot(&removal, 0, 0).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

/// A monitor that erases what changes hands.
struct Erasing<'a> {
    inner: Model<'a, FlatRegs>,
    sim: &'a Sim<FlatRegs>,
}
impl Scm for Erasing<'_> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        let reply = self.inner.call(h, r).await?;
        if reply.0[0] == 0 {
            for a in &self.inner.assignments {
                let m = a.region;
                self.sim
                    .with_bus(|b| b.write(BusAddr(m.base), &vec![0; m.size as usize]));
            }
        }
        Ok(reply)
    }
}

#[test]
fn the_rest_of_the_carveout_keeps_its_last_page() {
    let s = sim();
    let fw = images();
    let mut scratch = [Segment::EMPTY];
    let mut inner = Model::new(&s, Pas(14), fw[0].plan(0x1000, &mut scratch));
    inner.inject(service::ASSIGN, Injection::Reject(3));
    let mut monitor = Erasing { inner, sim: &s };
    let mut region = s.alloc(4 * 4096, 4096);
    let mut list = s.alloc(192, 64);
    let mut keep = [0; 4096];
    let base = region.bus_addr();
    s.with_bus(|b| b.region_mut(base)[..4 * 4096].fill(0x5a));
    let mut share = |image| {
        let f = spss::share_rest(&mut monitor, &s, &mut region, image, &mut list, &mut keep);
        s.run_within(ms(10), f).unwrap()
    };
    assert_eq!(share(8192), Err(Error::Device(Fault::Service(3))));
    for bad in [0, 100, 4 * 4096] {
        assert_eq!(share(bad), Err(Error::Invalid(Invalid::Window)));
    }
    assert_eq!(share(8192), Ok(()));
    s.with_bus(|b| {
        let m = &b.region_mut(base)[..4 * 4096];
        assert!(m[..8192].iter().all(|v| *v == 0x5a));
        assert!(m[8192..3 * 4096].iter().all(|v| *v == 0));
        assert!(m[3 * 4096..].iter().all(|v| *v == 0x5a));
    });
    assert_eq!(monitor.inner.owners, 1 << HLOS | 1 << 0x1a);
}

struct Yes;
impl Scm for Yes {
    type Error = Kind;
    fn call<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        _: &Request,
    ) -> impl Future<Output = Result<Reply, Kind>> {
        core::future::ready(Ok(Reply([0; 3])))
    }
}
#[test]
fn send() {
    let h = NopHal::new();
    let fw = images();
    let mut scratch = [[Segment::EMPTY]; 2];
    let [a, b] = &mut scratch;
    let (main, tree) = (fw[0].plan(0x1_0000, a), fw[1].plan(0x2_0000, b));
    let mut pair = {
        let memory = |at| Buffers {
            image: HostDma::new([0; 4096], BusAddr(at)),
            metadata: HostDma::new([0; 4096], BusAddr(at + 0x8000)),
            assignment: None,
            extra: &mut [],
        };
        let main = Controller::new(memory(0x1_0000), ADSP.config()).unwrap();
        let tree = Controller::new(memory(0x2_0000), ADSP.tree().unwrap()).unwrap();
        Paired::new(main, tree).unwrap()
    };
    let mut ports = Ports {
        secure: &mut Yes,
        power: &mut Power::default(),
        sideband: &mut Signals::default(),
    };
    {
        let f = pair.boot(&mut ports, &h, tree, main);
        hw::testing::assert_send(&f);
        println!("paired boot {}", size_of_val(&f));
    }
    {
        let f = pair.attach(&mut ports, &h);
        hw::testing::assert_send(&f);
        println!("paired attach {}", size_of_val(&f));
    }
    let f = pair.shutdown(&mut ports, &h, Stop::Graceful);
    hw::testing::assert_send(&f);
    println!("paired shutdown {}", size_of_val(&f));
    let lone = Lines {
        pong: 4,
        ..Lines::default()
    };
    assert_eq!(lone.decode(4), Signals::PONG);
    assert!(Signals::default().ping(&h, true).is_none());
}
