//! The graphics domain from dark to drawing speed and back, in the vendor
//! driver's order, with every clock, switch and rail owner involved.
//!
//! The clock and power models share one register window, as the blocks do.
//! Each reports mistakes on its own, and the board below adds the ones
//! that only show between them.
use clock::Demand;
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use hw::{
    Diag, Mmio, Sleep, Window,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use qcom_cc::{
    Block, Config, Controller, Edit, Inputs, Power, Rail, Retention, State,
    gcc::{
        GCC_BIMC_GPU_AXI_CLK as IFACE, GCC_GPU_GPLL0_DIV_CLK_SRC as REFERENCE,
        GCC_GPU_MEMNOC_GFX_CLK as MEM,
    },
    gpucc::{GPU_CC_CX_GMU_CLK as GMU, GPU_CC_CXO_CLK as TIMER, GPU_CC_GX_GFX3D_CLK as CORE},
    regs::{FABIA, RCG},
};
use qcom_cc_model::{Model as Clocks, Supplies, gpu::GMU as GMU_ROOT};
use qcom_gdsc::{Config as SwitchConfig, Controller as Switch, State as SwitchState, Vote};
use qcom_gdsc_model::gpu::{Domain, Model as Switches, PARENT_MIN};
use regulator::Level;
use sim::{Ctx, DMA_BASE, Device, Sim, Width};

/// GCC's place in the simulated map. The graphics window starts at zero.
const GCC: usize = 0x10_0000;
const CORE_GATE: usize = 0x1054;

/// Everything the graphics domain hangs from.
struct Board {
    clocks: Clocks,
    switches: Switches,
    gcc: Clocks,
    /// Rail levels: clock votes by rail, then the GX switch's own vote.
    votes: [u16; 4],
    faults: Vec<&'static str>,
}
impl Board {
    fn new() -> Self {
        let mut clocks = Clocks::new(Block::Gpucc);
        clocks.latency(us(2));
        let mut board = Self {
            clocks,
            switches: Switches::default(),
            gcc: Clocks::new(Block::Gcc),
            votes: [0; 4],
            faults: Vec::new(),
        };
        board.supply();
        board
    }
    fn supply(&mut self) {
        let [cx, mx, gx, parent] = self.votes;
        // CX itself is shared with the rest of the chip and never drops
        // below its lowest running corner.
        self.clocks.supply(Rail::Cx, cx.max(0x30));
        self.clocks.supply(Rail::Mx, mx);
        self.clocks.supply(Rail::Gx, gx.max(parent));
        self.switches.parent = Some(gx.max(parent));
    }
    fn fault(&mut self, what: &'static str) {
        if !self.faults.contains(&what) {
            self.faults.push(what);
        }
    }
    fn check(&mut self, cx: &Ctx) {
        self.switches.clocked(self.clocks.core_hz() != 0);
        if self.clocks.core_hz() != 0 && !self.switches.usable(Domain::Gx, cx.now()) {
            self.fault("core clock into a dead domain");
        }
        if self.clocks.output_hz(GMU_ROOT) > 19_200_000 && self.gcc.word(0x7_9004) & 1 << 16 == 0 {
            self.fault("GMU generator without its GCC source");
        }
    }
    fn bus(&mut self) {
        if self.gcc.word(0x3_6004) & 1 == 0 {
            self.fault("graphics window without its bus clock");
        }
    }
}
impl Device for Board {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if o >= GCC {
            return self.gcc.mmio_read(cx, o - GCC, w);
        }
        self.bus();
        if Switches::claims(o) {
            self.switches.mmio_read(cx, o, w)
        } else {
            self.clocks.mmio_read(cx, o, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if o >= GCC {
            self.gcc.mmio_write(cx, o - GCC, w, v);
        } else {
            self.bus();
            if o == CORE_GATE && v & 1 != 0 && !self.switches.usable(Domain::Gx, cx.now()) {
                self.fault("core gate opened into a dead domain");
            }
            if Switches::claims(o) {
                self.switches.mmio_write(cx, o, w, v);
            } else {
                self.clocks.mmio_write(cx, o, w, v);
            }
        }
        self.check(cx);
    }
    fn irq_asserted(&self) -> bool {
        false
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        let next = [
            self.clocks.tick(cx),
            self.switches.tick(cx),
            self.gcc.tick(cx),
        ];
        self.check(cx);
        next.into_iter().flatten().min()
    }
}
type World = Sim<Board>;

/// Votes for the graphics clocks' rails, and for the GX switch's parent.
struct Rails<'a>(&'a World);
impl Rails<'_> {
    async fn vote(&self, h: &(impl Sleep + Diag + ?Sized), slot: usize, level: u16) {
        let put = |level| {
            self.0.with_device(|b, _| {
                b.votes[slot] = level;
                b.supply();
            });
        };
        let old = self.0.with_device(|b, _| b.votes[slot]);
        if level < old {
            put(level);
        }
        hw::wait::delay(h, us(20)).await;
        put(level);
    }
}
impl Power for Rails<'_> {
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), hw::Kind> {
        self.vote(h, rail as usize, level).await;
        Ok(())
    }
}
const PARENT: usize = 3;

struct Host<'a, M> {
    s: &'a World,
    gcc: Controller<Window<&'a M>>,
    global: Supplies,
    cc: Controller<&'a M>,
    rails: Rails<'a>,
    cx: Switch<&'a M>,
    gx: Switch<&'a M>,
    bus: Vote,
    core: Vote,
}
type Done<T = ()> = Result<T, hw::Kind>;
fn kind(e: impl hw::error::BusError) -> hw::Kind {
    e.bus_kind()
}
impl<'a, M: Mmio> Host<'a, M> {
    fn new(s: &'a World, m: &'a M) -> Self {
        Self {
            s,
            gcc: Controller::new(
                Window::new(m, GCC),
                Config::new(Block::Gcc, Inputs::default()),
            ),
            global: Supplies::default(),
            cc: Controller::new(m, Config::new(Block::Gpucc, Inputs::default())),
            rails: Rails(s),
            cx: Switch::new(m, SwitchConfig::HOLI_GPU_CX).unwrap(),
            gx: Switch::new(m, SwitchConfig::HOLI_GPU_GX).unwrap(),
            bus: Vote::new(),
            core: Vote::new(),
        }
    }
    async fn probe(&mut self) -> Done {
        let s = self.s;
        self.gcc.start(&mut self.global, s).await.map_err(kind)?;
        self.gcc.sync(&mut self.global, s).await.map_err(kind)?;
        self.cc.start(&mut self.rails, s).await.map_err(kind)?;
        self.cc.sync(&mut self.rails, s).await.map_err(kind)?;
        // The switches' probe settles them, so their parent has to be up.
        self.rails.vote(s, PARENT, PARENT_MIN).await;
        self.cx.start(s).await.map_err(kind)?;
        self.bus.level(&mut self.cx, s, 1).await.map_err(kind)?;
        self.gx.start(s).await.map_err(kind)?;
        self.down().await
    }
    /// linux: kgsl_pwrctrl_enable(), with the core rate chosen together
    /// with its gate.
    async fn up(&mut self, core_hz: u64) -> Done {
        let s = self.s;
        self.bus.level(&mut self.cx, s, 1).await.map_err(kind)?;
        self.rails.vote(s, PARENT, PARENT_MIN).await;
        self.core.level(&mut self.gx, s, 1).await.map_err(kind)?;
        let g = &mut self.global;
        self.gcc
            .set(g, s, REFERENCE, Demand::Gate)
            .await
            .map_err(kind)?;
        self.cc
            .set_inputs(Inputs {
                gpu_gpll0_div: self.gcc.rate(REFERENCE).map_err(kind)?,
                ..Inputs::default()
            })
            .map_err(kind)?;
        let p = &mut self.rails;
        for (id, demand) in [(GMU, Demand::Rate(200_000_000)), (TIMER, Demand::Gate)] {
            self.cc.set(p, s, id, demand).await.map_err(kind)?;
        }
        for id in [MEM, IFACE] {
            self.gcc.set(g, s, id, Demand::Gate).await.map_err(kind)?;
        }
        self.cc
            .set_retention(s, CORE, Retention::ON)
            .await
            .map_err(kind)?;
        self.speed(core_hz).await
    }
    async fn speed(&mut self, hz: u64) -> Done {
        self.cc
            .set(&mut self.rails, self.s, CORE, Demand::Rate(hz))
            .await
            .map_err(kind)
    }
    /// linux: kgsl_pwrctrl_disable(), a619_holi_regulator_disable_poll().
    /// Every step can be repeated, so this also ends a partial power up.
    async fn down(&mut self) -> Done {
        let s = self.s;
        if self.core.held() {
            // The shader block goes first in the real driver.
            self.gx.retain(true).map_err(kind)?;
            self.cc
                .set_retention(s, CORE, Retention::OFF)
                .await
                .map_err(kind)?;
        }
        let g = &mut self.global;
        for id in [IFACE, MEM] {
            self.gcc.set(g, s, id, Demand::Off).await.map_err(kind)?;
        }
        let off = [CORE, TIMER, GMU].map(|id| Edit {
            id,
            demand: Demand::Off,
        });
        self.cc
            .apply(&mut self.rails, s, &off)
            .await
            .map_err(kind)?;
        self.gcc
            .set(g, s, REFERENCE, Demand::Off)
            .await
            .map_err(kind)?;
        self.rails.vote(s, PARENT, PARENT_MIN).await;
        self.core.level(&mut self.gx, s, 0).await.map_err(kind)?;
        self.gx.sync(s).await.map_err(kind)?;
        self.rails.vote(s, PARENT, 0).await;
        self.bus.level(&mut self.cx, s, 0).await.map_err(kind)?;
        self.cx.sync(s).await.map_err(kind)?;
        self.cx.collapsed(s).await.map_err(kind)
    }
    /// Finish whatever was interrupted. The parent vote is still held if
    /// the core switch was moving.
    async fn recover(&mut self) -> Done {
        let s = self.s;
        if matches!(self.gcc.state(), State::Changing | State::Failed) {
            self.gcc.restore(&mut self.global, s).await.map_err(kind)?;
        }
        if matches!(self.cc.state(), State::Changing | State::Failed) {
            self.cc.restore(&mut self.rails, s).await.map_err(kind)?;
        }
        for d in [&mut self.cx, &mut self.gx] {
            if matches!(d.state(), SwitchState::Changing | SwitchState::Failed) {
                d.restore(s).await.map_err(kind)?;
            }
        }
        Ok(())
    }
}
fn clean(s: &World) {
    s.with_device(|b, _| {
        assert_eq!(b.faults, [""; 0]);
        assert_eq!(b.clocks.hazards(), []);
        assert_eq!(b.switches.violations, []);
    });
}
fn dark(s: &World) {
    clean(s);
    s.with_device(|b, _| {
        assert_eq!(b.clocks.core_hz(), 0);
        assert!(!b.switches.powered(Domain::Gx) && !b.switches.powered(Domain::Cx));
        assert_eq!(b.votes, [0; 4]);
    });
}
fn drawing(s: &World, mhz: u64) {
    clean(s);
    let now = s.now();
    s.with_device(|b, _| {
        assert!(b.clocks.core_hz().abs_diff(mhz * 1_000_000) < 1_000);
        assert_eq!(b.clocks.output_hz(GMU_ROOT), 200_000_000);
        assert!(b.switches.usable(Domain::Gx, now) && b.switches.usable(Domain::Cx, now));
        assert_eq!(b.clocks.word(CORE_GATE) & (3 << 13), 3 << 13);
    });
}
async fn cut<F: Future>(k: usize, f: F) -> Option<F::Output> {
    let mut f = pin!(f);
    let mut left = k;
    poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left == 0 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    })
    .await
}

#[test]
fn dark_to_drawing_and_back() {
    let s = Sim::new(Board::new(), DMA_BASE);
    let m = s.mmio();
    let mut host = Host::new(&s, &m);
    s.run(host.probe()).unwrap();
    dark(&s);
    for round in 0..3 {
        s.run(host.up(253_000_000)).unwrap();
        drawing(&s, 253);
        for mhz in [875, 430, 800, 355] {
            s.run(host.speed(mhz * 1_000_000)).unwrap();
            drawing(&s, mhz);
        }
        s.run(host.down()).unwrap();
        dark(&s);
        // Set by its one owner, and kept.
        assert!(host.gx.status().unwrap().retained, "{round}");
    }
}

#[test]
fn cancelled_at_every_wait() {
    let mut points = 0;
    for rising in [true, false] {
        for k in 0.. {
            let mut finished = false;
            for retry in [false, true] {
                let s = Sim::new(Board::new(), DMA_BASE);
                let m = s.mmio();
                let mut host = Host::new(&s, &m);
                s.run(host.probe()).unwrap();
                if !rising {
                    s.run(host.up(875_000_000)).unwrap();
                }
                let done = if rising {
                    s.run(cut(k, host.up(875_000_000)))
                } else {
                    s.run(cut(k, host.down()))
                };
                if let Some(r) = done {
                    r.unwrap();
                    finished = true;
                    continue;
                }
                points += 1;
                s.run(host.recover()).unwrap();
                clean(&s);
                // Go on, or turn back. Both have to work from here.
                if rising == retry {
                    s.run(host.up(565_000_000)).unwrap();
                    drawing(&s, 565);
                }
                s.run(host.down()).unwrap();
                dark(&s);
            }
            if finished {
                break;
            }
        }
    }
    println!("{points} cancelled power sequences recovered");
    assert!(points > 100, "{points}");
}

#[test]
fn removal_at_every_access() {
    let run = |plan: &Removal| {
        let s = Sim::new(Board::new(), DMA_BASE);
        let m = Faulty::new(s.mmio(), plan);
        let r = s
            .run_within(ms(1000), async {
                let mut host = Host::new(&s, &m);
                host.probe().await?;
                host.up(253_000_000).await?;
                host.speed(875_000_000).await?;
                host.down().await
            })
            .expect("hung");
        (s, r)
    };
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    dark(&s);
    let trace = s.records();
    for map in [FABIA, RCG, qcom_gdsc::regs::COMPANION] {
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    println!("power sequence {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}

/// The board has to notice the orders the vendor avoids.
#[test]
fn the_board_objects_to_wrong_orders() {
    let faults = |s: &World| s.with_device(|b, _| b.faults.clone());
    // Clock first, switch later.
    let s = Sim::new(Board::new(), DMA_BASE);
    let m = s.mmio();
    let mut host = Host::new(&s, &m);
    s.run(host.probe()).unwrap();
    s.run(host.speed(253_000_000)).unwrap();
    assert_eq!(
        faults(&s),
        [
            "core gate opened into a dead domain",
            "core clock into a dead domain"
        ]
    );
    // Switch off under a running clock, with the parent already gone.
    let s = Sim::new(Board::new(), DMA_BASE);
    let m = s.mmio();
    let mut host = Host::new(&s, &m);
    s.run(host.probe()).unwrap();
    s.run(host.up(253_000_000)).unwrap();
    s.with_device(|b, _| b.votes = [64, 64, 0, 0]);
    s.with_device(|b, _| b.supply());
    s.run(host.core.level(&mut host.gx, &s, 0)).unwrap();
    s.with_device(|b, _| {
        use qcom_gdsc_model::gpu::Violation;
        assert_eq!(
            b.switches.violations,
            [Violation::ClockRunning, Violation::Parent(0)]
        );
        assert_ne!(b.clocks.hazards(), []);
        assert_eq!(b.faults, ["core clock into a dead domain"]);
    });
}
