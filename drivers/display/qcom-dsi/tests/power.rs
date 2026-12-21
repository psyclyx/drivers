//! Link retention, power collapse and recovery across posted writes.
use dsi_model::{CLIENT, LINK, bus};
use hw::{
    Mmio, Window,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit, query};
use qcom_dsi::{
    Config, Controller, Error, Fault, Invalid, Phy, PhyConfig, PhyState, PhyTimeouts, Result,
    State,
    phy::Lane,
    pll::Clocks,
    power::{Gates, Index, Power},
    regs::{
        DSI, INT_CTRL, LANE_CTRL, LANE_CTRL1, LANE_CTRL2, LANE_CTRL3, LN_DCTRL, PLL_CNTRL,
        RBUF_CTRL,
    },
};
use qcom_dsi_model::{
    PLL_OFFSET,
    power::{Fault as Injection, MISC, Model, ModelConfig, PHY},
};
use sim::{DMA_BASE, Sim, SimMmio};

const CFG: PhyConfig = PhyConfig {
    count: LINK.lanes,
    pads: dsi::link::Lanes::STRAIGHT,
    lanes: [Lane {
        tx: 5,
        rx: 7,
        config: [1, 2, 3, 4],
    }; 5],
    timing: [3; 12],
    external: false,
    timeouts: PhyTimeouts::LINUX,
};
const RATE: Clocks = Clocks {
    bit: 1_200_000_000,
    pixel: 200_000_000,
    spread: None,
};
const GATES: Gates = Gates {
    pixel: true,
    byte: true,
    phy: false,
};
const INVALID: Error = Error::Invalid(Invalid::State);
const BUSY: Error = Error::Invalid(Invalid::Busy);

fn link(index: Index) -> Sim<Model> {
    let misc = 0x80_0000 | (0x2a1 << (1 - index as u32));
    Sim::new(
        Model::new(
            bus(),
            ModelConfig {
                index,
                misc,
                ..ModelConfig::default()
            },
        ),
        DMA_BASE,
    )
}

struct Live {
    sim: Sim<Model>,
    host: Controller<SimMmio<Model>>,
    phy: Phy<Window<SimMmio<Model>>>,
    power: Power<Window<SimMmio<Model>>>,
    pll: Window<SimMmio<Model>>,
}

fn active(index: Index, continuous: bool) -> Live {
    let sim = link(index);
    let mut host = Controller::new(
        sim.mmio(),
        Config::new(dsi::Link { continuous, ..LINK }, 12, 8),
    )
    .unwrap();
    let mut phy = Phy::new(Window::new(sim.mmio(), PHY), CFG).unwrap();
    let pll = Window::new(sim.mmio(), PHY + PLL_OFFSET);
    let mut power = Power::new(Window::new(sim.mmio(), MISC), index);
    sim.run(host.stop(&sim)).unwrap();
    sim.run(phy.enable(&sim)).unwrap();
    sim.run(phy.lock(&sim, &pll, RATE)).unwrap();
    host.start(&sim).unwrap();
    host.interrupts(true).unwrap();
    power
        .gates(&sim, if continuous { Gates::NONE } else { GATES })
        .unwrap();
    sim.run(CLIENT.brightness(&mut host, &sim, 913)).unwrap();
    Live {
        sim,
        host,
        phy,
        power,
        pll,
    }
}

impl Live {
    fn sleep(&mut self) {
        let s = &self.sim;
        s.run(self.host.suspend(s, &mut self.phy, &mut self.power))
            .unwrap();
        assert_eq!(self.host.state(), State::Sleeping);
        assert_eq!(self.phy.state(), PhyState::Sleeping);
        assert_eq!(self.power.status().unwrap().gates, Gates::NONE);
        assert_eq!(s.mmio().read(LANE_CTRL) & (1 << 28), 0);
        assert_eq!(s.mmio().read(INT_CTRL), 0);
        assert_eq!(s.run(self.host.stop(s)), Err(BUSY));
    }
    fn collapse(&mut self) {
        let s = &self.sim;
        s.run(self.phy.unlock(s, &self.pll)).unwrap();
        self.host
            .collapse(s, &mut self.phy, &mut self.power)
            .unwrap();
        assert!(self.power.status().unwrap().reset_masked);
        assert_eq!(self.host.state(), State::Clamped);
        assert_eq!(self.phy.state(), PhyState::Clamped);
        assert_eq!(self.phy.disable(s), Err(BUSY));
        assert!(s.with_device(|m, _| m.collapse()));
    }
    fn stop(&mut self) {
        let s = &self.sim;
        s.run(self.host.stop(s)).unwrap();
        s.run(self.phy.unlock(s, &self.pll)).unwrap();
        self.phy.disable(s).unwrap();
    }
}

#[test]
fn both_links_preserve_adjacent_fields_events_and_panel_state() {
    for index in [Index::Dsi0, Index::Dsi1] {
        for continuous in [true, false] {
            let mut live = active(index, continuous);
            let original = live.sim.with_device(|m, _| m.misc());
            let irqs = live.sim.mmio().read(INT_CTRL);
            for collapse in [false, true] {
                live.sleep();
                if collapse {
                    live.collapse();
                    let s = &live.sim;
                    let begin = s.trace().len();
                    s.run(live.host.restore(s, &mut live.phy, &mut live.power))
                        .unwrap();
                    assert_eq!(live.phy.state(), PhyState::Sleeping);
                    assert!(!live.power.status().unwrap().reset_masked);
                    let trace = s.trace();
                    let pulse = PHY + LN_DCTRL.at(3, 0x80).offset;
                    assert_eq!(
                        query::writes(&trace[begin..], pulse)
                            .map(|(_, v)| v)
                            .collect::<Vec<_>>(),
                        [4, 5, 4]
                    );
                    assert_eq!(
                        s.run(live.host.resume(s, &mut live.phy, &mut live.power)),
                        Err(INVALID)
                    );
                    s.run(live.phy.lock(s, &live.pll, RATE)).unwrap();
                }
                let s = &live.sim;
                s.run(live.host.resume(s, &mut live.phy, &mut live.power))
                    .unwrap();
                assert_eq!(live.phy.state(), PhyState::Enabled);
                assert_eq!(live.host.state(), State::Running);
                assert_eq!(s.mmio().read(INT_CTRL), irqs);
                assert_eq!(s.mmio().read(LANE_CTRL) >> 28, u32::from(continuous));
                s.with_device(|m, _| {
                    assert_eq!(m.misc(), original);
                    assert!(!m.early() && !m.frozen());
                    assert_eq!(
                        m.phy.get(LANE_CTRL1) | m.phy.get(LANE_CTRL2) | m.phy.get(LANE_CTRL3),
                        0
                    );
                });
                let mut bytes = [0; 2];
                s.run(CLIENT.read(&mut live.host, s, 0x52, &mut bytes))
                    .unwrap();
                assert_eq!(bytes, 913u16.to_be_bytes());
                live.host.stream(s, true).unwrap();
                s.with_device(|m, _| m.host.vblank());
                assert!(s.irq_asserted());
                assert!(live.host.take_irq().unwrap().unwrap().video);
                live.host.stream(s, false).unwrap();
            }
            live.stop();
        }
    }
}

#[test]
fn cancelled_entry_reassertion_and_both_exit_holds_keep_the_original_edges() {
    let mut live = active(Index::Dsi0, false);
    let s = &live.sim;
    let start = s.now();
    assert!(
        s.run_within(us(49), live.host.suspend(s, &mut live.phy, &mut live.power))
            .is_none()
    );
    assert_eq!(live.host.state(), State::Suspending);
    assert_eq!(s.run(live.phy.unlock(s, &live.pll)), Err(BUSY));
    s.run(live.host.suspend(s, &mut live.phy, &mut live.power))
        .unwrap();
    assert_eq!(s.now().since(start), CFG.timeouts.settle);
    live.collapse();

    let s = &live.sim;
    let start = s.now();
    let offset = s.trace().len();
    assert!(
        s.run_within(us(65), live.host.restore(s, &mut live.phy, &mut live.power))
            .is_none()
    );
    assert!(live.power.status().unwrap().reset_masked);
    assert_eq!(live.host.state(), State::Restoring);
    assert!(s.with_device(|m, _| m.frozen()));
    s.run(live.host.restore(s, &mut live.phy, &mut live.power))
        .unwrap();
    assert_eq!(s.now().since(start), CFG.timeouts.settle);
    assert_eq!(
        query::count_writes(&s.trace()[offset..], PHY + LANE_CTRL1.offset),
        1
    );
    s.run(live.phy.lock(s, &live.pll, RATE)).unwrap();

    let offset = s.trace().len();
    let start = s.now();
    for (cut, level) in [(400, 31), (599, 31), (2, 0), (98, 0)] {
        assert!(
            s.run_within(us(cut), live.host.resume(s, &mut live.phy, &mut live.power))
                .is_none()
        );
        assert_eq!(live.host.state(), State::Waking);
        assert_eq!(s.with_device(|m, _| m.phy.get(LANE_CTRL2)), level);
        assert_eq!(s.run(live.phy.unlock(s, &live.pll)), Err(BUSY));
        assert_eq!(s.run(live.host.stop(s)), Err(BUSY));
        assert_eq!(live.power.status().unwrap().gates, Gates::NONE);
    }
    s.run(live.host.resume(s, &mut live.phy, &mut live.power))
        .unwrap();
    assert_eq!(
        s.now().since(start),
        CFG.timeouts.wake + CFG.timeouts.settle
    );
    let trace = s.trace();
    for (r, values) in [
        (LANE_CTRL2, [31, 0]),
        (LANE_CTRL3, [31, 0]),
        (RBUF_CTRL, [0, 1]),
    ] {
        assert_eq!(
            query::writes(&trace[offset..], PHY + r.offset)
                .map(|(_, v)| v)
                .collect::<Vec<_>>(),
            values
        );
    }
    live.stop();
}

#[test]
fn posted_gate_reset_and_release_failures_require_retry() {
    let mut live = active(Index::Dsi1, false);
    let s = &live.sim;
    s.with_device(|m, _| m.inject(Injection::Ignore(MISC)));
    let lost = Err(Error::Device(Fault::Power(0)));
    assert_eq!(
        s.run(live.host.suspend(s, &mut live.phy, &mut live.power)),
        lost
    );
    assert_eq!(live.host.state(), State::Suspending);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(live.host.suspend(s, &mut live.phy, &mut live.power))
        .unwrap();
    s.run(live.phy.unlock(s, &live.pll)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Ignore(MISC)));
    assert_eq!(live.host.collapse(s, &mut live.phy, &mut live.power), lost);
    assert!(!s.with_device(|m, _| m.collapse()));
    assert_eq!(live.host.state(), State::Clamping);
    s.with_device(|m, _| m.inject(Injection::Recover));
    live.host
        .collapse(s, &mut live.phy, &mut live.power)
        .unwrap();
    assert!(s.with_device(|m, _| m.collapse()));
    s.with_device(|m, _| m.inject(Injection::Ignore(MISC)));
    assert_eq!(
        s.run(live.host.restore(s, &mut live.phy, &mut live.power)),
        lost
    );
    assert!(s.with_device(|m, _| m.frozen()));
    let release = LN_DCTRL.at(3, 0x80).offset;
    s.with_device(|m, _| m.inject(Injection::Ignore(PHY + release)));
    assert_eq!(
        s.run(live.host.restore(s, &mut live.phy, &mut live.power)),
        Err(Error::Device(Fault::Power(release as u32)))
    );
    assert!(s.with_device(|m, _| m.frozen()));
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(live.host.restore(s, &mut live.phy, &mut live.power))
        .unwrap();
    s.with_device(|m, _| assert!(!m.early() && !m.frozen()));
    s.run(live.phy.lock(s, &live.pll, RATE)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Ignore(MISC)));
    assert_eq!(
        s.run(live.host.resume(s, &mut live.phy, &mut live.power)),
        lost
    );
    let begin = s.now();
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(live.host.resume(s, &mut live.phy, &mut live.power))
        .unwrap();
    assert_eq!(s.now(), begin);
    live.stop();
}

#[test]
fn failed_or_cancelled_wake_can_be_drained_to_a_cold_start() {
    for fault in [true, false] {
        let mut live = active(Index::Dsi0, true);
        live.sleep();
        let s = &live.sim;
        let start = s.now();
        if fault {
            s.with_device(|m, _| m.inject(Injection::Ignore(PHY + LANE_CTRL2.offset)));
            assert!(matches!(
                s.run(live.host.resume(s, &mut live.phy, &mut live.power)),
                Err(Error::Device(Fault::Power(_)))
            ));
            s.with_device(|m, _| m.inject(Injection::Recover));
        } else {
            assert!(
                s.run_within(us(500), live.host.resume(s, &mut live.phy, &mut live.power))
                    .is_none()
            );
        }
        let mut sibling = Power::new(Window::new(s.mmio(), MISC), Index::Dsi1);
        assert_eq!(
            s.run(live.host.abort_sleep(s, &mut live.phy, &mut sibling)),
            Err(Error::Invalid(Invalid::Link))
        );
        assert!(
            s.run_within(
                us(250),
                live.host.abort_sleep(s, &mut live.phy, &mut live.power)
            )
            .is_none()
        );
        assert_eq!(s.with_device(|m, _| m.phy.get(PLL_CNTRL)), 1);
        s.run(live.host.abort_sleep(s, &mut live.phy, &mut live.power))
            .unwrap();
        let settle = if fault { us(0) } else { CFG.timeouts.settle };
        assert_eq!(
            s.now().since(start),
            CFG.timeouts.wake + settle + live.host.config().timeouts.reset
        );
        assert_eq!(live.host.state(), State::Stopped);
        live.stop();
        let s = &live.sim;
        s.run(live.phy.enable(s)).unwrap();
        s.run(live.phy.lock(s, &live.pll, RATE)).unwrap();
        live.host.start(s).unwrap();
        live.stop();
    }
}

fn sweep(plan: &Removal) -> (Sim<Model>, Result<()>) {
    let s = link(Index::Dsi0);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut host = Controller::new(
                &m,
                Config::new(
                    dsi::Link {
                        continuous: false,
                        ..LINK
                    },
                    12,
                    8,
                ),
            )?;
            let mut phy = Phy::new(Window::new(&m, PHY), CFG)?;
            let pll = Window::new(&m, PHY + PLL_OFFSET);
            let mut power = Power::new(Window::new(&m, MISC), Index::Dsi0);
            host.stop(&s).await?;
            phy.enable(&s).await?;
            phy.lock(&s, &pll, RATE).await?;
            host.start(&s)?;
            power.gates(&s, Gates::LINUX)?;
            host.suspend(&s, &mut phy, &mut power).await?;
            phy.unlock(&s, &pll).await?;
            host.collapse(&s, &mut phy, &mut power)?;
            assert!(s.with_device(|d, _| d.collapse()));
            host.restore(&s, &mut phy, &mut power).await?;
            phy.lock(&s, &pll, RATE).await?;
            host.resume(&s, &mut phy, &mut power).await?;
            host.stop(&s).await?;
            phy.unlock(&s, &pll).await?;
            phy.disable(&s)
        })
        .expect("hung");
    (s, r)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = sweep(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, DSI).count(), 0);
    assert_eq!(audit::sync(&trace, DSI).count(), 0);
    println!("{} link retention accesses", plan.accesses());
    for k in 0..plan.accesses() {
        let removed = Removal::after(k);
        assert_eq!(sweep(&removed).1, Err(Error::Gone), "k={k}");
    }
}

#[test]
fn futures() {
    use hw::testing::{ZeroMmio, assert_send};
    let h = &hw::NopHal;
    let mut host = Controller::new(ZeroMmio, Config::new(LINK, 12, 8)).unwrap();
    let mut phy = Phy::new(ZeroMmio, CFG).unwrap();
    let mut power = Power::new(ZeroMmio, Index::Dsi0);
    {
        let f = host.suspend(h, &mut phy, &mut power);
        assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = host.restore(h, &mut phy, &mut power);
        assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = host.resume(h, &mut phy, &mut power);
        assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = host.abort_sleep(h, &mut phy, &mut power);
        assert_send(&f);
        println!("abort_sleep {}", size_of_val(&f));
    }
}
