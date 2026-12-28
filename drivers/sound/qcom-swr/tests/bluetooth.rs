//! The Bluetooth link of codec 2.8 parts. Its wrapper has no registers
//! of its own, only votes, pads and two clocks around the manager.
//! linux: lpass-bt-swr.c lpass_bt_swrm_clock and lpass_bt_swr_ssr_enable.
mod common;
use common::{config, id, node};
use hw::Window;
use lpass_clock::{Clock as Gate, Clocks, Manager, Mask};
use lpass_clock_model::{Model as Votes, ModelConfig as VoteConfig};
use lpass_lpi::{
    Config as PadConfig, Controller as Island, Direction, Pad, Pull, Setting, Settings, Slew,
    codec::{Group, Mode, Profiles, Wake},
};
use lpass_lpi_model::{Model as Pads, ModelConfig as PadModel};
use qcom_swr::{
    Clock, Config, Controller, Cpu, Version,
    regs::{self, Params},
};
use qcom_swr_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};
use soundwire::{Bank, Bus};

const HARDWARE: Mask = Mask::MACRO.with(Mask::AUDIO);
const LINK: Mask = HARDWARE.with(Mask::BT_SWR).with(Mask::BT_SWR_2X);
const PAD: Pad = Pad {
    slot: 19,
    functions: 0b1111,
    slew: Some(Slew::Local(11)),
};
const PADS: [Pad; 2] = [PAD, Pad { slot: 20, ..PAD }];
const fn pin(pin: u8, pull: Pull) -> Setting {
    Setting {
        pin,
        settings: Settings {
            mux: 3,
            drive_ma: 2,
            direction: Direction::Input,
            pull,
            slew: Some(1),
        },
    }
}
const PROFILES: Profiles<'static, 2> = Profiles {
    active: &[pin(0, Pull::None), pin(1, Pull::Keeper)],
    sleep: &[pin(0, Pull::Down), pin(1, Pull::Down)],
    alternate: None,
};

/// The duties of the wrapper, on the drivers of its parts.
struct Wrapper {
    manager: Manager<1>,
    votes: Votes,
    island: Sim<Pads>,
    pads: Island<'static, SimMmio<Pads>>,
    group: Group<'static, u8, 2, 0>,
}
impl Wrapper {
    fn new() -> Self {
        let island = Sim::new(Pads::new(PadModel::default()), DMA_BASE);
        let mut pads = Island::new(island.mmio(), None, PadConfig::new(&PADS)).unwrap();
        pads.start(&island).unwrap();
        let group = Group::bind(&pads, PROFILES, Wake::Disabled, [], |_| {
            Ok::<_, lpass_lpi::Error>(false)
        })
        .unwrap();
        Self {
            manager: Manager::new(),
            votes: Votes::new(VoteConfig::default()),
            island,
            pads,
            group,
        }
    }
    fn vote(&mut self, mask: Mask) {
        let mut port = self.manager.port(&mut self.votes, 0).unwrap();
        self.island.run(port.request(&self.island, mask)).unwrap();
    }
    fn select(&mut self, mode: Mode) {
        self.group
            .vote(
                &mut self.pads,
                |_, _| Ok::<_, lpass_lpi::Error>(()),
                0,
                mode,
            )
            .unwrap();
    }
    fn pulls(&self) -> [Pull; 2] {
        [0, 1].map(|p| self.pads.save(p).unwrap().settings().pull)
    }
    /// The pads need the hardware votes and must be ready before the clock.
    fn enable(&mut self) {
        self.vote(HARDWARE);
        self.select(Mode::Active);
        assert!(!self.votes.active.contains(Mask::BT_SWR));
        self.vote(LINK);
        assert_eq!(self.pulls(), [Pull::None, Pull::Keeper]);
    }
    fn disable(&mut self) {
        self.vote(HARDWARE);
        self.select(Mode::Sleep);
        assert_eq!(self.pulls(), [Pull::Down, Pull::Down]);
        self.vote(Mask::NONE);
    }
}

fn link() -> (Sim<Model>, Controller<Window<SimMmio<Model>>, 8>) {
    let mut model = Model::new(ModelConfig {
        revision: Version::V2p0 as u32,
        cpu: Cpu::Environment,
        params: ModelConfig::default()
            .params
            .with(Params::DOUT_PORTS, 7)
            .with(Params::DIN_PORTS, 0),
        ..ModelConfig::default()
    });
    model.attach(node(1));
    let s = Sim::new(model, DMA_BASE);
    let cfg = Config {
        clock: Clock::Mhz12p288,
        cpu: Cpu::Environment,
        devices: 1,
        ports: 7,
        self_sync: true,
        ..config()
    };
    let c = Controller::new(Window::new(s.mmio(), 0), None, cfg).unwrap();
    (s, c)
}

#[test]
fn votes_then_pads_then_clocks_then_link() {
    let mut wrapper = Wrapper::new();
    let (s, mut c) = link();
    wrapper.enable();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(regs::SELF_GENERATE_FRAME_SYNC), 1);
        assert_eq!(m.value(regs::frame(Bank::Zero)), 0x002f_0018);
    });
    let d = s.run(c.discover(&s, id())).unwrap();
    s.run(c.write(&s, d.number, 0x3030, 0x64)).unwrap();
    // An idle link stops before its clocks.
    s.run(c.suspend(&s)).unwrap();
    s.with_device(|m, _| assert!(!m.link()));
    wrapper.disable();
    wrapper.enable();
    s.run(c.resume(&s)).unwrap();
    assert_eq!(s.run(c.read(&s, d.number, 0x3030)), Ok(0x64));
    s.run(c.stop(&s)).unwrap();
    wrapper.disable();
    let rise = [Gate::Macro, Gate::Audio, Gate::BtSwr, Gate::BtSwr2x];
    let mut cycle: Vec<_> = rise.iter().map(|c| (*c, true)).collect();
    cycle.extend(rise.iter().rev().map(|c| (*c, false)));
    assert_eq!(wrapper.votes.requests, cycle.repeat(2));
}

#[test]
fn subsystem_restart_brings_clocks_pads_and_link_back() {
    let mut wrapper = Wrapper::new();
    let (s, mut c) = link();
    wrapper.enable();
    s.run(c.start(&s)).unwrap();
    s.run(c.discover(&s, id())).unwrap();
    // The audio subsystem and all votes are gone.
    c.offline(&s);
    wrapper.group.offline();
    wrapper.pads.offline(&wrapper.island);
    wrapper.votes.restart();
    wrapper.manager.reset(&wrapper.island);
    wrapper.island.with_device(|m, _| {
        m.power(false);
        m.power(true);
    });
    // Votes first, then the pads, then the clocks.
    wrapper.vote(HARDWARE);
    wrapper
        .island
        .run(wrapper.pads.resume(&wrapper.island, &[]))
        .unwrap();
    wrapper
        .group
        .sync(&mut wrapper.pads, |_, _| Ok::<_, lpass_lpi::Error>(()))
        .unwrap();
    assert_eq!(wrapper.pulls(), [Pull::None, Pull::Keeper]);
    wrapper.vote(LINK);
    s.run(c.start(&s)).unwrap();
    let d = s.run(c.discover(&s, id())).unwrap();
    s.run(c.write(&s, d.number, 0x3030, 1)).unwrap();
    s.run(c.stop(&s)).unwrap();
    wrapper.disable();
    assert_eq!(wrapper.votes.active, Mask::NONE);
}
