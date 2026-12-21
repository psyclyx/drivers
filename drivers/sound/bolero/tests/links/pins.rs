//! Synthetic local wake and LPI pad groups for both SoundWire hosts.
use lpass_clock::{Clocks, Mask};
use lpass_lpi::{
    Config, Controller, Direction, Pad, Pull, Setting, Settings, Slew,
    codec::{Group, Mode, Profiles, Wake},
    regs::LPI,
};
use lpass_lpi_model::{Model, ModelConfig};
use probe::audit;
use qcom_tlmm::{Controller as Tlmm, Pin, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim, SimMmio};

const PAD: Pad = Pad {
    slot: 0,
    functions: 3,
    slew: Some(Slew::Local(10)),
};
const PADS: [Pad; 4] = [
    PAD,
    Pad { slot: 2, ..PAD },
    Pad { slot: 4, ..PAD },
    Pad { slot: 6, ..PAD },
];
const fn profile(start: u8, active: bool) -> [Setting; 2] {
    let settings = Settings {
        mux: active as u8,
        drive_ma: if active { 6 } else { 2 },
        direction: Direction::Input,
        pull: if active { Pull::None } else { Pull::Down },
        slew: Some(1),
    };
    [
        Setting {
            pin: start,
            settings,
        },
        Setting {
            pin: start + 1,
            settings,
        },
    ]
}
const TX: Profiles<'static, 2> = Profiles {
    active: &profile(0, true),
    sleep: &profile(0, false),
    alternate: None,
};
const RX: Profiles<'static, 2> = Profiles {
    active: &profile(2, true),
    sleep: &profile(2, false),
    alternate: None,
};

pub(super) struct Groups {
    island: Sim<Model>,
    control: Sim<TlmmModel>,
    pads: Controller<'static, SimMmio<Model>>,
    gate: Tlmm<SimMmio<TlmmModel>>,
    capture: Group<'static, Pin, 2, 2>,
    receive: Group<'static, Pin, 2, 1>,
    lines: [Pin; 3],
}

impl Groups {
    pub(super) fn start(vote: &impl Clocks) -> Self {
        assert!(vote.requested().contains(Mask::AUDIO));
        let island = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
        let control = Sim::new(TlmmModel::default(), DMA_BASE);
        let mut pads = Controller::new(island.mmio(), None, Config::new(&PADS)).unwrap();
        let mut gate = Tlmm::new(control.mmio());
        let lines = [22, 23, 24].map(|n| Pin::new(n).unwrap());
        let [a, b, r] = lines;
        pads.start(&island).unwrap();
        gate.wake_checked(r, true).unwrap();
        let capture =
            Group::bind(&pads, TX, Wake::Sleep, [a, b], |p| gate.wake_enabled(p)).unwrap();
        let mut receive =
            Group::bind(&pads, RX, Wake::Disabled, [r], |p| gate.wake_enabled(p)).unwrap();
        receive
            .sync(&mut pads, |p, on| gate.wake_checked(p, on))
            .unwrap();
        assert!(!gate.wake_enabled(r).unwrap());
        Self {
            island,
            control,
            pads,
            gate,
            capture,
            receive,
            lines,
        }
    }
    pub(super) fn tx(&mut self, vote: &impl Clocks, active: bool) {
        assert!(vote.requested().contains(Mask::AUDIO));
        let mode = if active { Mode::Active } else { Mode::Sleep };
        self.capture
            .vote(
                &mut self.pads,
                |p, on| self.gate.wake_checked(p, on),
                0,
                mode,
            )
            .unwrap();
        for i in 0..2 {
            assert_eq!(self.gate.wake_enabled(self.lines[i]), Ok(!active));
            assert_eq!(
                self.pads.save(i as u8).unwrap().settings().mux,
                u8::from(active)
            );
        }
    }
    pub(super) fn rx(&mut self, vote: &impl Clocks, active: bool) {
        assert!(vote.requested().contains(Mask::AUDIO));
        let mode = if active { Mode::Active } else { Mode::Sleep };
        self.receive
            .vote(
                &mut self.pads,
                |p, on| self.gate.wake_checked(p, on),
                0,
                mode,
            )
            .unwrap();
        assert!(!self.gate.wake_enabled(self.lines[2]).unwrap());
        for i in 2..4 {
            assert_eq!(self.pads.save(i).unwrap().settings().mux, u8::from(active));
        }
    }
    pub(super) fn wake_enabled(&self) -> bool {
        let [a, b, r] = self.lines;
        self.gate.wake_enabled(a).unwrap()
            && self.gate.wake_enabled(b).unwrap()
            && !self.gate.wake_enabled(r).unwrap()
    }
    pub(super) fn offline(&mut self) {
        self.capture.offline();
        self.receive.offline();
        self.pads.offline(&self.island);
        self.island.with_device(|m, _| m.power(false));
    }
    pub(super) fn online(&mut self, vote: &impl Clocks) {
        assert!(vote.requested().contains(Mask::AUDIO));
        self.island.with_device(|m, _| m.power(true));
        self.island
            .run(self.pads.resume(&self.island, &[]))
            .unwrap();
        self.capture
            .sync(&mut self.pads, |p, on| self.gate.wake_checked(p, on))
            .unwrap();
        self.receive
            .sync(&mut self.pads, |p, on| self.gate.wake_checked(p, on))
            .unwrap();
        for i in 0..4 {
            assert_eq!(self.pads.save(i).unwrap().settings().mux, 1);
        }
    }
    /// Run a synthetic auxiliary route under an independent one-wire
    /// boost amplifier, using the same TLMM block as the wake lines.
    pub(super) fn speaker(&mut self, mut render: impl FnMut()) {
        use gpio::Line;
        use i2c_model::{Indexed, SimI2c, TargetBus};
        use sia8109::{Controller as Amp, Mode as Pulse, Pins, Scene};
        use sia8109_model::{Amplifier, CONFIG, target};
        let pin = Pin::new(29).unwrap();
        let pins = Pins {
            owi: Line {
                pin,
                active_low: false,
            },
            enable: None,
        };
        pins.owi.output_checked(&mut self.gate, false).unwrap();
        let mut bus = SimI2c::new(TargetBus::new().with(CONFIG.addr, target()));
        let mut amp = Amp::new(CONFIG).unwrap();
        let mode = Pulse::new(3).unwrap();
        let io = &self.control;
        let mut gpio = gpio::output::Checked(&mut self.gate);
        for lose_power in [true, false] {
            io.run(amp.start(&mut gpio, &mut bus, io, pins, mode, Scene::Playback))
                .unwrap();
            assert_eq!(pins.owi.read(&gpio), Ok(true));
            // A changed profile must keep the upstream source muted.
            if lose_power {
                bus.bus
                    .target_mut::<Indexed<Amplifier>>(CONFIG.addr)
                    .unwrap()
                    .device
                    .regs[0] ^= 1;
                assert_eq!(
                    io.run(amp.verify(&mut bus, io)),
                    Err(sia8109::Error::Device(sia8109::Fault::Readback(0)))
                );
            } else {
                io.run(amp.verify(&mut bus, io)).unwrap();
                render();
            }
            io.run(amp.stop(&mut gpio, io, pins)).unwrap();
            assert_eq!(pins.owi.read(&gpio), Ok(false));
        }
    }
    pub(super) fn stop(mut self, vote: &impl Clocks) {
        assert!(vote.requested().contains(Mask::AUDIO));
        self.capture
            .release(&mut self.pads, |p, on| self.gate.wake_checked(p, on))
            .unwrap();
        self.receive
            .release(&mut self.pads, |p, on| self.gate.wake_checked(p, on))
            .unwrap();
        assert_eq!(
            self.lines.map(|p| self.gate.wake_enabled(p).unwrap()),
            [false, false, true]
        );
        self.pads.stop(&self.island, &[]).unwrap();
        for (trace, map) in [(self.island.records(), LPI), (self.control.records(), TLMM)] {
            assert_eq!(audit::fences(&trace, map).count(), 0);
            assert_eq!(audit::sync(&trace, map).count(), 0);
        }
    }
}
