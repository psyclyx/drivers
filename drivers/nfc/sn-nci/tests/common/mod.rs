//! One package on an ideal adapter.
#![allow(dead_code)]
use gpio::Line;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use sn_nci::{ADDRESS, Config, Controller, Io, Pins};
use sn_nci_model::{ModelConfig, Pad, Pads, Sn};

pub(crate) const fn line(pin: Pad) -> Line<Pad> {
    Line {
        pin,
        active_low: false,
    }
}
/// Lines with or without the download request.
pub(crate) const fn pins(download: bool) -> Pins<Pad> {
    Pins {
        enable: line(Pad::Enable),
        irq: line(Pad::Irq),
        download: if download {
            Some(line(Pad::Download))
        } else {
            None
        },
    }
}
pub(crate) struct World {
    pub(crate) sim: Sim<FlatRegs>,
    pub(crate) chip: Sn,
    pub(crate) bus: SimI2c,
    pub(crate) pads: Pads,
    pub(crate) scratch: [u8; 258],
}
impl World {
    pub(crate) fn new(cfg: ModelConfig) -> Self {
        let chip = Sn::new(cfg);
        Self {
            sim: Sim::new(FlatRegs::new(0), DMA_BASE),
            bus: SimI2c::new(TargetBus::new().with(ADDRESS, chip.clone())),
            pads: chip.pads(),
            chip,
            scratch: [0; 258],
        }
    }
    /// Run one operation within ten virtual seconds.
    pub(crate) fn go<R>(
        &mut self,
        op: impl AsyncFnOnce(&mut Io<'_, SimI2c, Pads, Sim<FlatRegs>>) -> R,
    ) -> R {
        let mut io = Io {
            bus: &mut self.bus,
            gpio: &mut self.pads,
            hal: &self.sim,
            scratch: &mut self.scratch,
        };
        self.sim
            .run_within(hw::time::ms(10_000), op(&mut io))
            .expect("hung")
    }
}
/// Started controller without a download line.
pub(crate) fn started() -> (World, Controller<Pad>) {
    let mut w = World::new(ModelConfig::SN220);
    let mut c = Controller::new(Config::new(pins(false)));
    w.go(async |io| c.power_on(io).await).unwrap();
    w.go(async |io| c.start(io).await).unwrap();
    (w, c)
}
