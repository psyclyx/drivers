//! Synthetic staged C-PHY and link pairing for the RAW10 captures.
use camera_ctrl::sensor::Mode;
use exynos_csiphy::{Companion, TrioSetup, TrioTuning, Trios};
use exynos_csiphy_model::{BIAS, ModelConfig as PadConfig, PhyModel, STRIDE, SYSREG, TrioRole};
use exynos_csis::{Config, Controller, Revision, Stream};
use exynos_csis_model::{CsisModel, ModelConfig};
use hw::{Window, time::us};
use sim::{DMA_BASE, Sim, SimMmio};

type Registers = Window<SimMmio<PhyModel>>;
type Domain = Trios<Registers, Registers, Registers, fn(bool) -> Result<(), i32>, 2>;
type Receiver = Controller<SimMmio<CsisModel>>;

pub(super) struct Ports {
    pads: Sim<PhyModel>,
    domain: Domain,
    // In paired mode the primary link stays active with the
    // smaller geometry. Only its companion delivers the image.
    other: Option<(Sim<CsisModel>, Receiver)>,
}

impl Ports {
    pub(super) fn prepare(mode: Mode, paired: bool) -> Self {
        let pads = Sim::new(
            PhyModel::new(PadConfig {
                settle: us(0),
                ..PadConfig::default()
            }),
            DMA_BASE,
        );
        let mut domain = Domain::new(
            [
                (Window::new(pads.mmio(), 0), 5),
                (Window::new(pads.mmio(), STRIDE), 9),
            ],
            Window::new(pads.mmio(), BIAS),
            Window::new(pads.mmio(), SYSREG),
            |_| Ok(()),
            [9, 7, 4, 3, 5, 8],
        )
        .unwrap();
        let tuning = TrioTuning {
            general: 0x215,
            analog: [5, 8, 11, 14, 17, 21, 24, 27],
            timing: [12, 34],
            framing: [16, 1, 13],
            recovery: 8,
        };
        let setup = TrioSetup {
            clock: 0x404,
            tuning,
            companion: paired.then_some(Companion {
                port: 1,
                tuning: TrioTuning {
                    general: 0x217,
                    ..tuning
                },
                settle: us(337),
            }),
        };
        domain.prepare(&pads, 0, mode.link, &setup).unwrap();
        let other = paired.then(|| {
            let rx = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
            let main = mode.layout(0, true).unwrap();
            let mut aux = mode.layout(1, true).unwrap();
            aux.rows = 1;
            let cfg = Config::new(Revision::V80, mode.link)
                .output(0, Stream::packets(main).unwrap())
                .unwrap()
                .output(1, Stream::packets(aux).unwrap())
                .unwrap();
            let receiver = Controller::new(rx.mmio(), cfg).unwrap();
            (rx, receiver)
        });
        Self {
            pads,
            domain,
            other,
        }
    }

    pub(super) fn start(&mut self, rx: &Sim<CsisModel>, sink: &mut Receiver) {
        let pads = &self.pads;
        if self.other.is_some() {
            self.domain.enable_pair(pads, 0).unwrap();
        }
        rx.run(sink.start(rx)).unwrap();
        if let Some((primary, link)) = &mut self.other {
            let edge = pads.now();
            pads.run(self.domain.lock(pads, 0)).unwrap();
            assert_eq!(pads.now(), edge + us(337));
            primary.run(link.start(primary)).unwrap();
            assert_ne!(
                link.active(primary, 0).unwrap().size,
                sink.active(rx, 0).unwrap().size
            );
        }
        self.domain.enable(pads, 0).unwrap();
        pads.with_device(|m, cx| {
            assert!(m.trio_ready(cx.now(), 0, 5, TrioRole::Primary));
            assert_eq!(
                m.trio_ready(cx.now(), 1, 9, TrioRole::Companion),
                self.other.is_some()
            );
        });
    }
    pub(super) fn stop(mut self) {
        if let Some((primary, mut link)) = self.other {
            assert_eq!(link.frame_count(&primary, 0), Ok(0));
            primary.run(link.stop(&primary)).unwrap();
        }
        self.pads.run(self.domain.stop(&self.pads, 0)).unwrap();
        assert_eq!(self.domain.active(), 0);
    }
}
