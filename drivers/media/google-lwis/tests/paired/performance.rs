//! Synthetic QoS owners with physical clock, BTS and ACPM providers.
//! The model has two frequency domains per plugin instance.
use clock::{Demand, Manager, Provider};
use exynos_bts::{
    Governor,
    vote::{Client, Fabric, Topology},
};
use exynos_cmu::{
    Clock, Cmu, Config, Controller,
    id::{CIS_CLK0 as MCLK, GATE_DFTMUX_CMU_CIS_CLK0 as GATE},
};
use exynos_cmu_model::{Model, banks};
use google_lwis::platform::{
    clocks::{Clocks as Rates, Rate},
    dpm::{Bandwidth, Dpm, Family, Profile, Service, Setting, Startup, Vote},
};
use gs_acpm::{Channel, Kind as ChannelKind};
use gs_acpm_model::{Firmware, bind};
use gs_dvfs::{
    Controller as Domain,
    clocks::{Clocks, Output},
};
use gs_dvfs_model::{Injection, Plugin, domain};
use hw::{Diag, Kind, Sleep, Window};
use interconnect::{Path, Traffic};
use sim::{DMA_BASE, Sim, SimMmio};

type Peer = Firmware<Plugin>;
type Hardware = Sim<Peer>;
type Port<'a> = Channel<'a, SimMmio<Peer>, Window<SimMmio<Peer>>, Hardware, 4>;

fn peer() -> Hardware {
    let mut fw = Peer::new(Plugin::default());
    fw.add(2, ChannelKind::Queue, 8, 4, true);
    Sim::new(fw, DMA_BASE)
}

const CAMERA: u16 = 2;
const MANAGER: u16 = 9;
const BLOCK: u16 = 13;
const DIRECT: u32 = 1;
const SHAPER: u32 = 2;
const INPUT_HZ: u32 = 24_000_000;
// Synthetic reservations represent the operating class. They are
// independent of how few pixels the test needs to transfer.
const RECORD: Bandwidth = Bandwidth {
    read: 100_000,
    write: 5_700_000,
    peak: 0,
    realtime: 3_600_000,
};
const REPLAY: Bandwidth = Bandwidth {
    read: 2_500_000,
    write: 0,
    peak: 0,
    realtime: 0,
};

struct Resources<'a, 'd> {
    camera: Clocks<'a, 'd, 'static>,
    camera_fw: Port<'a>,
    memory: Clocks<'a, 'd, 'static>,
    memory_fw: Port<'a>,
    votes: Manager<u8, 4>,
    bts: Governor<'static, u8, 1>,
}

impl Service for Resources<'_, '_> {
    type Error = Kind;
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        owner: u16,
        vote: Vote,
    ) -> Result<(), Kind> {
        match (owner, vote) {
            (CAMERA, Vote::Minimum(family @ (Family::Cam | Family::IntCam), khz)) => self
                .camera
                .request(
                    &mut self.camera_fw,
                    h,
                    u8::from(family == Family::IntCam),
                    Demand::from_khz(khz.unwrap_or_default()),
                )
                .await
                .map_err(|e| e.kind()),
            (MANAGER, Vote::Minimum(family @ (Family::Mif | Family::Int), khz)) => self
                .votes
                .port(&mut self.memory, DIRECT)
                .request(
                    &mut self.memory_fw,
                    h,
                    u8::from(family == Family::Int),
                    Demand::from_khz(khz.unwrap_or_default()),
                )
                .await
                .map_err(|e| e.kind()),
            (CAMERA, Vote::Bandwidth(BLOCK, bw)) => self
                .bts
                .port(&mut self.votes.port(&mut self.memory, SHAPER), 0)
                .request(&mut self.memory_fw, h, bw.traffic())
                .await
                .map_err(|e| e.kind()),
            _ => Err(Kind::Invalid),
        }
    }
}

pub(super) struct Active<'a, 'd> {
    h: &'a Hardware,
    resources: Resources<'a, 'd>,
    cmu: Controller<'a, Window<SimMmio<Model>>>,
    rates: Rates<'static, Clock>,
    client: Dpm<'a>,
}

impl Active<'_, '_> {
    pub(super) fn input_hz(&self) -> u32 {
        assert!(self.cmu.channel(GATE).unwrap().requested);
        self.rates.verify_primary(|id| self.cmu.rate(id)).unwrap()
    }

    fn memory_khz(&self) -> [u32; 2] {
        self.h.with_device(|m, _| m.service.running)
    }

    fn traffic(&mut self, bw: Bandwidth) -> google_lwis::Result<()> {
        self.h.run(self.client.update(
            &mut self.resources,
            self.h,
            &[Setting::Traffic {
                block: None,
                bandwidth: bw,
            }],
        ))
    }

    fn capture(&mut self) {
        let h = self.h;
        let mut manager = Dpm::new(
            &mut [],
            Profile {
                owner: MANAGER,
                manager: true,
                startup: Startup::Deferred,
                blocks: &[],
            },
        )
        .unwrap();
        h.run(manager.start(&mut self.resources, h)).unwrap();
        h.run(manager.update(
            &mut self.resources,
            h,
            &[
                Setting::Frequency {
                    family: Family::Mif,
                    hz: 1_100_000_000,
                },
                Setting::Frequency {
                    family: Family::Int,
                    hz: 400_000_000,
                },
            ],
        ))
        .unwrap();
        assert_eq!(self.memory_khz(), [1_500_000, 750_000]);

        h.run(self.client.start(&mut self.resources, h)).unwrap();
        h.run(self.client.update(
            &mut self.resources,
            h,
            &[
                Setting::Frequency {
                    family: Family::Cam,
                    hz: 700_000_000,
                },
                Setting::Frequency {
                    family: Family::IntCam,
                    hz: 400_000_000,
                },
            ],
        ))
        .unwrap();
        self.traffic(RECORD).unwrap();
        assert_eq!(self.memory_khz(), [1_500_000, 750_000]);
        assert_eq!(
            self.resources.bts.bandwidth(0),
            Some(Traffic::kbps(100_000, 5_700_000, 1_425_000, 3_600_000))
        );
        // Release the manager's boot floors while DMA still owns
        // independent memory and interconnect minima.
        h.run(manager.stop(&mut self.resources, h)).unwrap();
        assert_eq!(self.resources.votes.requested(DIRECT, 0), Demand::Off);
        assert_eq!(self.resources.bts.plan().mif, 562_500);
        assert_eq!(self.resources.bts.plan().internal, 548_076);
        assert_eq!(self.memory_khz(), [1_000_000, 750_000]);
    }

    /// Retire the camera oscillator after stopping the sensor. Capture
    /// and replay use separate traffic classes on the same bus port.
    pub(super) fn replay(&mut self) {
        let h = self.h;
        h.run(self.cmu.request(&mut (), h, GATE, Demand::Off))
            .unwrap();
        h.run(self.rates.stop(&mut self.cmu, &mut (), h)).unwrap();
        assert!(!self.cmu.channel(GATE).unwrap().requested);
        self.cmu.stop(h).unwrap();
        h.with_device(|m, _| {
            m.service
                .inject(Injection::RejectAt(m.service.log.len() + 1, 1));
        });
        assert!(self.traffic(REPLAY).is_err());
        // INT accepted the lower demand but MIF rejected its change.
        assert_eq!(self.memory_khz(), [1_000_000, 375_000]);
        assert_eq!(self.resources.votes.pending(), Some(0));
        assert!(self.resources.bts.pending().is_some());
        assert_eq!(
            self.client.pending(),
            Some(Vote::Bandwidth(BLOCK, RECORD.effective()))
        );
        // Restore in dependency order, keeping the committed WDMA
        // request until every component accepts the replacement.
        let r = &mut self.resources;
        h.run(r.votes.recover(&mut r.memory, &mut r.memory_fw, h))
            .unwrap();
        h.run(r.bts.restore(
            &mut r.votes.port(&mut r.memory, SHAPER),
            &mut r.memory_fw,
            h,
        ))
        .unwrap();
        h.run(self.client.recover(r, h)).unwrap();
        assert_eq!(r.bts.bandwidth(0), Some(RECORD.traffic()));
        assert_eq!(self.memory_khz(), [1_000_000, 750_000]);
        self.traffic(REPLAY).unwrap();
        assert_eq!(
            self.resources.bts.bandwidth(0),
            Some(Traffic::kbps(2_500_000, 0, 625_000, 0))
        );
        assert_eq!(self.memory_khz(), [500_000, 375_000]);
    }

    fn finish(&mut self) {
        let r = &mut self.resources;
        let h = self.h;
        h.run(self.client.stop(r, h)).unwrap();
        assert_eq!(r.bts.bandwidth(0), Some(Traffic::OFF));
        h.run(r.bts.stop(
            &mut r.votes.port(&mut r.memory, SHAPER),
            &mut r.memory_fw,
            h,
        ))
        .unwrap();
        assert_eq!(r.votes.demand(0), Demand::Off);
        assert_eq!(r.votes.demand(1), Demand::Off);
    }
}

pub(super) fn powered(run: impl FnOnce(&mut Active<'_, '_>)) {
    let cis = Sim::new(Model::default(), DMA_BASE);
    let windows = banks(&cis, [Cmu::Top]);
    let mut cmu = Controller::new(
        &windows,
        Config {
            oscillator: INPUT_HZ,
            ..Config::LINUX
        },
    )
    .unwrap();
    cmu.start(&cis).unwrap();
    let mut rates = Rates::new(&[MCLK]).unwrap();
    cis.run(rates.update(
        &mut cmu,
        &mut (),
        &cis,
        &[Rate {
            index: 0,
            hz: INPUT_HZ,
        }],
    ))
    .unwrap();
    assert_eq!(rates.verify_primary(|id| cmu.rate(id)), Ok(INPUT_HZ));
    cis.run(cmu.request(&mut (), &cis, GATE, Demand::Gate))
        .unwrap();

    let h = peer();
    let cam = peer();
    let mut mb = bind(h.mmio(), gs_acpm_model::CONFIG).unwrap();
    let mut cb = bind(cam.mmio(), gs_acpm_model::CONFIG).unwrap();
    mb.start(&h).unwrap();
    cb.start(&cam).unwrap();
    let mut memory_fw = mb.channel::<4, _>(2, &h).unwrap();
    let mut camera_fw = cb.channel::<4, _>(2, &cam).unwrap();
    let mut mif = Domain::new(domain(0), false);
    let mut internal = Domain::new(domain(1), false);
    let mut core = Domain::new(domain(0), false);
    let mut bridge = Domain::new(domain(1), false);
    h.run(mif.start(&mut memory_fw, &h)).unwrap();
    h.run(internal.start(&mut memory_fw, &h)).unwrap();
    cam.run(core.start(&mut camera_fw, &cam)).unwrap();
    cam.run(bridge.start(&mut camera_fw, &cam)).unwrap();
    let mut camera_out = [
        Output::new(&mut core, 0, u32::MAX).unwrap(),
        Output::new(&mut bridge, 0, u32::MAX).unwrap(),
    ];
    let mut memory_out = [
        Output::new(&mut mif, 0, u32::MAX).unwrap(),
        Output::new(&mut internal, 0, u32::MAX).unwrap(),
    ];
    let resources = Resources {
        camera: Clocks::new(&mut camera_out).unwrap(),
        camera_fw,
        memory: Clocks::new(&mut memory_out).unwrap(),
        memory_fw,
        votes: Manager::new(),
        bts: Governor::new(
            Topology {
                mif: 0,
                internal: 1,
                levels: &[],
                noc: true,
            },
            [Client {
                fabric: Fabric::Nocl2aa,
                width: 4,
                realtime: true,
            }],
        )
        .unwrap(),
    };
    let mut traffic = [Bandwidth::IDLE];
    let client = Dpm::new(
        &mut traffic,
        Profile {
            owner: CAMERA,
            manager: false,
            startup: Startup::Deferred,
            blocks: &[BLOCK],
        },
    )
    .unwrap();
    let mut active = Active {
        h: &h,
        resources,
        cmu,
        rates,
        client,
    };
    active.capture();
    assert_eq!(
        cam.with_device(|m, _| m.service.running),
        [1_000_000, 750_000]
    );
    run(&mut active);
    active.finish();
    assert_eq!(
        cam.with_device(|m, _| m.service.running),
        [500_000, 375_000]
    );
    core.stop(&cam).unwrap();
    bridge.stop(&cam).unwrap();
    mif.stop(&h).unwrap();
    internal.stop(&h).unwrap();
    mb.stop(&h).unwrap();
    cb.stop(&cam).unwrap();
}

#[test]
fn rounded_primary_rate_is_rejected_before_sensor_start() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let windows = banks(&h, [Cmu::Top]);
    let mut cmu = Controller::new(&windows, Config::LINUX).unwrap();
    cmu.start(&h).unwrap();
    // 400 MHz / 16 is the closest value that meets the 24 MHz floor.
    h.run(cmu.set_parent(&h, MCLK, 3)).unwrap();
    let mut rates = Rates::new(&[MCLK]).unwrap();
    h.run(rates.update(
        &mut cmu,
        &mut (),
        &h,
        &[Rate {
            index: 0,
            hz: INPUT_HZ,
        }],
    ))
    .unwrap();
    assert_eq!(rates.rate(0), Ok(INPUT_HZ));
    assert_eq!(
        rates.verify_primary(|id| cmu.rate(id)),
        Err(google_lwis::Fault::ClockRate {
            requested: INPUT_HZ,
            actual: 25_000_000
        }
        .into())
    );
    assert!(!cmu.channel(GATE).unwrap().requested);
    h.run(rates.stop(&mut cmu, &mut (), &h)).unwrap();
    cmu.stop(&h).unwrap();
}
