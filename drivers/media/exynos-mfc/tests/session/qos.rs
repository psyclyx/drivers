//! MFC admission through real BTS and ACPM DVFS host paths.
use super::*;
use clock::{Manager, Provider};
use exynos_bts::{
    Config as ShaperConfig, Controller as Shaper, Governor as FabricGovernor, Ip, Latency,
    vote::{Client, Fabric, Topology},
};
use exynos_bts_model::{Bank, Model, ModelConfig as ShaperModel, PROFILE};
use exynos_mfc::qos::{
    Calibration, Clock, Governor, Policy, Reference, Resources, Row, Step, Tools, Vote, Weights,
};
use exynos_mfc_model::{Performance, Report};
use gs_dvfs::{
    Controller as Domain,
    clocks::{Clocks, Output},
};
use gs_dvfs_model::{Plugin, domain};
use hw::{Diag, Kind as Failure, Sleep};
use interconnect::{Path, Traffic};

struct Services<'p, 'd> {
    // The firmware test peer exposes two outputs per synthetic map.
    codec: Clocks<'p, 'd, 'static>,
    memory: Clocks<'p, 'd, 'static>,
    codec_fw: Plugin,
    memory_fw: Plugin,
    votes: Manager<u8, 4>,
    fabric: FabricGovernor<'static, u8, 1>,
    shaper: Shaper<'static, SimMmio<Model>>,
}

impl Resources for Services<'_, '_> {
    async fn change<H: Sleep + Diag + ?Sized>(&mut self, h: &H, step: Step) -> Result<(), Failure> {
        match step {
            Step::Clock(Clock::Mfc, rate) => self
                .codec
                .request(&mut self.codec_fw, h, 0, rate)
                .await
                .map_err(|e| e.kind()),
            Step::Clock(target, rate) => {
                let domain = u8::from(target == Clock::Internal);
                self.votes
                    .port(&mut self.memory, 1)
                    .request(&mut self.memory_fw, h, domain, rate)
                    .await
                    .map_err(|e| e.kind())
            }
            Step::Bandwidth(bw) => self
                .fabric
                .port(&mut self.votes.port(&mut self.memory, 2), 0)
                .request(&mut self.memory_fw, h, bw)
                .await
                .map_err(|e| e.kind()),
            Step::Scenario(id) => self
                .shaper
                .select(h, id.unwrap_or(0), Latency::NONE)
                .map_err(|e| e.kind()),
        }
    }
    fn running_khz(&self) -> Result<u32, Failure> {
        Ok(self.codec_fw.running[0])
    }
}

const PROFILE_TABLE: [Option<Ip>; 2] = [Some(Ip::LINUX), Some(PROFILE)];
const STEP: Row = Row {
    threshold: 0,
    mfc: 700_000,
    internal: 400_000,
    memory: 500_000,
    firmware_us: 300,
    scenario: Some(1),
};

#[test]
fn shared_bts_votes_actual_codec_clock_and_direct_feedback() {
    let (sim, mut core) = active();
    let id = decoder(&sim, &mut core, Codec::H264);
    let rate = Rate::new(30, 1).unwrap();
    let mut load = core.instance(id).unwrap().workload(rate).unwrap();
    let reference = [Reference {
        key: load.key(),
        read: 40000,
        write: 16000,
        peak: 30000,
    }];
    let policy = Policy::new(Calibration {
        maximum: 1_000_000,
        weights: Weights {
            tiles: 75,
            mbaff: 50,
            ..Weights::UNIT
        },
        mixed: &[STEP],
        encoding: &[STEP],
        frequencies: &[500_000, 1_000_000],
        kibps: [100_000, 50_000],
        references: Some(&reference),
    })
    .unwrap();
    let bus = Sim::new(Model::new(ShaperModel::new(Bank::Ip)), DMA_BASE);
    let mut shaper = Shaper::new(bus.mmio(), ShaperConfig::Ip(&PROFILE_TABLE));
    shaper.start(&sim).unwrap();
    let mut codec_fw = Plugin::default();
    let mut memory_fw = Plugin::default();
    let mut codec = Domain::new(domain(0), false);
    let mut mif = Domain::new(domain(0), false);
    let mut internal = Domain::new(domain(1), false);
    sim.run(codec.start(&mut codec_fw, &sim)).unwrap();
    sim.run(mif.start(&mut memory_fw, &sim)).unwrap();
    sim.run(internal.start(&mut memory_fw, &sim)).unwrap();
    let mut codec_out = [Output::new(&mut codec, 0, u32::MAX).unwrap()];
    let mut memory_out = [
        Output::new(&mut mif, 0, u32::MAX).unwrap(),
        Output::new(&mut internal, 0, u32::MAX).unwrap(),
    ];
    let mut platform = Services {
        codec: Clocks::new(&mut codec_out).unwrap(),
        memory: Clocks::new(&mut memory_out).unwrap(),
        codec_fw,
        memory_fw,
        votes: Manager::new(),
        fabric: FabricGovernor::new(
            Topology {
                mif: 0,
                internal: 1,
                levels: &[],
                noc: true,
            },
            [Client {
                fabric: Fabric::Nocl2aa,
                width: 16,
                realtime: false,
            }],
        )
        .unwrap(),
        shaper,
    };
    let mut qos = Governor::new();
    let plan = policy.plan([load]).unwrap();
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, plan.vote)),
        Ok(1_000_000)
    );
    assert_eq!(platform.shaper.ip().unwrap(), PROFILE);
    assert_eq!(platform.fabric.bandwidth(0), Some(plan.vote.traffic));
    assert_ne!(plan.vote.traffic, Traffic::OFF);
    assert_eq!(platform.memory_fw.running, [500_000, 750_000]);
    script(
        &sim,
        Decode {
            report: Report {
                decoded_flags: 4 << 15,
                h264: 1 << 9,
                ..Report::default()
            },
            ..Decode::default()
        },
    );
    let (input, output) = pair(&sim, &mut core, id, 0, 5);
    let token = core.submit(&sim, id, decode(input, output)).unwrap();
    assert_eq!(reg(&sim, r::TIMEOUT_VALUE), 250_000_000);
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, plan.vote)),
        Err(Invalid::Busy.into())
    );
    let completed = sim.run(core.wait(&sim, token)).unwrap();
    load.observe(core.instance(id).unwrap().decoded().unwrap())
        .unwrap();
    assert!(load.tools.contains(Tools::TILES | Tools::MBAFF));
    let updated = policy.plan([load]).unwrap();
    assert!(updated.demand.weighted > 2 * plan.demand.raw);
    release(&mut core, id, completed);
    close(&sim, &mut core, id);
    sim.run(core.stop(&sim)).unwrap();
    sim.run(qos.stop(&mut platform, &sim)).unwrap();
    assert_eq!(platform.fabric.bandwidth(0), Some(Traffic::OFF));
    assert_eq!(platform.shaper.ip().unwrap(), Ip::LINUX);
    assert_eq!(platform.memory_fw.running, [500_000, 375_000]);
}
#[test]
fn queue_feedback_and_restored_watchdog_use_clock_readback() {
    let (sim, mut core) = active();
    let id = decoder(&sim, &mut core, Codec::Vp9);
    let encoded = encoder(&sim, &mut core, h264());
    let rate = Rate::new(60, 1).unwrap();
    let enc = core.instance(encoded).unwrap().workload(rate).unwrap();
    assert_eq!(enc.milli_fps, 30000);
    let mut load = core.instance(id).unwrap().workload(rate).unwrap();
    let mut qos = Governor::new();
    let mut platform = Performance::default();
    let vote = Vote {
        mfc: 600_000,
        ..Vote::OFF
    };
    sim.run(core.scale(&mut qos, &mut platform, &sim, vote))
        .unwrap();
    sim.run(core.start_queue(&sim)).unwrap();
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, vote)),
        Err(Invalid::Busy.into())
    );
    script(
        &sim,
        Decode {
            flags: 5 << 15,
            ..Decode::default()
        },
    );
    let (input, output) = pair(&sim, &mut core, id, 0, 4);
    core.enqueue(&sim, id, decode(input, output)).unwrap();
    let done = sim.run(core.wait_next(&sim)).unwrap();
    load.observe(core.instance(id).unwrap().decoded().unwrap())
        .unwrap();
    assert!(load.tools.contains(Tools::TILES));
    release(&mut core, id, done);
    sim.run(core.stop_queue(&sim)).unwrap();
    platform.readback = Some(Failure::Device);
    let target = Vote {
        mfc: 800_000,
        ..Vote::OFF
    };
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, target)),
        Err(DeviceFault::Resource(Failure::Device).into())
    );
    assert_eq!(qos.pending(), Some(target));
    assert_eq!(sim.run(core.start_queue(&sim)), Err(Invalid::Busy.into()));
    assert_eq!(sim.run(core.flush_cache(&sim)), Err(Invalid::Busy.into()));
    platform.readback = None;
    platform.ceiling = Some(480_000);
    assert_eq!(
        sim.run(core.restore_scale(&mut qos, &mut platform, &sim)),
        Ok(480_000)
    );
    let (input, output) = pair(&sim, &mut core, id, 1, 5);
    let direct = cmd(&sim, &mut core, id, decode(input, output));
    assert_eq!(reg(&sim, r::TIMEOUT_VALUE), 120_000_000);
    release(&mut core, id, direct);
    close(&sim, &mut core, id);
    close(&sim, &mut core, encoded);
    sim.run(core.stop(&sim)).unwrap();
    sim.run(qos.stop(&mut platform, &sim)).unwrap();
}

#[test]
fn first_scale_cancelled_requires_replay_and_a_confirmed_rate() {
    use hw::time::us;
    let (sim, mut core) = active();
    let mut qos = Governor::new();
    let mut platform = Performance::default();
    let mut vote = Vote {
        mfc: u32::MAX,
        traffic: Traffic::kbps(15, 10, 17, 0),
        ..Vote::OFF
    };
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, vote)),
        Err(Invalid::Frequency.into())
    );
    sim.run(core.flush_cache(&sim)).unwrap();
    vote.mfc = 600_000;
    platform.traffic.delay = us(40);
    assert!(
        sim.run_within(us(5), core.scale(&mut qos, &mut platform, &sim, vote))
            .is_none()
    );
    assert_eq!(qos.pending(), Some(vote));
    assert_eq!(sim.run(core.flush_cache(&sim)), Err(Invalid::Busy.into()));
    assert_eq!(
        sim.run(core.restore_scale(&mut qos, &mut platform, &sim)),
        Err(Invalid::Frequency.into())
    );
    assert_eq!(core.set_frequency(0), Err(Invalid::Frequency.into()));
    platform.traffic.delay = us(0);
    assert_eq!(sim.run(qos.restore(&mut platform, &sim)), Ok(0));
    assert_eq!(sim.run(core.flush_cache(&sim)), Err(Invalid::Busy.into()));
    assert_eq!(
        sim.run(core.scale(&mut qos, &mut platform, &sim, vote)),
        Ok(vote.mfc)
    );
    sim.run(core.flush_cache(&sim)).unwrap();
    sim.run(core.stop(&sim)).unwrap();
    sim.run(qos.stop(&mut platform, &sim)).unwrap();
}
