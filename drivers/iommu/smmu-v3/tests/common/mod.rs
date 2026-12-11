//! Shared scaffolding: a simulated SMMU with its queues and a stream
//! table, bring-up, attaching a StreamID to a stage-1 domain, and device
//! DMA through the model.
#![allow(dead_code, unreachable_pub)]

use hw::Bound;
use hw::time::{ms, us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smmu_v3::wire::ste::S1Dss;
use smmu_v3::{
    CdTable, CmdQueue, Config, Controller, Domain, DomainConfig, EventQueue, Firmware, Ste,
    StreamTable, Timeouts,
};
use smmu_v3_model::{Abort, ModelConfig, SmmuModel};

pub type S = Sim<SmmuModel>;
pub type M = SimMmio<SmmuModel>;
pub type D = SimDma<SmmuModel>;
pub type Ctrl = Controller<M>;
pub type Cq = CmdQueue<M, D>;
pub type Evq = EventQueue<M, D>;
pub type St = StreamTable<D, 4>;
pub type Dom = Domain<D, 16>;

/// The device under translation in the tests.
pub const SID: u32 = 0x18;

/// Everything the control task owns.
pub struct World {
    pub sim: S,
    pub ctrl: Ctrl,
    pub cmdq: Cq,
    pub evtq: Evq,
    pub st: St,
}

/// Linux's configuration for a coherent SMMU with no firmware quirks.
pub fn config() -> Config {
    Config::for_firmware(&Firmware {
        coherent: true,
        ..Firmware::default()
    })
}

/// [`config`] with every bound shortened, for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            ack: Bound::new(ms(2), us(10)),
            gbpa: Bound::new(ms(2), us(10)),
            sync: Bound::new(ms(2), us(10)),
        },
        ..config()
    }
}

/// A world with a two-level stream table whose bus-0 level-2 table is
/// all bypass.
pub fn world(m: ModelConfig) -> World {
    world_with(m, config())
}

pub fn world_with(m: ModelConfig, cfg: Config) -> World {
    let sim = Sim::new(SmmuModel::new(m), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    let caps = *ctrl.caps();
    let cmdq =
        CmdQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps, cfg.timeouts.sync).expect("cmdq");
    let evtq = EventQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps).expect("evtq");
    let mut st =
        StreamTable::two_level(sim.alloc(2048, 2048), &caps, caps.sid_bits).expect("strtab");
    st.add_l2(
        &sim,
        0,
        sim.alloc(16384, 16384),
        &Ste::bypass(&caps.stream_opts()),
    )
    .expect("l2");
    World {
        sim,
        ctrl,
        cmdq,
        evtq,
        st,
    }
}

/// A world with a linear 256-entry stream table of abort STEs.
pub fn world_linear(m: ModelConfig) -> World {
    let sim = Sim::new(SmmuModel::new(m), DMA_BASE);
    let cfg = config();
    let ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    let caps = *ctrl.caps();
    let cmdq =
        CmdQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps, cfg.timeouts.sync).expect("cmdq");
    let evtq = EventQueue::new(sim.mmio(), sim.alloc(4096, 4096), &caps).expect("evtq");
    let st = StreamTable::linear(sim.alloc(256 * 64, 256 * 64), &caps, 8, &Ste::abort())
        .expect("strtab");
    World {
        sim,
        ctrl,
        cmdq,
        evtq,
        st,
    }
}

/// `arm_smmu_device_reset()`.
pub fn bring_up(w: &mut World) {
    let World {
        sim,
        ctrl,
        cmdq,
        evtq,
        st,
    } = w;
    let sim = &*sim;
    sim.run(ctrl.enable(sim, cmdq, evtq, st)).expect("enable");
}

/// A stage-1 domain with `spares` spare pages, its CD table, and `sid`
/// attached to it.
pub fn attach_s1(w: &mut World, sid: u32, asid: u16, spares: usize) -> (CdTable<D>, Dom) {
    let caps = *w.ctrl.caps();
    let mut dom = Dom::new(
        w.sim.alloc(4096, 4096),
        DomainConfig::s1(&caps, asid).expect("s1"),
    )
    .expect("domain");
    for _ in 0..spares {
        assert!(dom.give(w.sim.alloc(4096, 4096)).is_ok(), "spare page");
    }
    let mut cdt = CdTable::new(w.sim.alloc(64, 64), 0).expect("cd table");
    let sim = &w.sim;
    sim.run(cdt.write_cd(sim, &mut w.cmdq, &[sid], 0, &dom.cd()))
        .expect("write cd");
    let ste = Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts());
    sim.run(w.st.write_ste(sim, &mut w.cmdq, sid, &ste))
        .expect("write ste");
    (cdt, dom)
}

/// A device write of `data` at `iova` as `sid`.
pub fn dev_write(sim: &S, sid: u32, iova: u64, data: &[u8]) -> Result<(), Abort> {
    let mut buf = data.to_vec();
    sim.with_device(|m, cx| m.dma(cx, sid, iova, &mut buf, true))
}

/// A device read of `len` bytes at `iova` as `sid`.
pub fn dev_read(sim: &S, sid: u32, iova: u64, len: usize) -> Result<Vec<u8>, Abort> {
    let mut buf = vec![0; len];
    sim.with_device(|m, cx| m.dma(cx, sid, iova, &mut buf, false))?;
    Ok(buf)
}
