//! Shared scaffolding for the scenario tests: a simulated KCS or BT
//! interface with a BMC behind it, and the shortened bounds the fault
//! tests run with.
#![allow(dead_code, unreachable_pub)]

use ipmi::ctrl::{Config, Interface, Timeouts};
use ipmi::wire::DeviceId;
use ipmi::{BtSm, KcsSm};
use ipmi_model::{BtModel, KcsModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub type KSim = Sim<KcsModel>;
pub type Kcs = Interface<SimMmio<KcsModel>, KcsSm>;
pub type BSim = Sim<BtModel>;
pub type Bt = Interface<SimMmio<BtModel>, BtSm>;

/// Byte offset of the KCS data register in the model (regspacing 1).
pub const KCS_DATA_OFF: usize = ipmi::regs::kcs_map::DATA.offset;
/// Byte offset of the KCS status/command register.
pub const KCS_CMD_OFF: usize = ipmi::regs::kcs_map::STATUS.offset;
/// Byte offsets of the BT registers.
pub const BT_CTRL_OFF: usize = ipmi::regs::bt_map::CTRL.offset;
pub const BT_DATA_OFF: usize = ipmi::regs::bt_map::DATA.offset;
pub const BT_INTMASK_OFF: usize = ipmi::regs::bt_map::INTMASK.offset;

#[allow(unused_imports)]
pub use hw::time::{ms, us};

/// Linux's bounds with the long ones shortened so fault tests run fast in
/// virtual time (iteration counts, not wall time).
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            ibf: ms(50),
            obf: ms(50),
            error0_obf_wait: ms(20),
            bt_req2rsp: ms(50),
            bt_reset_delay: ms(60),
            ..Timeouts::LINUX
        },
        ..Config::isa_kcs()
    }
}

/// A simulation around a KCS model built from `cfg`, with the ISA defaults.
pub fn world(cfg: ModelConfig) -> (KSim, Kcs) {
    world_with(cfg, Config::isa_kcs())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (KSim, Kcs) {
    let sim = Sim::new(KcsModel::new(cfg), DMA_BASE);
    let iface = Interface::kcs(sim.mmio(), config).expect("kcs attaches");
    (sim, iface)
}

/// A simulation around a BT model built from `cfg`, with the ISA defaults.
pub fn world_bt(cfg: ModelConfig) -> (BSim, Bt) {
    world_bt_with(cfg, Config::isa_bt())
}

pub fn world_bt_with(cfg: ModelConfig, config: Config) -> (BSim, Bt) {
    let sim = Sim::new(BtModel::new(cfg), DMA_BASE);
    let iface = Interface::bt(sim.mmio(), config).expect("bt attaches");
    (sim, iface)
}

/// `si_detect`: the interface answers Get Device ID.
pub fn bring_up(sim: &KSim, iface: &mut Kcs) -> DeviceId {
    sim.run(iface.identify(sim)).expect("kcs identify")
}

/// `si_detect` on BT: `reset_flags`, capabilities, Get Device ID.
pub fn bring_up_bt(sim: &BSim, iface: &mut Bt) -> DeviceId {
    sim.run(iface.identify(sim)).expect("bt identify")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
