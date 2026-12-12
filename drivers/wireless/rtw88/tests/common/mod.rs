//! Shared scaffolding: a simulated rtw88 function behind the driver, the
//! configuration Linux would pick for it, the rings a kernel would
//! allocate, and the one set of shortened bounds the tests run with.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use hw::PciKey;
use hw::time::{ms, us};
use hw::wait::Bound;
use rtw88::ctrl::{Config, Controller, Probe, Timeouts};
use rtw88::queue::TxQueue;
use rtw88::rx::RxRing;
use rtw88::wire::fw::FwVersion;
use rtw88::{RingPlan, RsvdPage, TxRing};
use rtw88_model::{ModelConfig, Rtw88Model, firmware_for, pci_config};
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Rtw88Model>;
pub type M = SimMmio<Rtw88Model>;
pub type D = SimDma<Rtw88Model>;
pub type Ctrl = Controller<M>;

/// Descriptors per test TX ring.
pub const TX_LEN: u16 = 16;
/// Descriptors on the test RX ring.
pub const RX_LEN: u16 = 16;
/// The test RX buffer.
pub const RX_BUF: u16 = 2048;
/// A packet-descriptor slot big enough for an H2C packet after it.
pub const SLOT: u16 = 48 + 32;

/// Linux's bounds shortened (and their polls coarsened) so tests run fast
/// in virtual time.
pub fn fast() -> Timeouts {
    let b = |l, p| Bound::new(l, p);
    Timeouts {
        pwr_poll: b(ms(2), us(50)),
        efuse: b(ms(1), us(1)),
        hw_ready: b(ms(2), us(10)),
        fwdl_enable: b(ms(2), us(100)),
        fw_ready_legacy: b(ms(5), us(100)),
        h2c_box: b(ms(1), us(25)),
        pcie_flag: b(us(200), us(10)),
        cpwm: b(ms(1), us(25)),
        c2h: b(ms(1), us(25)),
        tx_flush: b(us(30), us(1)),
        prio_flush: b(ms(1), us(100)),
        cr_settle: us(20),
    }
}

/// The configuration `Config::for_pci` picks for the model's id, with [`fast`] bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in an rtw88 id table");
    c.timeouts = fast();
    c
}

/// The rings a kernel allocates at open.
pub struct Rings<RM = M> {
    pub rsvd: RsvdPage<D>,
    pub h2cq: TxRing<D, RM>,
    pub beq: TxRing<D, RM>,
    pub mgmt: TxRing<D, RM>,
    pub rxq: RxRing<D, RM>,
}

impl<RM: hw::Mmio> Rings<RM> {
    pub fn plans(&self) -> [RingPlan; 5] {
        [
            self.rsvd.plan(),
            self.h2cq.plan(),
            self.beq.plan(),
            self.mgmt.plan(),
            self.rxq.plan(),
        ]
    }

    /// Every ring back to its start (after a stop).
    pub fn reset(&mut self) {
        self.h2cq.reset();
        self.beq.reset();
        self.mgmt.reset();
        self.rxq.reset();
    }
}

/// Rings over `regs` in `sim`'s memory.
pub fn rings_with<RM: hw::Mmio + Clone>(sim: &S, regs: RM, config: &Config) -> Rings<RM> {
    let desc = config.chip.tx_pkt_desc_sz;
    let rsvd = RsvdPage::new(sim.alloc(16, 8), sim.alloc(48 + 4096, 8), desc).expect("rsvd");
    let tx = |q| {
        TxRing::new(
            regs.clone(),
            q,
            desc,
            sim.alloc(usize::from(TX_LEN) * 16, 8),
            sim.alloc(usize::from(TX_LEN) * usize::from(SLOT), 8),
            TX_LEN,
            SLOT,
        )
        .expect("tx ring")
    };
    let h2cq = tx(TxQueue::H2c);
    let beq = tx(TxQueue::Be);
    let mgmt = tx(TxQueue::Mgmt);
    let rxq = RxRing::new(
        regs,
        sim.alloc(usize::from(RX_LEN) * 8, 8),
        sim.alloc(usize::from(RX_LEN) * usize::from(RX_BUF), 8),
        RX_LEN,
        RX_BUF,
    )
    .expect("rx ring");
    Rings {
        rsvd,
        h2cq,
        beq,
        mgmt,
        rxq,
    }
}

/// A simulation around a model built from `cfg`, the controller attached
/// (nothing touched), configuration space, and the rings.
pub fn world(cfg: ModelConfig) -> (S, Ctrl, ConfigBytes, Rings) {
    let config = config_for(&cfg);
    world_with(cfg, config)
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl, ConfigBytes, Rings) {
    let pci = pci_config(&cfg);
    let sim = Sim::new(Rtw88Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("attach");
    let rings = rings_with(&sim, sim.mmio(), &config);
    (sim, ctrl, pci, rings)
}

/// `rtw_chip_efuse_info_setup()` against the model.
pub fn probe(sim: &S, ctrl: &mut Ctrl, rings: &mut Rings) -> Probe {
    let fw = firmware_for(ctrl.chip());
    let plans = rings.plans();
    let mut phy = vec![0u8; 1024];
    let mut log = vec![0u8; 1024];
    sim.run(ctrl.probe(sim, &plans, &mut rings.rsvd, &fw, &mut phy, &mut log))
        .expect("probe")
}

/// Program the rings, power on, download the model's firmware, configure, start.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, rings: &mut Rings) -> FwVersion {
    let plans = rings.plans();
    let fw = firmware_for(ctrl.chip());
    let Rings { rsvd, h2cq, .. } = rings;
    sim.run(ctrl.bring_up(sim, &plans, rsvd, h2cq, &fw))
        .expect("bring-up")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
