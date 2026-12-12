//! Shared scaffolding: a simulated rtw89 function behind the driver, the
//! configuration Linux would pick for it, the rings a kernel would
//! allocate, and the one set of shortened bounds the tests run with.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use hw::PciKey;
use hw::time::{ms, us};
use hw::wait::Bound;
use rtw89::chip::{RxCh, TxCh};
use rtw89::ctrl::{Config, Controller, Timeouts};
use rtw89::wire::fw::FwVersion;
use rtw89::{FwCmdRing, RingPlan, RxRing, TxRing};
use rtw89_model::{ModelConfig, Rtw89Model, pci_config, test_firmware_for};
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Rtw89Model>;
pub type M = SimMmio<Rtw89Model>;
pub type D = SimDma<Rtw89Model>;
pub type Ctrl = Controller<M>;

/// WD pages per test TX ring.
pub const PAGES: usize = 64;

/// Linux's bounds shortened (and their polls coarsened) so tests run fast
/// in virtual time.
pub fn fast() -> Timeouts {
    let b = |l, p| Bound::new(l, p);
    Timeouts {
        pwr_cmd_poll: b(ms(5), us(50)),
        pwr_func_poll: b(ms(5), us(50)),
        pwr_func_poll_be: b(ms(5), us(50)),
        pwr_state_be: b(ms(5), us(50)),
        pcie_ser_clear: b(us(100), us(10)),
        xtal_si: b(ms(1), us(10)),
        mdio: b(ms(1), us(10)),
        bdram_reset: b(us(100), us(10)),
        dma_idle: b(us(100), us(10)),
        dma_idle_be: b(us(100), us(10)),
        bdram_bound: b(us(500), us(50)),
        io_idle: b(ms(1), us(50)),
        dle_ready: b(ms(1), us(50)),
        path_ready: b(ms(5), us(100)),
        path_ready_be: b(ms(5), us(100)),
        fw_ready: b(ms(5), us(100)),
        fwdl_settle: us(100),
        fwcmd_room: b(ms(1), us(50)),
        h2c_done: b(ms(5), us(25)),
        h2c_reg: b(ms(1), us(25)),
        c2h_reg: b(ms(1), us(25)),
        halt_h2c: b(ms(1), us(25)),
        halt_c2h: b(ms(1), us(25)),
        ser_step: ms(10),
        ser_l2: ms(10),
    }
}

/// The configuration `Config::for_pci` picks for the model's id, with [`fast`] bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in an rtw89 id table");
    c.timeouts = fast();
    c
}

/// The rings a kernel allocates at open.
pub struct Rings<RM = M> {
    pub fwcmd: FwCmdRing<D, RM>,
    pub rxq: RxRing<D, RM>,
    pub rpq: RxRing<D, RM>,
    pub ach0: TxRing<D, RM, PAGES>,
}

impl<RM: hw::Mmio> Rings<RM> {
    pub fn plans(&self) -> [RingPlan; 4] {
        [
            self.fwcmd.plan(),
            self.rxq.plan(),
            self.rpq.plan(),
            self.ach0.plan(),
        ]
    }
}

/// Rings over `regs` in `sim`'s memory.
pub fn rings_with<RM: hw::Mmio + Clone>(sim: &S, regs: RM, config: &Config) -> Rings<RM> {
    let chip = config.chip;
    let p = chip.pci;
    let fwcmd = FwCmdRing::new(
        regs.clone(),
        &p.dma.tx[12],
        chip.fwcmd,
        sim.alloc(64 * 8, 8),
        sim.alloc(64 * 2048, 8),
        64,
    )
    .expect("fwcmd ring");
    let rxq = RxRing::new(
        regs.clone(),
        RxCh::Rxq,
        &p.dma.rx[0],
        &p.rings,
        chip.rxd,
        chip.rxd_narrow_bw,
        sim.alloc(32 * 8, 8),
        sim.alloc(32 * 2048, 8),
        32,
        2048,
        config.retries.rx_tag,
    )
    .expect("rxq");
    let rpq = RxRing::new(
        regs.clone(),
        RxCh::Rpq,
        &p.dma.rx[1],
        &p.rings,
        chip.rxd,
        chip.rxd_narrow_bw,
        sim.alloc(32 * 8, 8),
        sim.alloc(32 * 512, 8),
        32,
        512,
        config.retries.rx_tag,
    )
    .expect("rpq");
    let ach0 = TxRing::new(
        regs,
        TxCh::Ach0,
        &p.dma.tx[0],
        &p.rings,
        sim.alloc(64 * 8, 8),
        sim.alloc(PAGES * 128, 128),
        64,
    )
    .expect("ach0");
    Rings {
        fwcmd,
        rxq,
        rpq,
        ach0,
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
    let sim = Sim::new(Rtw89Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("attach");
    let rings = rings_with(&sim, sim.mmio(), &config);
    (sim, ctrl, pci, rings)
}

/// Power on, prepare, download the chip's [`test_firmware_for`], start.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, pci: &ConfigBytes, rings: &mut Rings) -> FwVersion {
    let plans = rings.plans();
    let fw = test_firmware_for(ctrl.chip());
    sim.run(ctrl.bring_up(sim, pci, &plans, &mut rings.fwcmd, &fw))
        .expect("bring-up")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
