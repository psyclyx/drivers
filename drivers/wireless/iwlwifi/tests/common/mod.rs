//! Shared scaffolding: a synthetic firmware file (the real blob is never in
//! the repo), a simulated NIC configured to expect it, the controller
//! attached with Linux's configuration for the model's PCI id, and the one
//! set of shortened bounds the fault tests run with.
#![allow(dead_code, unreachable_pub)]

use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{DmaBuffer, PciKey};
use iwlwifi::ctrl::{Config, Controller, Inbound, Timeouts};
use iwlwifi::queue::cmdq::CmdQueue;
use iwlwifi::queue::rxq::RxQueue;
use iwlwifi::queue::txq::TxQueue;
use iwlwifi::queue::txq::{SCD_BC_TABLE_BYTES, scd_bc_tables_bytes};
use iwlwifi::wire::alive::Alive;
use iwlwifi::wire::txq::{IWL_MAX_TID_COUNT, SCD_CFG_ENABLE_QUEUE, ScdTxqCfg};
use iwlwifi::{FwFile, UcodeType};
use iwlwifi_model::{
    IwlModel, ModelConfig, SyntheticFw, firmware_for, pci_config, synthetic_firmware,
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<IwlModel>;
pub type Dma = SimDma<IwlModel>;
pub type Ctrl = Controller<SimMmio<IwlModel>, Dma>;
pub type Txq = TxQueue<SimMmio<IwlModel>, Dma>;

/// The RX ring size the tests use (Linux's would be 2048-8192 entries).
pub const RXQ: u32 = 64;
/// RBs in the pool.
pub const RBS: u16 = 63;

/// The synthetic firmware image (`iwlwifi_model::synthetic_firmware`).
pub type Firmware = SyntheticFw;

/// Two LMAC sections, one UMAC, one paging, an IML; alive version 8 when `v8`.
pub fn firmware(v8: bool) -> Firmware {
    synthetic_firmware(v8)
}

/// The synthetic firmware laid out for `m`'s generation.
pub fn firmware_of(m: &ModelConfig) -> Firmware {
    firmware_for(m)
}

/// The model configured for `fw`.
pub fn model(cfg: ModelConfig, fw: &Firmware) -> ModelConfig {
    cfg.expecting(fw)
}

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        alive: Bound::new(ms(100), us(100)),
        command: Bound::new(ms(50), us(100)),
        nmi: Bound::new(ms(20), us(100)),
        reset_handshake: Bound::new(ms(20), us(100)),
        prepare_card: Bound::new(ms(2), us(200)),
        fw_chunk: Bound::new(ms(50), us(100)),
        ..Timeouts::LINUX
    }
}

/// The configuration `Config::for_pci` picks for the model's id, with the
/// test ring size and [`fast`] bounds.
pub fn config_for(m: &ModelConfig) -> Config {
    let pci = pci_config(m);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in iwl_hw_card_ids[]");
    // Before 22000 the RX ring keeps Linux's size (256 single-queue
    // entries, 512 on 9000).
    if !c.mac.info().boot.host_loads() {
        c.rx_queue_size = RXQ;
    }
    c.timeouts = fast();
    c
}

/// The command queue, RX queue and boot buffer for `cfg`.
pub fn parts(sim: &S, cfg: &Config) -> (CmdQueue<Dma>, RxQueue<Dma>, Dma) {
    let w = cfg.mac.cmd_queue_size();
    let tfd = cfg.mac.info().tfd;
    let max = cfg.mac.base.max_tfd_queue_size;
    let cmdq = CmdQueue::new(
        tfd,
        sim.alloc(CmdQueue::<Dma>::tfd_bytes(tfd, w, max), 4096),
        sim.alloc(CmdQueue::<Dma>::cmd_bytes(w), 4096),
        w,
        cfg.mac.base.max_tfd_queue_size,
        cfg.cmd_queue,
    )
    .expect("command queue");
    let fmt = cfg.mac.info().rx;
    let rxq = RxQueue::new(
        sim.alloc(RxQueue::<Dma>::rings_bytes(fmt, cfg.rx_queue_size), 4096),
        sim.alloc(RxQueue::<Dma>::pool_bytes(RBS, cfg.rb_size), 4096),
        fmt,
        0,
        cfg.rx_queue_size,
        RBS,
        cfg.rb_size,
    )
    .expect("rx queue");
    let boot = sim.alloc(iwlwifi::ctrl::BOOT_BYTES, 4096);
    (cmdq, rxq, boot)
}

pub struct World {
    pub sim: S,
    pub ctrl: Ctrl,
    pub fw: Firmware,
    pub dram: Dma,
    /// Before 22000: each hardware queue's 640 bytes of the scheduler's
    /// byte-count tables (one contiguous run, 1 KiB aligned), taken by
    /// [`txq_gen1`].
    pub bc: Vec<Option<Dma>>,
}

/// A simulation of `m` (configured for the synthetic firmware) and the
/// controller attached with Linux's configuration (nothing touched).
pub fn world(m: ModelConfig) -> World {
    let fw = firmware_of(&m);
    let m = model(m, &fw);
    let cfg = config_for(&m);
    world_with(m, cfg, fw)
}

#[allow(clippy::large_types_passed_by_value)]
pub fn world_with(m: ModelConfig, cfg: Config, fw: Firmware) -> World {
    let pci = pci_config(&m);
    let sim = Sim::new(IwlModel::new(m), DMA_BASE);
    let (cmdq, rxq, boot) = parts(&sim, &cfg);
    let mut ctrl = Controller::new(sim.mmio(), cmdq, rxq, boot, cfg).expect("attach");
    ctrl.init_pci(&pci);
    let bc = byte_count_tables(&sim, &mut ctrl);
    let dram = sim.alloc(256 * 1024, 4096);
    World {
        sim,
        ctrl,
        fw,
        dram,
        bc,
    }
}

/// Before 22000: the scheduler's byte-count tables, one region per queue
/// back to back from a 1 KiB boundary, given to the controller.
pub fn byte_count_tables(sim: &S, ctrl: &mut Ctrl) -> Vec<Option<Dma>> {
    let mac = ctrl.config().mac;
    if !mac.info().boot.host_loads() {
        return Vec::new();
    }
    let n = scd_bc_tables_bytes(mac) / SCD_BC_TABLE_BYTES;
    let v: Vec<Option<Dma>> = (0..n)
        .map(|i| Some(sim.alloc(SCD_BC_TABLE_BYTES, if i == 0 { 1024 } else { 128 })))
        .collect();
    let base = v[0].as_ref().unwrap().bus_addr();
    for (i, r) in v.iter().enumerate() {
        assert_eq!(
            r.as_ref().unwrap().bus_addr().0,
            base.0 + (i * SCD_BC_TABLE_BYTES) as u64
        );
    }
    ctrl.set_byte_count_tables(base).expect("byte-count tables");
    v
}

impl World {
    /// `start_hw` then `start_fw` of the regular image; returns the alive.
    pub fn bring_up(&mut self) -> Alive {
        bring_up(self)
    }
}

/// `start_hw`, then `start_fw` of the regular image (any notification
/// during boot is unexpected).
pub fn bring_up(w: &mut World) -> Alive {
    let World {
        sim,
        ctrl,
        fw,
        dram,
        ..
    } = w;
    let sim = &*sim;
    sim.run(ctrl.start_hw(sim)).expect("start_hw");
    let file = ctrl.parse_firmware(&fw.file).expect("firmware parses");
    sim.run(ctrl.start_fw(sim, &file, UcodeType::Regular, dram, nothing_else))
        .expect("start_fw")
}

/// Parse the world's firmware (for calls that need the `FwFile`).
pub fn parsed(fw: &Firmware) -> FwFile<'_> {
    FwFile::parse(&fw.file, true).expect("firmware parses")
}

/// A `deliver` that must never be called.
#[allow(clippy::needless_pass_by_value)]
pub fn nothing_else(ib: Inbound<'_, Dma>) {
    panic!("unexpected inbound packet {:?}", header(&ib));
}

/// The header of an inbound packet.
pub fn header(ib: &Inbound<'_, Dma>) -> iwlwifi::wire::cmd::PacketHeader {
    match ib {
        Inbound::Response { packet, .. } | Inbound::Notification(packet) => packet.hdr,
    }
}

/// The payload of an inbound packet.
pub fn payload(ib: &Inbound<'_, Dma>) -> Vec<u8> {
    let p = match ib {
        Inbound::Response { packet, .. } | Inbound::Notification(packet) => packet,
    };
    let mut b = vec![0u8; p.payload_len()];
    p.copy_payload(&mut b);
    b
}

/// Before 22000: hardware queue `qid` over fresh rings and its byte-count
/// table region, enabled for station 0 / `tid` on `fifo` at `ssn`
/// (`iwl_mvm_enable_txq()`); returns the queue and the SSN it starts at.
pub fn txq_gen1(w: &mut World, qid: u8, fifo: u8, ssn: u16) -> (Txq, u16) {
    let mac = w.ctrl.config().mac;
    let bc = w.bc[usize::from(qid)].take().expect("queue's table unused");
    let mut q = TxQueue::new(
        w.ctrl.mmio_handle(),
        w.sim.alloc(Txq::tfd_bytes(mac, 256), 4096),
        w.sim.alloc(256 * iwlwifi::queue::txq::TX_SLOT, 4096),
        bc,
        256,
        mac,
    )
    .expect("tx queue");
    let cfg = ScdTxqCfg {
        sta_id: 0,
        tid: IWL_MAX_TID_COUNT,
        scd_queue: qid,
        action: SCD_CFG_ENABLE_QUEUE,
        aggregate: false,
        tx_fifo: fifo,
        window: 64,
        ssn,
    };
    let ssn = w
        .sim
        .run(w.ctrl.enable_txq(&w.sim, &mut q, cfg, nothing_else))
        .expect("queue enabled");
    (q, ssn)
}

/// A TX queue of `size` entries over fresh memory.
pub fn txq(w: &World, size: u32) -> Txq {
    let mac = w.ctrl.config().mac;
    TxQueue::new(
        w.ctrl.mmio_handle(),
        w.sim.alloc(Txq::tfd_bytes(mac, size), 4096),
        w.sim
            .alloc(size as usize * iwlwifi::queue::txq::TX_SLOT, 4096),
        w.sim.alloc(Txq::bc_bytes(mac), 4096),
        size,
        mac,
    )
    .expect("tx queue")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
