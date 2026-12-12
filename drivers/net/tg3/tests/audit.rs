//! `probe`'s auditors over the tg3 bring-up and data path, and a
//! surprise-removal sweep over attach, probe, open and the first link
//! check.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (BDs before the send and standard-ring mailboxes, the zeroed rings
//!   and status block before the chip is pointed at them) is ordered by a
//!   `Fence::DmaWrite`, as Linux's `wmb()`/`writel()` order it.
//! * Syncs: every BD byte handed to the chip is synced for it, and every
//!   chip-written byte read back (the status block, return BDs) is synced
//!   for the CPU.
//! * Gone: with BAR0, BAR2 and configuration space leaving together
//!   (`probe::fault::Removal`) at every access index, the run ends `Gone`
//!   (or `Ok` having lost no read), never panics or hangs.
//!
//! Variants: the three model chips, and the BCM5720 and BCM5761 with the
//! APE enabled (both lock layouts, the driver-state events).

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::{Kind, Window};
use probe::fault::{Faulty, FaultyConfig, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};
use tg3::ctrl::Controller;
use tg3::regs::TG3;
use tg3::tx::Segment;
use tg3::{ResetKind, TxOpts};
use tg3_model::{APE_BASE, Chip, ConfigSpace, ModelConfig, Tg3Model};

/// A model and the MTU it runs at.
#[derive(Clone)]
struct Variant {
    cfg: ModelConfig,
    mtu: u32,
    /// The firmware image handed to the controller.
    fw: Option<&'static [u8]>,
}

impl core::fmt::Display for Variant {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{:?} ape={} serdes={} mtu={} phy={:x?} fw={}",
            self.cfg.chip,
            self.cfg.ape,
            self.cfg.serdes,
            self.mtu,
            self.cfg.ext_phy,
            self.fw.is_some()
        )
    }
}

fn v(cfg: ModelConfig) -> Variant {
    Variant {
        cfg,
        mtu: 1500,
        fw: None,
    }
}

/// `chip` with the synthetic image of `need` in the model and the controller.
fn with_fw(chip: Chip, need: tg3::wire::fw::Need) -> Variant {
    let fw = firmware(need, 64);
    Variant {
        cfg: ModelConfig {
            firmware: Some(fw.to_vec()),
            pcix_mode: false,
            ..model(chip)
        },
        mtu: 1500,
        fw: Some(fw),
    }
}

/// The original three chips, two with the APE; the old families (the
/// 5704 copper and TBI parts, the 5714S, the 5906), a 5720 fiber port,
/// and the jumbo ring on a 5720 and a 5704.
fn variants() -> Vec<Variant> {
    let mut out: Vec<Variant> = [Chip::Bcm5720, Chip::Bcm5761, Chip::Bcm5751]
        .into_iter()
        .map(|c| v(model(c)))
        .collect();
    out.push(v(ModelConfig {
        ape: true,
        ..model(Chip::Bcm5720)
    }));
    out.push(v(ModelConfig {
        ape: true,
        ..model(Chip::Bcm5761)
    }));
    for c in [Chip::Bcm5704, Chip::Bcm5704S, Chip::Bcm5714S, Chip::Bcm5906] {
        out.push(v(model(c)));
    }
    out.push(v(ModelConfig {
        pcix_mode: false,
        ..model(Chip::Bcm5701)
    }));
    out.push(v(ModelConfig {
        serdes: true,
        ..model(Chip::Bcm5720)
    }));
    out.push(Variant {
        mtu: 9000,
        ..v(model(Chip::Bcm5720))
    });
    out.push(Variant {
        mtu: 9000,
        ..v(model(Chip::Bcm5704))
    });
    // The phylib parts, an RGMII Broadcom PHY and a FET.
    out.push(v(model(Chip::Bcm5785)));
    out.push(v(ModelConfig {
        ext_phy: Some(tg3::wire::phylib::id::BCMAC131 | 2),
        ..model(Chip::Bcm5785)
    }));
    out.push(v(model(Chip::Bcm57780)));
    // The firmware loads: the 5701 A0 fix, TSO on the 5704's TX CPU and
    // the 5705's RX CPU.
    out.push(with_fw(Chip::Bcm5701A0, tg3::wire::fw::Need::Fix5701A0));
    out.push(with_fw(Chip::Bcm5704, tg3::wire::fw::Need::Tso));
    out.push(with_fw(Chip::Bcm5705, tg3::wire::fw::Need::Tso5705));
    out
}

/// What the fence and sync audits also run: the 5703S's software
/// autonegotiation (whose tens of thousands of state-machine steps would
/// make a removal sweep quadratic in them).
fn audit_only() -> Vec<Variant> {
    vec![v(model(Chip::Bcm5703S))]
}

/// Bring-up, open, link, a frame each way read back and re-posted, a
/// recovery, more traffic, and close. Payload buffers are synced the way a
/// network stack would.
fn scenario(var: &Variant) -> Vec<Stamped> {
    let mtu = var.mtu;
    let mut l = live_with(var.cfg.clone(), |c| c.mtu = mtu, var.fw);
    for round in 0..2 {
        let f = test_frame(400 + round);
        let mut b = l.sim.alloc(f.len(), 64);
        b.write_bytes(0, &f);
        b.sync_for_device(0, f.len());
        let h =
            l.tx.transmit(
                &l.sim,
                core::iter::once(Segment::new(b.bus_addr(), f.len() as u32)),
                TxOpts::default(),
            )
            .expect("transmit");
        let s = l.sb.read(&l.sim);
        assert!(l.tx.complete(s.tx_consumer).is_some());
        assert!(l.tx.done(&h));
        let g = udp_frame(90);
        let r = l.inject(&g).expect("received");
        assert_eq!(l.rx_bytes(&r), g);
        l.repost(&r);
        if var.mtu > 1500 {
            let g = udp_frame(6000);
            let r = l.inject(&g).expect("received");
            assert_eq!(l.rx_bytes(&r), g);
            l.repost(&r);
        }
        let s = l.sb.read(&l.sim);
        l.irq.enable(s.tag);
        if round == 0 {
            // tg3_reset_task(): the rings are refilled as Linux reallocates.
            l.rx.reset();
            l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
            l.rx.fill_jumbo(l.jbufs.iter().map(DmaBuffer::bus_addr));
            let pci = ConfigSpace(&l.sim);
            l.sim
                .run(
                    l.ctrl
                        .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
                )
                .expect("recover");
            l.wait_link().expect("link after recover");
        }
    }
    let pci = ConfigSpace(&l.sim);
    l.sim.run(l.ctrl.down(&l.sim, &pci)).expect("down");
    l.sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(TG3).span(t, from.saturating_sub(12), to));
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    for var in variants().into_iter().chain(audit_only()) {
        let name = var.to_string();
        let t = scenario(&var);
        let unfenced: Vec<_> = audit::fences(&t, TG3).collect();
        for u in &unfenced {
            show(&t, u, u.dma, u.write);
        }
        assert_eq!(
            unfenced,
            [],
            "{name}: register writes not ordered after DMA writes"
        );
    }
}

#[test]
fn bring_up_and_data_path_are_synced() {
    for var in variants().into_iter().chain(audit_only()) {
        let name = var.to_string();
        let t = scenario(&var);
        let unsynced: Vec<_> = audit::sync(&t, TG3).collect();
        for u in &unsynced {
            let (from, to) = match *u {
                audit::Unsynced::Write { write, fence, .. } => (write, fence),
                audit::Unsynced::Read { read, .. } => (read, read),
            };
            show(&t, u, from, to);
        }
        assert_eq!(
            unsynced,
            [],
            "{name}: DMA accesses without cache maintenance"
        );
    }
}

type Gone<'a> = Faulty<Window<sim::SimMmio<Tg3Model>>, &'a Removal>;

/// Virtual time after which a run with the device gone counts as hung:
/// beyond every `Timeouts::LINUX` bound bring-up waits on.
const HANG: core::time::Duration = hw::time::s(60);

/// Attach, probe, the address, open and one link check, with BAR0, BAR2
/// and configuration space leaving after `removal`'s access count.
fn bring_up_with(var: &Variant, removal: &Removal) -> Result<(), tg3::Error> {
    let cfg = &var.cfg;
    let sim = Sim::new(Tg3Model::new(cfg.clone()), DMA_BASE);
    let mut config = config_for(&sim);
    config.mtu = var.mtu;
    config.rx_jumbo_pending = JUMBO_PENDING;
    let pci = FaultyConfig::new(ConfigSpace(&sim), removal);
    let regs: Gone<'_> = Faulty::new(bar0(&sim), removal);
    let ape: Gone<'_> = Faulty::new(Window::new(sim.mmio(), APE_BASE), removal);
    let mut ctrl: Controller<&Gone<'_>> = Controller::new(&regs, Some(&ape), config)?;
    if let Some(fw) = var.fw {
        ctrl = ctrl.with_firmware(fw);
    }
    let within = |what: &str| format!("{:?}: {what} hung with the device gone", cfg.chip);
    ctrl.init_pci(&pci)?;
    sim.run_within(HANG, ctrl.probe(&sim, &pci))
        .unwrap_or_else(|| panic!("{}", within("probe")))?;
    let mac = sim
        .run_within(HANG, ctrl.read_mac_addr(&sim))
        .unwrap_or_else(|| panic!("{}", within("read_mac_addr")))?;
    assert_eq!(mac, Some(cfg.mac), "an address from a vanishing device");
    ctrl.set_mac_addr(MAC);
    let (mut sb, mut tx, mut rx) = rings_for(&sim, &ctrl);
    let bufs = rx_buffers_of(&sim, PENDING, ctrl.rx_std_map_size() as usize);
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    let jbufs = rx_buffers_of(&sim, JUMBO_PENDING, tg3::wire::rx::RX_JMB_MAP_SZ as usize);
    if ctrl.jumbo_ring() {
        rx.fill_jumbo(jbufs.iter().map(DmaBuffer::bus_addr));
    }
    sim.run_within(HANG, ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .unwrap_or_else(|| panic!("{}", within("up")))?;
    sim.run_within(HANG, ctrl.check_link(&sim, &pci))
        .unwrap_or_else(|| panic!("{}", within("check_link")))?;
    Ok(())
}

/// For every access index of bring-up, the device leaves there: the run
/// ends `Gone`, or `Ok` having lost no read, and never panics or hangs.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    // Each variant on its own thread: the sweep is quadratic in the
    // accesses, and the variants share nothing.
    std::thread::scope(|s| {
        for var in variants() {
            s.spawn(move || sweep(&var));
        }
    });
}

fn sweep(var: &Variant) {
    let clean = Removal::after(u64::MAX);
    bring_up_with(var, &clean).expect("clean bring-up");
    let total = clean.accesses();
    assert!(total > 500, "{var}: {total} accesses");
    eprintln!("{var}: {total} accesses");
    for k in 0..total {
        let removal = Removal::after(k);
        match bring_up_with(var, &removal) {
            Err(e) if e.kind() == Kind::Gone => {}
            Ok(()) if removal.lost_reads() == 0 => {}
            other => panic!(
                "{var}: gone after {k} of {total} accesses ({} reads lost): {other:?}",
                removal.lost_reads()
            ),
        }
    }
}

/// A halt from a live chip, and a probe-time halt of a chip UNDI left
/// running, follow the handshake too.
#[test]
fn halt_of_a_running_chip_is_clean() {
    let mut l = live(model(Chip::Bcm5720));
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(l.ctrl.reset(&l.sim, &pci, ResetKind::Shutdown))
        .expect("halt");
    let t = l.sim.records();
    assert_eq!(audit::fences(&t, TG3).count(), 0);
}
