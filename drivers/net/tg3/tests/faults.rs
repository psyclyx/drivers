//! Device faults from the model and the paths Linux takes around them:
//! a bootcode that never answers, a stuck MDIO, NVRAM arbitration and APE
//! locks that are never granted, a buffer manager that does not start, a
//! block that does not stop; recovery afterwards; the APE's driver-state
//! protocol; and the `Send` property of the control futures.

mod common;

use common::*;
use hw::Kind;
use sim::{DMA_BASE, DmaBuffer, Sim};
use tg3::ctrl::State;
use tg3::regs::{self, ape, sram};
use tg3::{Error, ResetKind, Wait};
use tg3_model::{Chip, ConfigSpace, Fault, ModelConfig, Tg3Model};

fn world_fast(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let mut c = config_for(&sim);
    c.timeouts = fast();
    let ctrl = world_with(&sim, c);
    (sim, ctrl)
}

#[test]
fn a_silent_bootcode_is_reported_once_and_not_an_error() {
    let (sim, mut ctrl) = world_fast(model(Chip::Bcm5720));
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::NoBootcode));
    let pci = ConfigSpace(&sim);
    sim.run(ctrl.reset(&sim, &pci, ResetKind::Shutdown))
        .expect("halt carries on");
    assert!(ctrl.detected().fw.absent);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m.contains("No firmware running"))
    );
    // The next reset does not wait again.
    let before = sim.now();
    sim.run(ctrl.reset(&sim, &pci, ResetKind::Shutdown))
        .expect("halt");
    assert!(sim.now().since(before) < hw::time::ms(5));
}

#[test]
fn a_stuck_mdio_is_a_timeout_naming_it() {
    let (sim, mut ctrl) = world_fast(model(Chip::Bcm5761));
    sim.with_device(|m, _| m.inject(Fault::MdioStuck));
    let pci = ConfigSpace(&sim);
    ctrl.init_pci(&pci).unwrap();
    match sim.run(ctrl.probe(&sim, &pci)) {
        Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, Wait::MiCom),
        other => panic!("{other:?}"),
    }
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn an_nvram_lock_never_granted_leaves_the_part_undecoded() {
    let cfg = ModelConfig {
        mac_in_sram: true,
        ..model(Chip::Bcm5720)
    };
    let (sim, mut ctrl) = world_fast(cfg);
    sim.with_device(|m, _| m.inject(Fault::NvramLockStuck));
    let pci = ConfigSpace(&sim);
    ctrl.init_pci(&pci).unwrap();
    sim.run(ctrl.probe(&sim, &pci)).expect("probe carries on");
    assert_eq!(ctrl.detected().nvram.size, 0);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("NvramLock") && e.contains("ignored"))
    );
    // The bootcode's mailbox still names the address.
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)), Ok(Some(MAC)));
}

#[test]
fn a_buffer_manager_that_never_starts_fails_up_and_recover_retries() {
    let (sim, mut ctrl) = world_fast(model(Chip::Bcm5720));
    bring_up(&sim, &mut ctrl);
    let (mut sb, mut tx, mut rx) = rings(&sim, &ctrl);
    let bufs = rx_buffers(&sim, PENDING);
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    sim.with_device(|m, _| m.inject(Fault::BufmgrStuck));
    let pci = ConfigSpace(&sim);
    match sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx)) {
        Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, Wait::BufmgrEnable),
        other => panic!("{other:?}"),
    }
    assert_eq!(ctrl.state(), State::Failed);
    sim.with_device(|m, _| m.clear_faults());
    rx.reset();
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    sim.run(ctrl.recover(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .expect("recover");
    assert_eq!(ctrl.state(), State::Up);
}

#[test]
fn a_block_that_will_not_stop_is_ignored_by_halt() {
    let mut l = live(ModelConfig {
        ..model(Chip::Bcm5720)
    });
    l.sim.with_device(|m, _| m.inject(Fault::StopBlockStuck));
    let pci = ConfigSpace(&l.sim);
    // With Linux's 100 ms per block: still bounded.
    l.sim
        .run(l.ctrl.reset(&l.sim, &pci, ResetKind::Shutdown))
        .expect("halt ignores abort");
    let ev = l.sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("StopBlock") && e.contains("timed out")),
        "{ev:?}"
    );
    assert!(
        ev.iter()
            .any(|e| e.contains("Abort") && e.contains("ignored")),
        "{ev:?}"
    );
}

#[test]
fn the_ape_is_told_the_driver_started_and_stopped() {
    for chip in [Chip::Bcm5720, Chip::Bcm5761] {
        let cfg = ModelConfig {
            ape: true,
            ..model(chip)
        };
        let mut l = live(cfg);
        assert!(l.ctrl.detected().ape.is_some(), "{chip:?}");
        let (sig, state, init) = l.sim.with_device(|m, _| {
            (
                m.ape(regs::TG3_APE_HOST_SEG_SIG.offset),
                m.ape(regs::TG3_APE_HOST_DRVR_STATE.offset),
                m.ape(regs::TG3_APE_HOST_INIT_COUNT.offset),
            )
        });
        assert_eq!(
            (sig, state, init),
            (ape::HOST_SEG_SIG_MAGIC, ape::HOST_DRVR_STATE_START, 1),
            "{chip:?}"
        );
        // The APE's MAC bits stay on.
        let mm = l.sim.with_device(|m, _| m.reg(regs::MAC_MODE.offset));
        assert_ne!(mm & regs::mac_mode::APE_TX_EN, 0);
        let pci = ConfigSpace(&l.sim);
        l.sim.run(l.ctrl.down(&l.sim, &pci)).expect("down");
        let state = l
            .sim
            .with_device(|m, _| m.ape(regs::TG3_APE_HOST_DRVR_STATE.offset));
        assert_eq!(state, ape::HOST_DRVR_STATE_UNLOAD, "{chip:?}");
        // Every lock the driver took it gave back.
        let held = l.sim.with_device(|m, _| {
            let base = if chip == Chip::Bcm5761 { 0x4c } else { 0x8420 };
            (0..8).map(|i| m.ape(base + 4 * i)).collect::<Vec<_>>()
        });
        assert!(held.iter().all(|&g| g == 0), "{chip:?}: {held:x?}");
    }
}

#[test]
fn an_ape_holding_its_locks_does_not_stop_bring_up() {
    let cfg = ModelConfig {
        ape: true,
        ..model(Chip::Bcm5720)
    };
    let (sim, mut ctrl) = world_fast(cfg);
    sim.with_device(|m, _| m.inject(Fault::ApeLockHeld));
    let pci = ConfigSpace(&sim);
    ctrl.init_pci(&pci).unwrap();
    // Linux ignores the PHY and GPIO lock results; MDIO still works.
    sim.run(ctrl.probe(&sim, &pci)).expect("probe");
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("ApeLock") && e.contains("ignored"))
    );
}

#[test]
fn the_bootcode_handshake_posts_driver_state_with_asf() {
    let cfg = ModelConfig {
        asf: true,
        ..model(Chip::Bcm5720)
    };
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().fw.asf && ctrl.detected().fw.new_handshake);
    let pci = ConfigSpace(&sim);
    sim.run(ctrl.reset(&sim, &pci, ResetKind::Shutdown))
        .expect("halt");
    let st = sim.with_device(|m, _| m.sram(sram::FW_DRV_STATE_MBOX));
    assert_eq!(st, sram::drv_state::UNLOAD_DONE);
    // ASF without an APE: the firmware was paused first.
    assert_eq!(
        sim.with_device(|m, _| m.sram(sram::FW_CMD_MBOX)),
        sram::fwcmd::PAUSE_FW
    );
}

#[test]
fn the_irq_handle_sees_a_vanished_device() {
    let l = live(model(Chip::Bcm5761));
    l.sim.with_device(|m, _| m.vanish());
    let ev = l.irq.take_irq();
    assert!(ev.gone && !ev.ours);
    assert_eq!(
        l.ctrl.process_error().map_err(|e| e.kind()),
        Err(Kind::Gone)
    );
}

/// Every control future is `Send` over `Sync` effects, so a kernel can
/// run it on any executor; sizes are recorded in the README.
#[test]
fn control_futures_are_send() {
    use hw::NopHal;
    use hw::dma::HostDma;
    use hw::testing::{PresetMmio, ZeroConfig, assert_send};
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let regs = PresetMmio(&[(0x68, 0x4201_0000)]);
    let key = hw::PciKey::new(hw::PciId::new(0x14e4, 0x1677));
    let cfg = tg3::Config::for_pci(key).unwrap();
    let mut ctrl = tg3::Controller::new(regs, None, cfg).expect("5751 attaches");
    let pci = ZeroConfig;
    let d = |n: usize, at: u64| D::new(vec![0u8; n], hw::BusAddr(at));
    let mut sb = tg3::StatusBlock::new(d(0x50, 0x1000)).unwrap();
    let mut tx =
        tg3::TxQueue::new(d(8192, 0x10_0000), PresetMmio(&[]), ctrl.tx_caps(), 511).unwrap();
    let r = ctrl.chip().rings;
    let mut rx = tg3::RxQueue::new(
        d(r.std as usize * 32, 0x20_0000),
        d(r.ret as usize * 32, 0x30_0000),
        PresetMmio(&[]),
        r,
        8,
    )
    .unwrap();
    let mut stats = tg3::wire::stats::Stats::default();
    macro_rules! check {
        ($name:literal, $f:expr) => {{
            let f = $f;
            assert_send(&f);
            std::println!("{}: {} bytes", $name, core::mem::size_of_val(&f));
        }};
    }
    check!("probe", ctrl.probe(&hal, &pci));
    check!("read_mac_addr", ctrl.read_mac_addr(&hal));
    check!("reset", ctrl.reset(&hal, &pci, ResetKind::Shutdown));
    check!("check_link", ctrl.check_link(&hal, &pci));
    check!("tick", ctrl.tick(&hal, &mut stats));
    check!("poll_link", ctrl.poll_link(&hal, &pci));
    check!("down", ctrl.down(&hal, &pci));
    check!("up", ctrl.up(&hal, &pci, &mut sb, &mut tx, &mut rx));
    check!(
        "recover",
        ctrl.recover(&hal, &pci, &mut sb, &mut tx, &mut rx)
    );
}
