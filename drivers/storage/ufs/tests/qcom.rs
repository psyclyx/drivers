//! QUniPro clocks, PHY, link retries and power transitions through the
//! normal UFS controller operations.

mod common;
#[path = "qcom/scale.rs"]
mod scale;

use common::*;
use hw::{Bound, Mmio, time::us};
use sim::{DMA_BASE, Sim};
use ufs::Queue;
use ufs::platform::{IdleTimer, Series};
use ufs::qcom::{Action, Gate, Rates, Reset, Resources, phy::regs as p, regs as r};
use ufs::quirks::ufs_vendor;
use ufs::regs::{self, REG_AUTO_HIBERNATE_IDLE_TIMER as AHIT};
use ufs::wire::{
    desc::{attr_idn, ref_clk},
    uic::{PaLayerAttr, attr},
};
use ufs::{
    Controller, DevQuirks, Error, Fault, Invalid, LinkState, Quirks, State, Unsupported, Wait,
};
use ufs_model::qcom::{Fault as Inject, ModelConfig as Model, PHY, QcomModel};

const LOW: Rates = Rates {
    core: 60_000_000,
    unipro: 37_500_000,
};

fn start<R: Resources<Action>>(s: &QSim, c: &mut QCtrl<R>) -> ufs::Result<()> {
    let mut list = make_list(s, c);
    let mut dev = make_dev(s, c);
    let mut tasks = make_tasks(s, c);
    s.run(c.bring_up(s, &mut list, &mut dev, &mut tasks))?;
    Ok(())
}

fn attached() -> (QSim, QCtrl<impl Resources<Action>>) {
    let m = Model::default();
    let cfg = qcom_cfg(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let c = qunipro(&s, cfg);
    (s, c)
}

#[test]
fn calibrated_dual_lane_series_b_and_link_retry() {
    let (s, mut c) = attached();
    s.with_device(|m, _| m.host_mut().inject(ufs_model::Fault::LinkStartupFail(1)));
    start(&s, &mut c).unwrap();
    assert_eq!(c.platform().revision().major, 3);
    assert_eq!(c.link(), LinkState::Active);
    assert!(c.dev_quirks().contains(DevQuirks::HOST_PA_TACTIVATE));
    assert_eq!(c.max_pwr_info().unwrap().gear_rx, 4);
    let mode = c.pwr_info();
    assert_eq!(
        (mode.gear_rx, mode.gear_tx, mode.hs_rate, mode.lane_rx),
        (3, 3, 2, 2)
    );
    assert_eq!(s.mmio().read(AHIT), IdleTimer::QCOM.raw());
    assert_eq!(s.mmio().read(r::UFS_AH8_CFG), 0x3c);
    assert_eq!(s.mmio().read(r::REG_UFS_CFG1), (1 << 26) | 1);
    assert_eq!(s.mmio().read(r::REG_UFS_SYS1CLK_1US), 180);
    assert_eq!(s.mmio().read32(PHY + p::UFS_PHY_MULTI_LANE_CTRL1.offset), 2);
    assert_eq!(
        s.mmio().read32(PHY + p::QSERDES_COM_VCO_TUNE_MAP.offset),
        0x44
    );
    let trace = s.trace();
    let trims = p::QSERDES_TX_RES_CODE_LANE_OFFSET_RX.offset + PHY;
    for lane in [0, 0x400] {
        assert_eq!(count_writes(&trace, trims + lane), 2);
    }
    s.with_device(|m, _| {
        assert_eq!(m.starts(), 2);
        assert_eq!(m.gates().len(), 12);
        assert_eq!(m.host().unipro(r::DME_VS_CORE_CLK_CTRL), Some(0x8000_0296));
        assert_eq!(m.host().unipro(r::DL_VS_CLK_CFG), Some(0x3ff));
        assert_eq!(m.host().unipro(r::PA_VS_CLK_CFG_REG), Some(0x1ff));
        assert_eq!(
            m.host().unipro(attr::PA_TXHSADAPTTYPE),
            Some(attr::PA_NO_ADAPT)
        );
        assert_eq!(m.host().attr(attr_idn::REF_CLK_FREQ), ref_clk::MHZ_26);
        assert_eq!(
            m.actions().last().unwrap().1,
            Action::Bandwidth(Some(*mode))
        );
    });
    assert_eq!(s.run(c.dme_peer_get(&s, attr::PA_TACTIVATE)), Ok(2));
}

#[test]
fn single_lane_series_a_on_v2_and_disabled_idle() {
    let mut m = Model {
        revision: 0x2021_0003,
        ..Model::default()
    };
    m.host.lanes = 1;
    m.host.manufacturer_id = ufs_vendor::SAMSUNG;
    let mut cfg = qcom_cfg(&m);
    cfg.idle = None;
    cfg.limits.series = Series::A;
    cfg.limits.hs_gear = 2;
    cfg.reference_hz = None;
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut c = qunipro(&s, cfg);
    start(&s, &mut c).unwrap();
    assert_eq!(c.version(), regs::ufshci_version(2, 0));
    assert!(c.quirks().contains(Quirks::BROKEN_UFS_HCI_VERSION));
    assert!(c.quirks().contains(Quirks::BROKEN_AUTO_HIBERN8));
    assert_eq!(s.mmio().read(AHIT), 0);
    assert_eq!(s.mmio().read(r::UFS_AH8_CFG), 0);
    assert_eq!(s.mmio().read32(PHY + p::QSERDES_COM_VCO_TUNE_MAP.offset), 4);
    assert_eq!(
        count_writes(&s.trace(), PHY + p::QSERDES_TX_LANE_MODE_1.offset + 0x400),
        0
    );
    let mode = c.pwr_info();
    assert_eq!((mode.gear_rx, mode.lane_rx, mode.hs_rate), (2, 1, 1));
    s.with_device(|m, _| {
        assert_eq!(m.gates().len(), 10);
        assert_eq!(m.host().unipro(r::DME_VS_CORE_CLK_CTRL), Some(0x8000_0096));
        assert_eq!(m.host().unipro(attr::PA_HIBERN8TIME), Some(2));
        assert_eq!(m.host().attr(attr_idn::REF_CLK_FREQ), ref_clk::MHZ_19_2);
    });
}

#[test]
fn v4_counters_workaround_and_scale_rollback() {
    let m = Model {
        revision: 4 << 28,
        rates: Rates {
            core: 300_000_000,
            unipro: 300_000_000,
        },
        ..Model::default()
    };
    let mut cfg = qcom_cfg(&m);
    cfg.bypass_cfgready = true;
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut c = qunipro(&s, cfg);
    start(&s, &mut c).unwrap();
    let timers = || {
        s.with_device(|m, _| {
            (
                m.host().unipro(r::DME_VS_CORE_CLK_CTRL),
                m.host().unipro(r::PA_VS_CORE_CLK_40NS_CYCLES),
            )
        })
    };
    assert_eq!(timers(), (Some(0x812c_0000), Some(12)));
    s.with_device(|m, _| {
        assert_eq!(m.host().unipro(r::PA_VS_CONFIG_REG1), Some(1 << 23));
        assert_eq!(m.host().unipro(r::PA_VS_CONFIG_REG2), Some(2 << 6));
    });
    s.run(c.scale_clocks(&s, LOW)).unwrap();
    assert_eq!(timers(), (Some(0x8026_0000), Some(2)));
    s.with_device(|m, _| m.inject(Inject::Resource(Action::Rates(cfg.rates))));
    assert_eq!(
        s.run(c.scale_clocks(&s, cfg.rates)),
        Err(Error::Device(Fault::Resource))
    );
    assert_eq!(timers(), (Some(0x8026_0000), Some(2)));
    assert_eq!(s.mmio().read(r::REG_UFS_SYS1CLK_1US), 60);
    assert_eq!(c.platform().rates(), LOW);
    assert_eq!(c.link(), LinkState::Active);
    s.run(c.scale_clocks(&s, cfg.rates)).unwrap();
    assert_eq!(timers(), (Some(0x812c_0000), Some(12)));
    assert_eq!(s.mmio().read(AHIT), IdleTimer::QCOM.raw());
    assert_eq!(s.with_device(|m, _| m.rates()), cfg.rates);
}

#[test]
fn toggling_high_speed_gates_device_reference_after_reported_guard_time() {
    let (s, mut c) = attached();
    start(&s, &mut c).unwrap();
    let fast = *c.pwr_info();
    let now = s.now();
    s.run(c.config_pwr_mode(&s, &PaLayerAttr::AFTER_LINK_STARTUP, false))
        .unwrap();
    assert!(s.now().since(now) >= us(47));
    assert_eq!(s.mmio().read(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN, 0);
    s.run(c.config_pwr_mode(&s, &fast, false)).unwrap();
    assert_ne!(s.mmio().read(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN, 0);
}

#[test]
fn no_power_or_clock_change_with_a_command_in_flight() {
    let (s, mut c) = attached();
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let buf = alloc(&s, 4096);
    let tag = list.reserve().unwrap();
    list.issue(
        &s,
        tag,
        0,
        &scsi::Command::read10(0, 1, false, 4096),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    assert_eq!(
        s.run(c.scale_clocks(&s, LOW)),
        Err(Error::Device(Fault::Busy))
    );
    assert_eq!(s.run(c.power_off(&s)), Err(Error::Device(Fault::Busy)));
    // The data completion must preempt the already armed 5 ms idle timer.
    s.advance(us(20));
    assert!(list.take(&s, tag).is_some());
    s.run(c.power_off(&s)).unwrap();
    assert_eq!(c.state(), State::Reset);
    assert!(s.with_device(|m, _| m.gates().is_empty()));
    assert_eq!(
        s.run(c.scale_clocks(&s, LOW)),
        Err(Error::Invalid(Invalid::LinkState))
    );
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    round_trip(&s, &mut list);
}

#[test]
fn automatic_hibernation_wakes_on_command_and_reports_unsolicited_errors() {
    let (s, mut c) = attached();
    start(&s, &mut c).unwrap();
    s.tick();
    s.advance(ms(6));
    assert!(s.with_device(|m, _| m.automatic()));
    assert_eq!(s.run(c.dme_get(&s, attr::PA_RXGEAR)), Ok(3));
    assert!(!s.with_device(|m, _| m.automatic()));
    s.run(c.hibern8_enter(&s)).unwrap();
    assert_eq!(s.mmio().read(AHIT), 0);
    s.run(c.hibern8_exit(&s)).unwrap();
    let delayed = ufs::Irq {
        is: regs::Intr(regs::UIC_HIBERNATE_EXIT),
        uic: None,
    };
    assert!(!c.on_irq(delayed));
    s.with_device(|m, _| m.inject(Inject::AutoHibern8));
    s.tick();
    s.advance(ms(6));
    let irq = c.irq_handle().take_irq();
    assert!(irq.uic_event());
    assert!(c.on_irq(irq));
    assert_eq!(c.link(), LinkState::Broken);
    assert_eq!(c.state(), State::EhScheduledFatal);
}

#[test]
fn automatic_hibernation_error_survives_an_intervening_control_request() {
    let (s, mut c) = attached();
    start(&s, &mut c).unwrap();
    s.with_device(|m, _| m.inject(Inject::AutoHibern8));
    s.tick();
    s.advance(ms(6));
    assert_eq!(
        s.run(c.dme_get(&s, attr::PA_RXGEAR)),
        Err(Error::Device(Fault::LinkBroken))
    );
    assert_eq!(c.state(), State::EhScheduledFatal);
}

#[test]
fn pcs_timeout_releases_supplies_and_tx_timeout_can_reset() {
    for (fault, expected) in [(Inject::Pcs, Wait::Pcs), (Inject::TxFsm, Wait::TxHibern8)] {
        let m = Model::default();
        let mut cfg = qcom_cfg(&m);
        cfg.timeouts.pcs = Bound::new(ms(1), us(10));
        cfg.timeouts.tx = Bound::new(ms(1), us(25));
        let s = Sim::new(QcomModel::new(m), DMA_BASE);
        let mut c = qunipro(&s, cfg);
        s.with_device(|m, _| m.inject(fault));
        let result = s
            .run_within(ms(10), c.enable(&s))
            .expect("bounded PHY wait");
        assert!(
            matches!(result, Err(Error::Timeout { waiting_for, .. }) if waiting_for == expected),
            "{result:?}"
        );
        if fault == Inject::Pcs {
            assert!(s.with_device(|m, _| m.gates().is_empty()));
        }
        s.with_device(|m, _| m.clear_faults());
        start(&s, &mut c).unwrap();
    }
}

#[test]
fn failed_gates_unwind_in_reverse_and_shutdown_can_resume() {
    for gate in [Gate::Analog, Gate::Pll, Gate::ReferenceParent, Gate::Tx(1)] {
        let (s, mut c) = attached();
        s.with_device(|m, _| m.inject(Inject::Resource(Action::Gate(gate, true))));
        assert_eq!(s.run(c.enable(&s)), Err(Error::Device(Fault::Resource)));
        assert!(s.with_device(|m, _| m.gates().is_empty()));
        start(&s, &mut c).unwrap();
        s.with_device(|m, _| m.inject(Inject::Resource(Action::Gate(gate, false))));
        assert_eq!(s.run(c.power_off(&s)), Err(Error::Device(Fault::Resource)));
        s.run(c.power_off(&s)).unwrap();
        assert!(s.with_device(|m, _| m.gates().is_empty()));
    }
}

#[test]
fn reset_holds_survive_early_wakes() {
    let (s, mut c) = attached();
    let h = probe::FaultyHal::new(&s).early_sleeps(2);
    s.run(c.enable(&h)).unwrap();
    s.with_device(|m, _| {
        let a = m.actions();
        for (i, line, duration) in [(0, Reset::Device, us(10)), (2, Reset::Host, us(200))] {
            assert_eq!(a[i].1, Action::Reset(line, true));
            assert_eq!(a[i + 1].1, Action::Reset(line, false));
            assert!(a[i + 1].0.since(a[i].0) >= duration);
        }
        assert!(a[4].0.since(a[3].0) >= ms(1));
    });
}

#[test]
fn dropped_reset_write_ends_with_a_silent_phy() {
    let m = Model::default();
    let cfg = qcom_cfg(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mmio = probe::Faulty::new(
        s.mmio(),
        probe::fault::DropWrites {
            offset: r::REG_UFS_CFG1.offset,
        },
    );
    let mut c =
        Controller::new_qcom(&mmio, mmio.window(PHY), QcomModel::provider(&s), cfg).unwrap();
    // Like Linux, nobody looks whether the bit has stuck.
    assert!(matches!(
        s.run(c.enable(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Pcs,
            ..
        })
    ));
    assert!(s.with_device(|m, _| m.gates().is_empty()));
}

#[test]
fn invalid_revision_and_clocks_never_touch_phy_or_provider() {
    let m = Model {
        revision: 5 << 28,
        ..Model::default()
    };
    let mut cfg = qcom_cfg(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let attach = |cfg| {
        Controller::new_qcom(
            s.mmio(),
            hw::Window::new(s.mmio(), PHY),
            QcomModel::provider(&s),
            cfg,
        )
        .err()
    };
    assert_eq!(
        attach(cfg),
        Some(Error::Unsupported(Unsupported::Revision(5 << 28)))
    );
    cfg.reference_hz = Some(1);
    assert_eq!(attach(cfg), Some(Error::Invalid(Invalid::Clock(1))));
    cfg.limits.lanes = 3;
    assert_eq!(attach(cfg), Some(Error::Invalid(Invalid::LinkLimits)));
    assert!(s.with_device(|m, _| m.actions().is_empty()));
}

#[test]
fn platform_futures_are_send() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio, assert_send},
    };
    fn check<F>(name: &str, f: &F)
    where
        F: Send,
    {
        assert_send(f);
        eprintln!("QUniPro {name} {} bytes", size_of_val(f));
        assert!(size_of_val(f) < 16_384);
    }
    let h = NopHal::new();
    let regs = PresetMmio(&[(0, 0x0007_001f), (0xe4, 0x3000_0000)]);
    let cfg = qcom_cfg(&Model::default());
    let buf = |n| HostDma::new(vec![0; n], sim::BusAddr(0x10_0000));
    let mut c = Controller::new_qcom(regs, ZeroMmio, |_| Ok(()), cfg).unwrap();
    let lc = c.list_config(8).unwrap();
    let mut list =
        ufs::TransferList::new(lc, regs, buf(lc.utrl_bytes()), buf(lc.ucd_bytes())).unwrap();
    let mut dev = c.dev_cmd_slot(buf(Dev::BYTES)).unwrap();
    let mut tasks = ufs::TaskList::new(
        c.nutmrs(),
        c.quirks(),
        regs,
        buf(ufs::utmrl_bytes(c.nutmrs())),
    )
    .unwrap();
    check("bring_up", &c.bring_up(&h, &mut list, &mut dev, &mut tasks));
    check("scale_clocks", &c.scale_clocks(&h, LOW));
    check("power_off", &c.power_off(&h));
    check(
        "err_handler",
        &c.err_handler(&h, &mut list, &mut dev, &mut tasks, &mut |_| {}),
    );
}

#[test]
fn ice_requires_both_controller_capability_and_supported_algorithm() {
    let cfg = qcom_cfg(&Model::default());
    let s = Sim::new(QcomModel::new(Model::default()), DMA_BASE);
    assert_eq!(
        with_ice(&s, cfg).err(),
        Some(Error::Unsupported(Unsupported::Crypto))
    );
    let m = Model {
        ice: Some(qcom_ice_model::ModelConfig {
            capabilities: vec![0x30101],
            ..Default::default()
        }),
        ..Model::default()
    };
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    assert_eq!(
        with_ice(&s, cfg).err(),
        Some(Error::Unsupported(Unsupported::Ice(
            qcom_ice::Unsupported::Algorithm
        )))
    );
    assert!(s.with_device(|m, _| m.actions().is_empty()));
    let mut blocked = cfg;
    blocked.host.quirks |= Quirks::BROKEN_CRYPTO_ENABLE;
    assert_eq!(
        with_ice(&s, blocked).err(),
        Some(Error::Unsupported(Unsupported::Crypto))
    );
}

#[test]
fn ice_failures_do_not_fall_back_to_cleartext() {
    use qcom_ice_model as ice;
    let cfg = qcom_cfg(&Model::default());
    let s = Sim::new(
        QcomModel::new(Model {
            ice: Some(ice::ModelConfig::default()),
            ..Model::default()
        }),
        DMA_BASE,
    );
    let mut c = with_ice(&s, cfg).unwrap();
    s.with_device(|m, _| m.ice_mut().unwrap().inject(ice::Fault::Stuck));
    assert!(matches!(
        start(&s, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Ice,
            ..
        })
    ));
    assert!(s.with_device(|m, _| m.gates().is_empty()));
    s.with_device(|m, _| {
        m.ice_mut().unwrap().clear_faults();
        m.inject(Inject::RejectCrypto);
    });
    assert_eq!(start(&s, &mut c), Err(Error::Device(Fault::CryptoEnable)));
    let action = Action::Ice(c.platform().profile());
    s.with_device(|m, _| {
        m.clear_faults();
        m.inject(Inject::Resource(action));
    });
    assert_eq!(start(&s, &mut c), Err(Error::Device(Fault::Resource)));
    s.run(c.power_off(&s)).unwrap();
    assert!(s.with_device(|m, _| m.gates().is_empty()));
}

#[test]
fn ice_invalid_descriptors_never_ring_the_doorbell() {
    use qcom_ice::Context;
    use qcom_ice_model as ice;
    for enabled in [false, true] {
        let m = Model {
            ice: Some(ice::ModelConfig::default()),
            ..Model::default()
        };
        let cfg = qcom_cfg(&m);
        let s = Sim::new(QcomModel::new(m), DMA_BASE);
        // Use the regular constructor on a capable controller as well.
        let map = |offset| hw::Window::new(s.mmio(), offset);
        let provider = QcomModel::provider(&s);
        let mut c = if enabled {
            let engine = qcom_ice::Engine::new(map(ufs_model::qcom::ICE), qcom_ice::Config::LINUX);
            Controller::new_qcom_with_ice(s.mmio(), map(PHY), engine, provider, cfg)
        } else {
            Controller::new_qcom(s.mmio(), map(PHY), provider, cfg)
        }
        .unwrap();
        let mut list = make_list(&s, &c);
        let mut dev = make_dev(&s, &c);
        let mut tasks = make_tasks(&s, &c);
        s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        let tag = list.reserve().unwrap();
        let valid = Context {
            slot: 2,
            data_unit: 4096,
            dun: 7,
        };
        for (ctx, bytes) in [
            (Context { slot: 16, ..valid }, 8192),
            (
                Context {
                    dun: u64::MAX,
                    ..valid
                },
                8192,
            ),
            (
                Context {
                    data_unit: 1024,
                    ..valid
                },
                8192,
            ),
            (valid, 4096),
            (valid, if enabled { 4095 } else { 8192 }),
        ] {
            let payload = alloc(&s, bytes);
            assert_eq!(
                list.issue_ice(
                    &s,
                    tag,
                    0,
                    &scsi::Command::read10(0, 2, false, 4096),
                    &[seg(&payload)],
                    ctx
                ),
                Err(ufs::IssueError::Crypto)
            );
            assert_eq!(list.in_flight(), 0);
        }
        list.release(tag);
        s.run(c.power_off(&s)).unwrap();
    }
}

#[test]
fn managed_ice_and_hwkm_recover_without_reusing_old_bindings() {
    use qcom_hwkm_model::Injection;
    use qcom_ice::{Context, keys::Update};
    use ufs::{IssueError, Transport};
    let cfg = Model {
        ice: Some(qcom_ice_model::ModelConfig::default()),
        ..Model::default()
    };
    let host = qcom_cfg(&cfg);
    let s = Sim::new(QcomModel::new(cfg), DMA_BASE);
    let mut c = with_ice(&s, host).unwrap();
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let km = Sim::new(
        qcom_hwkm_model::Model::new(qcom_hwkm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let (mut master, mut keys) = qcom_hwkm_model::attach(
        &km,
        c.platform().profile().unwrap(),
        qcom_hwkm::Config::HOLI,
    );
    let install = || qcom_ice::keys::Update::Install {
        slot: 2,
        data_unit: 4096,
        key: qcom_hwkm::Wrapped::parse(&[0; 68]).unwrap(),
    };

    km.run(keys.start(&mut master, &km)).unwrap();
    list.invalidate_ice().unwrap();
    let ctx = Context {
        slot: 2,
        data_unit: 4096,
        dun: 16,
    };
    let cmd = scsi::Command::read10(2, 1, false, 4096);
    let data = alloc(&s, 4096);
    let tag = list.reserve().unwrap();
    let issue = |list: &mut ufs::TransferList<QM, _>, t, context| {
        list.issue_ice(&s, t, 0, &cmd, &[seg(&data)], context)
    };
    assert_eq!(issue(&mut list, tag, ctx), Err(IssueError::Crypto));
    km.run(list.update_ice(&km, &mut keys, install())).unwrap();
    assert!(keys.live(2));
    assert_eq!(
        issue(
            &mut list,
            tag,
            Context {
                data_unit: 512,
                ..ctx
            }
        ),
        Err(IssueError::Crypto)
    );
    issue(&mut list, tag, ctx).unwrap();
    assert_eq!(
        km.run(list.update_ice(&km, &mut keys, Update::Evict(2))),
        Err(Fault::Busy.into())
    );
    assert!(
        wait_tag(&s, &mut list, tag, ms(1))
            .unwrap()
            .outcome(c.quirks())
            .is_good()
    );
    km.with_device(|d, _| d.inject(Injection::Busy));
    {
        let mut f = core::pin::pin!(list.update_ice(&km, &mut keys, install()));
        assert!(hw::exec::step(f.as_mut()).is_pending());
    }
    assert_eq!(list.ice_pending(), Some(2));
    let tag = list.reserve().unwrap();
    assert_eq!(issue(&mut list, tag, ctx), Err(IssueError::Crypto));
    km.with_device(|d, _| d.clear_faults());
    km.run(keys.recover(&km)).unwrap();
    assert!(!keys.live(2));
    km.run(list.update_ice(&km, &mut keys, install())).unwrap();
    assert_eq!(list.ice_pending(), None);
    list.release(tag);
    s.run(c.power_off(&s)).unwrap();
    assert!(list.on_stop().is_empty());
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let tag = list.reserve().unwrap();
    assert_eq!(issue(&mut list, tag, ctx), Err(IssueError::Crypto));
    km.run(list.update_ice(&km, &mut keys, install())).unwrap();
    issue(&mut list, tag, ctx).unwrap();
    assert!(
        wait_tag(&s, &mut list, tag, ms(1))
            .unwrap()
            .outcome(c.quirks())
            .is_good()
    );
    km.run(list.update_ice(&km, &mut keys, Update::Evict(2)))
        .unwrap();
    assert!(!keys.live(2));
    km.run(keys.stop(&km)).unwrap();
    s.run(c.power_off(&s)).unwrap();
    s.with_device(|d, _| assert_eq!(d.encrypted().len(), 2));
    km.with_device(|d, _| assert_eq!(d.violations(), 0));
}
