//! Exynos vendor HCI, UniPro, M-PHY and descriptor scenarios.

mod common;

use common::*;
use hw::{DmaBuffer, Mmio, time::us};
use sim::{DMA_BASE, Sim};
use ufs::{
    Controller, DevQuirks, Error, Fault, Invalid, IssueError, LinkState, Queue, Quirks, Segment,
    State, TaskList, TransferList, Unsupported, Wait,
    exynos::{Action, Reference, Resources, Windows, fmp::Context, regs as r},
    platform::Series,
    quirks::ufs_vendor,
    wire::{
        desc::{attr_idn, ref_clk},
        uic::{PaLayerAttr, attr},
        upiu::{TaskRequest, tm_function},
        utrd::{DataDirection, Utrd},
    },
};
use ufs_model::exynos::{ExynosModel, Fault as Inject, HCI, ModelConfig as Model, PMA};

fn start<R: Resources<Action>>(s: &ESim, c: &mut ECtrl<R>) -> ufs::Result<()> {
    let mut list = make_list(s, c);
    let mut dev = make_dev(s, c);
    let mut tasks = exynos_tasks(s, c);
    s.run(c.bring_up(s, &mut list, &mut dev, &mut tasks))?;
    Ok(())
}

fn attached(m: Model) -> (ESim, ECtrl<impl Resources<Action>>) {
    let cfg = exynos_cfg(&m);
    let s = Sim::new(ExynosModel::new(m), DMA_BASE);
    let c = exynos(&s, cfg);
    (s, c)
}

#[test]
fn gs_dual_lane_clock_and_phy_retrain_after_link_failure() {
    let mut m = Model::default();
    m.host.manufacturer_id = ufs_vendor::SAMSUNG;
    let mut cfg = exynos_cfg(&m);
    cfg.program_reference = true;
    let s = Sim::new(ExynosModel::new(m), DMA_BASE);
    let mut c = exynos(&s, cfg);
    s.with_device(|m, _| m.host_mut().inject(ufs_model::Fault::LinkStartupFail(1)));
    start(&s, &mut c).unwrap();
    let platform = c.platform();
    let windows = platform.windows();
    assert_eq!((platform.available(), platform.connected()), (2, 2));
    assert_eq!(c.link(), LinkState::Active);
    assert_eq!(
        (
            c.pwr_info().gear_tx,
            c.pwr_info().lane_tx,
            c.pwr_info().hs_rate
        ),
        (4, 2, 2)
    );
    assert!(
        c.quirks()
            .contains(Quirks::BROKEN_AUTO_HIBERN8 | Quirks::SKIP_DEF_UNIPRO_TIMEOUT_SETTING)
    );
    assert!(
        !c.quirks()
            .intersects(Quirks::PRDT_BYTE_GRAN | Quirks::BROKEN_REQ_LIST_CLR)
    );
    assert!(
        !c.dev_quirks()
            .contains(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS)
    );
    assert_eq!(windows.hci.read(r::HCI_1US_TO_CNT_VAL), 224);
    assert_eq!(windows.hci.read(r::HCI_UTRL_NEXUS_TYPE), !1);
    assert_eq!(windows.unipro.read(r::UNIP_COMP_CLK_PERIOD), 71);
    assert_eq!(windows.unipro.read(r::UNIP_PA_TXHSADAPTTYPE), 1);
    assert_eq!(windows.unipro.read(r::UNIP_PA_HIBERN8TIME), 2);
    assert_eq!(windows.unipro.read(r::UNIP_PA_PEERRXHSADAPTINITIAL), 0x82);
    assert_eq!(windows.unipro.read(r::UNIP_PA_PEERRXHSADAPTREFRESH), 7);
    assert_eq!(windows.unipro.read(r::UNIP_COMP_AXI_AUX_FIELD), 0x0f00_0000);
    s.with_device(|m, _| {
        assert_eq!(m.calibrations(), 2);
        assert_eq!(
            m.actions(),
            &[Action::PhyPower(true), Action::Coherent(true)]
        );
        assert_eq!(m.host().attr(attr_idn::REF_CLK_FREQ), ref_clk::MHZ_38_4);
        for lane in 0..2 {
            assert_eq!(m.pcs(lane, r::PCS_TX_PERIOD), Some(4));
            assert_eq!(m.pcs(lane + 4, r::PCS_RX_PERIOD), Some(4));
            assert_eq!(m.pcs(lane, r::PCS_RX_PERIOD), None);
            assert_eq!(m.pcs(lane + 4, r::PCS_TX_PERIOD), None);
        }
    });
    assert_eq!(
        count_writes(&s.trace(), PMA + r::PMA_TRSV_804.offset + 0x800),
        2
    );
}

#[test]
fn only_the_connected_lane_wakes() {
    let mut m = Model {
        reference: Reference::Mhz26,
        mclk: 156_250_000,
        ..Model::default()
    };
    m.host.lanes = 1;
    m.host.max_hs_gear = 3;
    let mut cfg = exynos_cfg(&m);
    cfg.limits.series = Series::A;
    let s = Sim::new(ExynosModel::new(m), DMA_BASE);
    let mut c = exynos(&s, cfg);
    start(&s, &mut c).unwrap();
    assert_eq!((c.platform().available(), c.platform().connected()), (2, 1));
    assert_eq!((c.pwr_info().gear_rx, c.pwr_info().hs_rate), (3, 1));
    assert_eq!(c.platform().windows().unipro.read(r::PCS_REF_CLOCK), 0x12);
    let clkstop = || s.mmio().read32(HCI + r::HCI_CLKSTOP_CTRL.offset);
    s.run(c.hibern8_enter(&s)).unwrap();
    assert_eq!(clkstop() & 0x17, 0x17);
    let before = s.now();
    s.run(c.hibern8_exit(&s)).unwrap();
    assert!(s.now().since(before) >= us(10));
    assert_eq!(clkstop() & 0x17, 0);
    let trace = s.trace();
    let values = |reg: hw::Reg<u32>, lane| {
        writes(&trace, PMA + reg.offset + lane * 0x800usize)
            .into_iter()
            .map(|(_, v)| v)
            .collect::<Vec<_>>()
    };
    assert_eq!(values(r::PMA_RX_SQUELCH, 0), [8, 0]);
    assert_eq!(values(r::PMA_RX_SQUELCH, 1), [8]);
    assert_eq!(values(r::PMA_RX_POWER, 0), [0x3a, 0x30]);
    assert_eq!(values(r::PMA_RX_POWER, 1), [0x3a]);
    assert_eq!(values(r::PMA_TRSV_POWER, 1), [0x30, 0x33, 0x32, 0x22]);
    s.run(c.config_pwr_mode(&s, &PaLayerAttr::AFTER_LINK_STARTUP, false))
        .unwrap();
    assert!(!c.pwr_info().any_fast());
    assert_eq!(s.run(c.dme_get(&s, attr::PA_RXGEAR)), Ok(1));
}

#[test]
fn reset_and_calibration_timeouts_precede_link_startup() {
    for (f, expected) in [
        (Inject::Reset, Wait::HostReset),
        (Inject::Calibration(0), Wait::PhyCalibration { lane: 0 }),
        (Inject::Calibration(1), Wait::PhyCalibration { lane: 1 }),
    ] {
        let m = Model::default();
        let mut cfg = exynos_cfg(&m);
        cfg.timeouts.reset = cfg.timeouts.reset.with_limit(us(25));
        cfg.timeouts.calibration = cfg.timeouts.calibration.with_limit(us(160));
        let s = Sim::new(ExynosModel::new(m), DMA_BASE);
        let mut c = exynos(&s, cfg);
        s.with_device(|m, _| m.inject(f));
        let result = start(&s, &mut c);
        assert!(
            matches!(result, Err(Error::Timeout {waiting_for,..}) if waiting_for==expected),
            "{result:?}"
        );
        assert!(!s.with_device(|m, _| m.host().link_up()));
        if f != Inject::Reset {
            assert_ne!(
                c.platform().windows().hci.read(r::HCI_FORCE_HCS) & r::MPHY_APBCLK_STOP_EN,
                0
            );
        }
        s.with_device(|m, _| m.clear_faults());
        start(&s, &mut c).unwrap();
    }
}

#[test]
fn invalid_lane_counts_and_failed_post_change_tear_down_the_link() {
    let (s, mut c) = attached(Model::default());
    s.with_device(|m, _| m.inject(Inject::AvailableLanes));
    assert_eq!(
        s.run(c.enable(&s)),
        Err(Error::Unsupported(Unsupported::Lanes { rx: 0, tx: 2 }))
    );
    s.with_device(|m, _| {
        m.clear_faults();
        m.inject(Inject::ActiveLanes);
    });
    assert_eq!(
        start(&s, &mut c),
        Err(Error::Unsupported(Unsupported::Lanes { rx: 0, tx: 2 }))
    );
    assert_eq!(c.link(), LinkState::Broken);
    assert_eq!(c.state(), State::EhScheduledFatal);
    let (s, mut c) = attached(Model {
        available: 1,
        ..Model::default()
    });
    assert_eq!(start(&s, &mut c), Err(Error::Device(Fault::LinkBroken)));
}

#[test]
fn kdn_provider_retries_partial_preparation_and_restores_after_power_off() {
    let (s, mut c) = attached(Model {
        kdn: true,
        ..Model::default()
    });
    s.with_device(|m, _| {
        m.inject(Inject::Resource(Action::ConfigureKdn));
        m.inject(Inject::Resource(Action::PhyPower(false)));
    });
    assert_eq!(s.run(c.enable(&s)), Err(Error::Device(Fault::Resource)));
    assert!(s.with_device(|m, _| m.phy_powered()));
    start(&s, &mut c).unwrap();
    s.run(c.power_off(&s)).unwrap();
    assert_eq!(c.link(), LinkState::Off);
    assert!(!s.with_device(|m, _| m.phy_powered()));
    start(&s, &mut c).unwrap();
    s.with_device(|m, _| {
        let count = |op| m.actions().iter().filter(|&&a| a == op).count();
        assert_eq!(count(Action::PhyPower(true)), 2);
        assert_eq!(count(Action::ConfigureKdn), 3);
        assert_eq!(count(Action::RestoreSlots), 2);
    });
}

#[test]
fn task_nexus_survives_multiple_outstanding_tasks() {
    let (s, mut c) = attached(Model {
        fixed_prdt: false,
        ..Model::default()
    });
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = exynos_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let req = |function| TaskRequest {
        lun: 0,
        task_tag: 0,
        function,
        target_tag: 1,
        param3: 0,
    };
    let unit = tasks.issue(&s, req(tm_function::LOGICAL_RESET)).unwrap();
    let one = tasks.issue(&s, req(tm_function::QUERY_TASK)).unwrap();
    let set = tasks.issue(&s, req(tm_function::CLEAR_TASK_SET)).unwrap();
    assert_eq!((unit, one, set), (0, 1, 2));
    let nexus = || s.mmio().read32(HCI + r::HCI_UTMRL_NEXUS_TYPE.offset);
    assert_eq!(nexus() & 7, 2);
    s.run(tasks.clear(&s, c.timeouts(), set)).unwrap();
    s.advance(ms(1));
    assert!(tasks.take(&s, set).is_none());
    assert_eq!(tasks.take(&s, one).unwrap().0, 0);
    assert_eq!(tasks.take(&s, unit).unwrap().0, 0);
    s.run(c.task_management(&s, &mut tasks, 0, ufs::Tag(1), tm_function::ABORT_TASK))
        .unwrap();
    assert_eq!(nexus() & 7, 3);
    assert!(matches!(
        TaskList::new(1, c.quirks(), s.mmio(), s.alloc(1024, 1024)),
        Err(Invalid::Nexus)
    ));
}

#[test]
fn byte_granular_length_limits_and_command_clear() {
    let (s, mut c) = attached(Model {
        fixed_prdt: false,
        kdn: true,
        ..Model::default()
    });
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = exynos_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let q = c.quirks();
    assert!(q.contains(Quirks::FMP_PRDT | Quirks::PRDT_BYTE_GRAN | Quirks::BROKEN_REQ_LIST_CLR));
    let lc = c.list_config(512).unwrap();
    let result = TransferList::new(
        lc,
        s.mmio(),
        s.alloc(lc.utrl_bytes(), 1024),
        s.alloc(128, 128),
    );
    assert!(matches!(
        result,
        Err(Error::Invalid(Invalid::PrdtCapacity(512)))
    ));
    let u = Utrd::decode(&list.ucds().utrd(1, DataDirection::DeviceToHost, true, 3));
    assert_eq!(
        (
            u.prd_table_length,
            u.prd_table_offset,
            u.response_upiu_offset
        ),
        (384, 1024, 512)
    );
    let tag = list.reserve().unwrap();
    let buf = alloc(&s, 4096);
    s.with_device(|m, _| m.host_mut().inject(ufs_model::Fault::Hold));
    list.issue(
        &s,
        tag,
        0,
        &scsi::Command::read10(0, 1, false, 4096),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    s.advance(ms(1));
    assert_eq!(s.with_device(|m, _| m.host().held()), 1);
    s.run(list.clear(&s, c.timeouts(), tag)).unwrap();
    assert_eq!(s.with_device(|m, _| m.host().held()), 0);
    assert_eq!(list.in_flight(), 0);
}

#[test]
fn extended_entries_never_fall_back_to_unprotected_io() {
    for kdn in [false, true] {
        let (s, mut c) = attached(Model {
            kdn,
            ..Model::default()
        });
        let mut list = make_list(&s, &c);
        let mut tasks = exynos_tasks(&s, &c);
        let mut dev = make_dev(&s, &c);
        s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        let tag = list.reserve().unwrap();
        let buf = alloc(&s, 8192);
        let both = [
            Segment::new(buf.bus_addr(), 4096),
            Segment::new(buf.bus_addr_at(4096), 4096),
        ];
        let read = scsi::Command::read10(2, 2, false, 4096);
        let valid = Context {
            slot: 14,
            dun: 0x0102_0304_0506_0708,
        };
        assert_eq!(
            list.issue(&s, tag, 0, &read, false, &[seg(&buf)]),
            Err(IssueError::SegmentTooLarge)
        );
        for invalid in [
            Context { slot: 15, ..valid },
            Context {
                dun: u64::MAX,
                ..valid
            },
        ] {
            assert_eq!(
                list.issue_kdn(&s, tag, 0, &read, &both, invalid),
                Err(IssueError::Crypto)
            );
        }
        assert_eq!(
            list.issue_kdn(&s, tag, 0, &read, &both[..1], valid),
            Err(IssueError::Crypto)
        );
        assert_eq!(list.in_flight(), 0);
        let result = list.issue_kdn(&s, tag, 0, &read, &both, valid);
        if !kdn {
            assert_eq!(result, Err(IssueError::Crypto));
            continue;
        }
        result.unwrap();
        assert!(
            wait_tag(&s, &mut list, tag, ms(1))
                .unwrap()
                .outcome(c.quirks())
                .is_good()
        );
        let off = list.ucds().ucd_size() * usize::from(tag.0) + 1024;
        let mut entry = [0u8; 128];
        list.ucds().buffer().read_bytes(off, &mut entry);
        assert_eq!(
            u32::from_le_bytes(entry[12..16].try_into().unwrap()),
            0x8038_0fff
        );
        assert_eq!(&entry[16..32], &u128::from(valid.dun).to_be_bytes());
        let tag2 = list.reserve().unwrap();
        assert_eq!(tag, tag2);
        list.issue(&s, tag, 0, &read, false, &both).unwrap();
        assert!(
            wait_tag(&s, &mut list, tag, ms(1))
                .unwrap()
                .outcome(c.quirks())
                .is_good()
        );
        list.ucds().buffer().read_bytes(off, &mut entry);
        assert_eq!(&entry[12..16], &4095u32.to_le_bytes());
        assert_eq!(&entry[16..], &[0; 112]);
    }
}

#[test]
fn invalid_clock_and_segment_capacity_are_rejected() {
    let m = Model::default();
    let mut cfg = exynos_cfg(&m);
    cfg.mclk = 0;
    let windows = Windows {
        hci: hw::testing::ZeroMmio,
        unipro: hw::testing::ZeroMmio,
        pma: hw::testing::ZeroMmio,
    };
    let r = Controller::new_exynos(hw::testing::ZeroMmio, windows, |_| Ok(()), cfg);
    assert!(matches!(r, Err(Error::Invalid(Invalid::Clock(0)))));
    let addr = hw::BusAddr(u64::MAX - 3);
    assert!(ufs::wire::utrd::prdt_entry(addr, 8, true).is_err());
    assert!(ufs::wire::utrd::prdt_entry(addr, 8, false).is_err());
}

#[test]
fn platform_futures_are_send() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio, assert_send},
    };
    fn check<F: Send>(name: &str, f: &F) {
        assert_send(f);
        eprintln!("Exynos {name} {} bytes", size_of_val(f));
        assert!(size_of_val(f) < 16_384);
    }
    let h = NopHal::new();
    let regs = PresetMmio(&[(0, 0x0007_001f)]);
    let windows = Windows {
        hci: ZeroMmio,
        unipro: ZeroMmio,
        pma: ZeroMmio,
    };
    let cfg = exynos_cfg(&Model::default());
    let mut c = Controller::new_exynos(regs, windows, |_| Ok(()), cfg).unwrap();
    let buf = |n| HostDma::new(vec![0; n], sim::BusAddr(0x10_0000));
    let lc = c.list_config(8).unwrap();
    let mut list = TransferList::new(lc, regs, buf(lc.utrl_bytes()), buf(lc.ucd_bytes())).unwrap();
    let mut tasks = TaskList::new_exynos(
        c.nutmrs(),
        c.quirks(),
        regs,
        regs,
        buf(ufs::utmrl_bytes(c.nutmrs())),
    )
    .unwrap();
    let mut dev = c.dev_cmd_slot(buf(Dev::BYTES)).unwrap();
    check("bring_up", &c.bring_up(&h, &mut list, &mut dev, &mut tasks));
    check("power_off", &c.power_off(&h));
    check(
        "err_handler",
        &c.err_handler(&h, &mut list, &mut dev, &mut tasks, &mut |_| {}),
    );
}

#[test]
fn wrong_descriptor_format_never_arms_the_list() {
    let (sim, mut ctrl) = attached(Model {
        kdn: true,
        ..Model::default()
    });
    let mut cfg = ctrl.list_config(4).unwrap();
    cfg.quirks = cfg.quirks.without(Quirks::FMP_PRDT);
    let mut list = TransferList::new(
        cfg,
        sim.mmio(),
        sim.alloc(cfg.utrl_bytes(), 1024),
        sim.alloc(cfg.ucd_bytes(), 128),
    )
    .unwrap();
    let mut tasks = exynos_tasks(&sim, &ctrl);
    let mut dev = make_dev(&sim, &ctrl);
    assert!(matches!(
        sim.run(ctrl.bring_up(&sim, &mut list, &mut dev, &mut tasks)),
        Err(Error::Invalid(Invalid::DescriptorMode))
    ));
    assert!(!list.is_running());
    sim.run(ctrl.power_off(&sim)).unwrap();
}

#[test]
fn optional_host_collection_honors_generic_quirk_and_explicit_flush() {
    use ufs::exynos::maintenance::Collection;
    use ufs::maintenance::{BoosterControl, EXHAUSTED};
    use ufs::wire::desc::flag_idn as flags;
    for assisted in [false, true] {
        let mut model = Model::default();
        model.host.features.manual_gc = assisted;
        model.host.features.booster = Some(ufs_model::Booster {
            lun: None,
            units: 32,
            preserve: true,
            resize: false,
        });
        let mut cfg = exynos_cfg(&model);
        cfg.host.board.write_booster = true;
        let s = Sim::new(ExynosModel::new(model), DMA_BASE);
        let mut c = exynos(&s, cfg);
        let mut list = make_list(&s, &c);
        let mut dev = make_dev(&s, &c);
        let mut tasks = exynos_tasks(&s, &c);
        let info = s
            .run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        let mut path = c.maintenance(&s, &mut dev, &mut list, &info).unwrap();
        let buffer = s.run(path.write_booster()).unwrap().unwrap();
        assert_eq!(s.run(path.assisted_gc()), Ok(assisted.then_some(false)));
        assert_eq!(
            s.run(path.resize_status(buffer)),
            Err(Error::Unsupported(Unsupported::Resize))
        );
        s.run(path.set_booster(
            buffer,
            BoosterControl::Enabled {
                manual: true,
                hibern8: true,
            },
        ))
        .unwrap();
        assert_eq!(s.run(path.booster_status(buffer)).unwrap().manual, None);
        s.with_device(|m, _| {
            assert!(!m.host().flag(flags::WB_BUFF_FLUSH_EN));
            assert!(m.host_mut().set_attribute(attr_idn::BKOPS_STATUS, 1));
        });
        let method = if assisted {
            Collection::Assisted
        } else {
            assert_eq!(
                s.run(path.collect(Collection::Assisted, true, None)),
                Err(Error::Unsupported(Unsupported::ManualGc))
            );
            Collection::Background
        };
        assert_eq!(s.run(path.collect(method, true, Some(buffer))), Ok(true));
        s.with_device(|m, _| {
            assert!(m.host().flag(flags::WB_BUFF_FLUSH_EN));
            assert!(m.host().flag(flags::WB_BUFF_FLUSH_DURING_HIBERN8));
            assert_eq!(m.host().flag(flags::BKOPS_EN), !assisted);
        });
        assert_eq!(s.run(path.assisted_gc()), Ok(assisted.then_some(true)));
        assert_eq!(s.run(path.collect(method, false, Some(buffer))), Ok(false));
        s.with_device(|m, _| {
            assert!(!m.host().flag(flags::WB_BUFF_FLUSH_EN));
            assert!(!m.host().flag(flags::WB_BUFF_FLUSH_DURING_HIBERN8));
            assert!(
                m.host_mut()
                    .set_attribute(attr_idn::WB_BUFF_LIFE_TIME_EST, u32::from(EXHAUSTED))
            );
        });
        assert_eq!(
            s.run(path.set_booster(
                buffer,
                BoosterControl::Enabled {
                    manual: false,
                    hibern8: true
                }
            )),
            Err(Error::Device(Fault::BoosterWorn))
        );
    }
}
