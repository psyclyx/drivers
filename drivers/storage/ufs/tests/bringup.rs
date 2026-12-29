//! Bring-up scenarios against the model: legacy and the control-path
//! pieces (UIC, query requests, descriptors, power modes).

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use ufs::ctrl::{Idn, LinkState, State};
use ufs::regs;
use ufs::wire::desc::{attr_idn, desc_idn, flag_idn, query_opcode};
use ufs::wire::uic::{attr, pwr_mode};
use ufs::{Error, Wait};
use ufs_model::{Executed, Fault, ModelConfig};

#[test]
fn legacy_bring_up_reads_descriptors_and_gears_up() {
    let (sim, ctrl, list, _dev, tasks, info) = ready(ModelConfig::default());
    assert_eq!(ctrl.state(), State::Operational);
    assert_eq!(ctrl.link(), LinkState::Active);
    assert!(list.is_running() && tasks.is_running());
    assert_eq!(info.model(), "halos-ufs model");
    assert_eq!(info.device.manufacturer_id, 0x0145);
    assert_eq!(info.device.queue_depth, 32);
    assert_eq!(info.geometry.max_lu_supported(), Some(8));
    let m = ctrl.max_pwr_info().expect("max power mode");
    assert_eq!((m.gear_rx, m.gear_tx, m.lane_rx), (4, 4, 2));
    assert_eq!(*ctrl.pwr_info(), m);
    sim.with_device(|d, _| {
        assert_eq!(
            d.unipro(attr::PA_PWRMODE),
            Some(pwr_mode::encode(pwr_mode::FAST_MODE, pwr_mode::FAST_MODE))
        );
        assert_eq!(d.unipro(attr::PA_RXGEAR), Some(4));
        assert!(!d.flag(flag_idn::FDEVICEINIT), "fDeviceInit cleared");
        // NOP OUT came before the first query.
        let first = d
            .executed()
            .iter()
            .position(|e| matches!(e, Executed::Nop { .. }));
        let q = d
            .executed()
            .iter()
            .position(|e| matches!(e, Executed::Query { .. }));
        assert!(first < q);
    });
    let t = sim.trace();
    let hce = find_write(&t, regs::REG_CONTROLLER_ENABLE.offset, |v| v & 1 != 0).unwrap();
    let ls = find_write(&t, regs::REG_UIC_COMMAND.offset, |v| v == 0x16).unwrap();
    let base = find_write(&t, regs::REG_UTP_TRANSFER_REQ_LIST_BASE_L.offset, |_| true).unwrap();
    let rs = find_write(&t, regs::REG_UTP_TRANSFER_REQ_LIST_RUN_STOP.offset, |v| {
        v == 1
    })
    .unwrap();
    let db = find_write(&t, regs::REG_UTP_TRANSFER_REQ_DOOR_BELL.offset, |_| true).unwrap();
    assert!(hce < ls && ls < base && base < rs && rs < db);
    assert_eq!(
        count_writes(&t, regs::REG_UFS_MEM_CFG.offset),
        0,
        "no MCQ in legacy mode"
    );
}

#[test]
fn hce_that_never_sets_fails_after_three_tries() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::HceStuck));
    let r = sim.run(ctrl.enable(&sim));
    assert_eq!(r, Err(Error::Device(ufs::Fault::EnableFailed)));
    let hce_sets = writes(&sim.trace(), regs::REG_CONTROLLER_ENABLE.offset)
        .iter()
        .filter(|(_, v)| v & 1 != 0)
        .count();
    assert_eq!(hce_sets, 3);
}

#[test]
fn link_startup_retries_then_succeeds() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::LinkStartupFail(2)));
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.run(ctrl.link_startup(&sim)).unwrap();
    let t = sim.trace();
    assert_eq!(
        writes(&t, regs::REG_UIC_COMMAND.offset)
            .iter()
            .filter(|(_, v)| *v == 0x16)
            .count(),
        3
    );
    // The controller was re-enabled between attempts.
    assert!(
        writes(&t, regs::REG_CONTROLLER_ENABLE.offset)
            .iter()
            .filter(|(_, v)| v & 1 != 0)
            .count()
            >= 3
    );
    assert_eq!(ctrl.link(), LinkState::Active);
}

#[test]
fn link_startup_gives_up_after_four_attempts() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::LinkStartupFail(10)));
    sim.run(ctrl.enable(&sim)).unwrap();
    let r = sim.run(ctrl.link_startup(&sim));
    assert!(
        matches!(r, Err(Error::Device(ufs::Fault::Uic { opcode: 0x16, .. }))),
        "{r:?}"
    );
    assert_eq!(
        writes(&sim.trace(), regs::REG_UIC_COMMAND.offset)
            .iter()
            .filter(|(_, v)| *v == 0x16)
            .count(),
        4
    );
}

#[test]
fn stuck_fdeviceinit_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut list = make_list(&sim, &ctrl);
    let mut dev = make_dev(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    sim.with_device(|d, _| d.inject(Fault::DeviceInitStuck));
    let r = sim.run(ctrl.bring_up(&sim, &mut list, &mut dev, &mut tasks));
    assert_eq!(r.unwrap_err(), Error::Device(ufs::Fault::DeviceInitPending));
    // The fDeviceInit poll runs under `hw::wait::Paced`: one wait event.
    let events = sim.events();
    assert!(
        events
            .iter()
            .any(|e| e.starts_with("ufs: wait DeviceInit timed out")),
        "{events:#?}"
    );
}

#[test]
fn vanished_controller_is_gone() {
    let sim = sim::Sim::new(
        ufs_model::UfsModel::new(ModelConfig::default()),
        sim::BusAddr(0x1000_0000),
    );
    sim.with_device(|d, _| d.vanish());
    assert!(matches!(
        ufs::Controller::new(sim.mmio(), config()),
        Err(Error::Gone)
    ));
}

#[test]
fn queries_flags_attributes_descriptors() {
    let (sim, ctrl, mut list, mut dev, _tasks, _info) = ready(ModelConfig::default());
    // Attribute write then read.
    let v = sim
        .run(ctrl.query_attr_retry(
            &sim,
            &mut dev,
            &mut list,
            query_opcode::WRITE_ATTR,
            Idn::new(attr_idn::ACTIVE_ICC_LVL),
            7,
        ))
        .unwrap();
    assert_eq!(v, 7);
    let v = sim
        .run(ctrl.query_attr(
            &sim,
            &mut dev,
            &mut list,
            query_opcode::READ_ATTR,
            Idn::new(attr_idn::ACTIVE_ICC_LVL),
            0,
        ))
        .unwrap();
    assert_eq!(v, 7);
    // Flags.
    let f = sim
        .run(ctrl.query_flag(
            &sim,
            &mut dev,
            &mut list,
            query_opcode::SET_FLAG,
            flag_idn::BKOPS_EN,
            0,
        ))
        .unwrap();
    assert!(f);
    let f = sim
        .run(ctrl.query_flag(
            &sim,
            &mut dev,
            &mut list,
            query_opcode::TOGGLE_FLAG,
            flag_idn::BKOPS_EN,
            0,
        ))
        .unwrap();
    assert!(!f);
    // Unit descriptor of LU0.
    let u = sim
        .run(ctrl.read_unit_desc(&sim, &mut dev, &mut list, 0))
        .unwrap();
    assert_eq!(u.lu_enable, 1);
    assert_eq!(u.block_bytes(), Some(4096));
    assert_eq!(u.logical_block_count, 256);
    // Serial number string.
    let mut s = [0u8; 16];
    let n = sim
        .run(ctrl.read_string(&sim, &mut dev, &mut list, 3, &mut s))
        .unwrap();
    assert_eq!(&s[..n], b"0123456789");
    // A descriptor id the device does not have: INVALID_IDN, not retried.
    let mut b = [0u8; 32];
    sim.with_device(|d, _| d.clear_executed());
    let r = sim.run(ctrl.read_descriptor(&sim, &mut dev, &mut list, 0x6, 0, 0, &mut b));
    assert!(ufs::error::is_query_unsupported(&r.unwrap_err()));
    assert_eq!(sim.with_device(|d, _| d.executed().len()), 1);
    // Interconnect.
    let n = sim
        .run(ctrl.read_descriptor(
            &sim,
            &mut dev,
            &mut list,
            desc_idn::INTERCONNECT,
            0,
            0,
            &mut b,
        ))
        .unwrap();
    assert_eq!(n, 6);
    // Bad lengths are refused before anything is sent.
    assert!(matches!(
        sim.run(ctrl.read_descriptor(&sim, &mut dev, &mut list, 0, 0, 0, &mut [0u8; 1])),
        Err(Error::Invalid(_))
    ));
    // The device-management tag is free again.
    assert!(list.is_idle());
}

#[test]
fn query_failure_codes_surface() {
    let (sim, ctrl, mut list, mut dev, _tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::QueryResponse(0xFA)));
    let r = sim.run(ctrl.query_flag(
        &sim,
        &mut dev,
        &mut list,
        query_opcode::READ_FLAG,
        flag_idn::BKOPS_EN,
        0,
    ));
    assert_eq!(
        r,
        Err(Error::Device(ufs::Fault::Query {
            opcode: query_opcode::READ_FLAG,
            idn: flag_idn::BKOPS_EN,
            response: 0xFA
        }))
    );
}

#[test]
fn nop_out_that_is_never_answered_times_out_and_is_cleared() {
    let (sim, ctrl, mut list, mut dev, _tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::Hold));
    let r = sim.run(ctrl.verify_dev_init(&sim, &mut dev, &mut list));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::DeviceCommand {
                transaction_code: 0
            },
            ..
        })
    ));
    // UTRLCLR was written with bit 0 clear, the device dropped it, and
    // the tag is usable again.
    assert!(
        find_write(
            &sim.trace(),
            regs::REG_UTP_TRANSFER_REQ_LIST_CLEAR.offset,
            |v| v & 1 == 0
        )
        .is_some()
    );
    assert_eq!(sim.with_device(|d, _| d.held()), 0);
    assert!(list.is_idle());
    sim.run(ctrl.verify_dev_init(&sim, &mut dev, &mut list))
        .unwrap();
}

#[test]
fn hibernate_enter_and_exit() {
    let (sim, mut ctrl, mut list, mut dev, _tasks, _info) = ready(ModelConfig::default());
    sim.run(ctrl.hibern8_enter(&sim)).unwrap();
    assert_eq!(ctrl.link(), LinkState::Hibern8);
    assert!(sim.with_device(|d, _| d.hibern8()));
    sim.run(ctrl.hibern8_exit(&sim)).unwrap();
    assert_eq!(ctrl.link(), LinkState::Active);
    sim.run(ctrl.verify_dev_init(&sim, &mut dev, &mut list))
        .unwrap();
}

#[test]
fn failed_hibernate_breaks_the_link() {
    let (sim, mut ctrl, _list, _dev, _tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::HibernFail));
    let r = sim.run(ctrl.hibern8_enter(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Device(ufs::Fault::PowerMode {
                opcode: 0x17,
                upmcrs: 5
            }))
        ),
        "{r:?}"
    );
    assert_eq!(ctrl.link(), LinkState::Broken);
    assert_eq!(ctrl.state(), State::EhScheduledFatal);
    assert_eq!(
        sim.run(ctrl.hibern8_exit(&sim)),
        Err(Error::Device(ufs::Fault::LinkBroken))
    );
}

#[test]
fn dme_get_unknown_attribute_reports_the_result_code() {
    let (sim, mut ctrl, _list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let r = sim.run(ctrl.dme_get(&sim, 0x7777));
    assert_eq!(
        r,
        Err(Error::Device(ufs::Fault::Uic {
            opcode: 0x01,
            result: 0x01
        }))
    );
    assert_eq!(
        sim.run(ctrl.dme_get(&sim, attr::PA_CONNECTEDTXDATALANES)),
        Ok(2)
    );
    assert_eq!(
        sim.run(ctrl.dme_peer_get(&sim, attr::PA_MAXRXHSGEAR)),
        Ok(4)
    );
}

#[test]
fn pwm_only_link_stays_slow() {
    let cfg = ModelConfig {
        max_hs_gear: 0,
        ..ModelConfig::default()
    };
    let (_sim, ctrl, _list, _dev, _tasks, _info) = ready(cfg);
    let m = ctrl.max_pwr_info().unwrap();
    assert_eq!(
        (m.pwr_rx, m.pwr_tx, m.gear_rx),
        (pwr_mode::SLOW_MODE, pwr_mode::SLOW_MODE, 4)
    );
}

#[test]
fn asymmetric_or_absent_lanes_skip_gear_up() {
    let cfg = ModelConfig {
        lanes: 3,
        ..ModelConfig::default()
    };
    let (sim, ctrl, _list, _dev, _tasks, _info) = ready(cfg);
    assert_eq!(ctrl.max_pwr_info(), None);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("max supported power mode"))
    );
}

/// The main control futures are `Send` when the caller's types are, and
/// their sizes are what an embedder pinning them in a static needs (the
/// README records them).
#[test]
fn control_futures_are_send() {
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    use hw::{Mmio, NopHal};
    use ufs::{DevCmdSlot, McqQueues, TaskList, TransferList};
    /// A `Sync` BAR (as `hal-baremetal::VolatileMmio` is; `ArrayMmio` is
    /// not, and a future holding `&M` across a sleep is `Send` only if `M:
    /// Sync`): 32 slots, 8 task slots, everything else zero.
    #[derive(Clone, Copy)]
    struct Bar;
    impl Mmio for Bar {
        fn read32(&self, off: usize) -> u32 {
            if off == regs::REG_CONTROLLER_CAPABILITIES.offset {
                0x0007_001f
            } else {
                0
            }
        }
        fn write32(&self, _: usize, _: u32) {}
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0; n], sim::BusAddr(0x10_0000));
    let mut ctrl = ufs::Controller::new(Bar, config()).unwrap();
    let lc = ctrl.list_config(8).unwrap();
    let mut list: TransferList<Bar, D> =
        TransferList::new(lc, Bar, buf(lc.utrl_bytes()), buf(lc.ucd_bytes())).unwrap();
    let mut dev: DevCmdSlot<D> = ctrl.dev_cmd_slot(buf(DevCmdSlot::<D>::BYTES)).unwrap();
    let n = ctrl.nutmrs();
    let mut tasks: TaskList<Bar, D> =
        TaskList::new(n, ctrl.quirks(), Bar, buf(ufs::utmrl_bytes(n))).unwrap();
    let mut sizes = Vec::new();
    {
        let f = ctrl.bring_up(&hal, &mut list, &mut dev, &mut tasks);
        assert_send(&f);
        sizes.push(("Controller::bring_up (legacy)", size_of_val(&f)));
    }
    {
        let mut qs: [ufs::HwQueue<Bar, D>; 0] = [];
        let mut mcq = McqQueues { queues: &mut qs };
        let f = ctrl.bring_up(&hal, &mut mcq, &mut dev, &mut tasks);
        assert_send(&f);
        sizes.push(("Controller::bring_up (MCQ)", size_of_val(&f)));
    }
    {
        let mut sink = |_| {};
        let f = ctrl.err_handler(&hal, &mut list, &mut dev, &mut tasks, &mut sink);
        assert_send(&f);
        sizes.push(("Controller::err_handler", size_of_val(&f)));
    }
    {
        let mut b = [0u8; 64];
        let f = ctrl.read_descriptor(&hal, &mut dev, &mut list, 0, 0, 0, &mut b);
        assert_send(&f);
        sizes.push(("Controller::read_descriptor", size_of_val(&f)));
    }
    {
        let f = ctrl.task_management(&hal, &mut tasks, 0, ufs::Tag(1), 0);
        assert_send(&f);
        sizes.push(("Controller::task_management", size_of_val(&f)));
    }
    {
        let (s, c, mut q, mut query, _, info) = ready(ModelConfig::default());
        let unit = s.run(c.read_unit_desc(&s, &mut query, &mut q, 0)).unwrap();
        let mut slot = ufs::service::Slot::new(buf(8192));
        let mut resp = [rpmb::Frame::EMPTY];
        let request = [rpmb::Frame::counter_request([1; 16])];
        let f = slot.probe_disk(&ctrl, &hal, &mut list, &info, &unit);
        assert_send(&f);
        sizes.push(("Slot::probe_disk", size_of_val(&f)));
        drop(f);
        let f = slot.probe_io(&ctrl, &hal, &mut list, &info, &unit);
        assert_send(&f);
        sizes.push(("Slot::probe_io", size_of_val(&f)));
        drop(f);
        let disk = s
            .run(ufs::service::Slot::new(alloc(&s, 4096)).probe_disk(&c, &s, &mut q, &info, &unit))
            .unwrap();
        let f = slot.transfer(
            &ctrl,
            &hal,
            &mut list,
            &disk,
            ufs::service::Transfer {
                lba: 0,
                fua: false,
                data: ufs::service::Data::Write(&[0; 4096]),
            },
        );
        assert_send(&f);
        sizes.push(("Slot::transfer", size_of_val(&f)));
        drop(f);
        let f = slot.route_rpmb(
            &ctrl,
            &hal,
            &mut list,
            rpmb::Geometry::ufs(0, 512, 16),
            &request,
            &mut resp,
        );
        assert_send(&f);
        sizes.push(("Slot::route_rpmb", size_of_val(&f)));
        drop(f);
        let f = ctrl.rpmb_regions(&hal, &mut dev, &mut list, &info);
        assert_send(&f);
        sizes.push(("Controller::rpmb_regions", size_of_val(&f)));
    }
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 16384, "{name} future is {size} bytes");
    }
}
