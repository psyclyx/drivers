//! Bring-up, the command channel and firmware pages against the model.

mod common;

use common::*;
use hw::Kind;
use mlx5::ctrl::State;
use mlx5::wire::cmd::{CmdStatus, Delivery};
use mlx5::wire::ifc::opcode as op;
use mlx5::{Error, Fault, Invalid, Unsupported, Wait};
use mlx5_model::{Fault as MFault, ModelConfig};

#[test]
fn bring_up_follows_mlx5_function_setup() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.enable(&sim)).expect("enable");
    assert_eq!(ctrl.state(), State::Enabled);
    let d = *ctrl.detected();
    assert_eq!((d.fw.major, d.fw.minor, d.fw.subminor), (16, 35, 2000));
    assert_eq!((d.log_cmdq_size, d.log_cmdq_stride), (5, 6));
    assert_eq!(d.issi, 1);
    assert_eq!(d.boot_pages, 12);
    assert!(d.fw_reset_supported);
    assert_eq!(ctrl.pages_given(), 12);
    sim.run(ctrl.open(&sim)).expect("open");
    assert_eq!(ctrl.state(), State::Initialized);
    assert_eq!(ctrl.detected().init_pages, 40);
    assert_eq!(ctrl.pages_given(), 52);
    sim.with_device(|m, _| {
        assert_eq!(m.pages_held(), 52);
        assert!(m.is_initialized());
        assert_eq!(m.caps_set(), 1);
        assert_eq!(m.cur_log_max_qp(), 18, "handle_hca_cap(): min(18, max)");
        assert_eq!(
            m.opcodes(),
            [
                op::ENABLE_HCA,
                op::QUERY_ISSI,
                op::SET_ISSI,
                op::QUERY_PAGES,
                op::MANAGE_PAGES,
                op::ACCESS_REG,
                op::QUERY_HCA_CAP,
                op::QUERY_HCA_CAP,
                op::SET_HCA_CAP,
                op::QUERY_PAGES,
                op::MANAGE_PAGES,
                op::INIT_HCA,
                op::QUERY_HCA_CAP,
                op::QUERY_HCA_CAP,
            ]
        );
    });
    let caps = *ctrl.caps().unwrap();
    assert!(caps.is_eth() && caps.eth_net_offloads);
    assert_eq!(caps.log_max_qp, 18);
    assert!(ctrl.eth_caps().is_some());
    assert_eq!(ctrl.pool().lent(), 52);
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("New -> Enabled")), "{ev:?}");
}

#[test]
fn teardown_returns_every_page() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.teardown(&sim)).expect("teardown");
    assert_eq!(ctrl.state(), State::TornDown);
    assert_eq!(ctrl.pages_given(), 0);
    assert_eq!(ctrl.pool().lent(), 0);
    sim.with_device(|m, _| {
        assert!(!m.is_enabled());
        assert_eq!(m.pages_held(), 0);
        assert_eq!(m.objects(), [0; 10]);
        let ops = m.opcodes();
        let tail = &ops[ops.len() - 5..];
        assert_eq!(
            tail,
            [
                op::DESTROY_EQ,
                op::DEALLOC_UAR,
                op::TEARDOWN_HCA,
                op::MANAGE_PAGES,
                op::DISABLE_HCA
            ]
        );
    });
    // and again from the top
    sim.run(ctrl.enable(&sim)).expect("re-enable");
    sim.run(ctrl.open(&sim)).expect("re-open");
}

#[test]
fn issi_follows_mlx5_core_set_issi() {
    // ISSI 0 only: no SET_ISSI
    let (sim, mut ctrl) = world(ModelConfig {
        issi_supported: 1,
        ..ModelConfig::default()
    });
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.detected().issi, 0);
    sim.with_device(|m, _| assert!(!m.opcodes().contains(&op::SET_ISSI)));
    // QUERY_ISSI failed by the firmware: "ISSI is 0"
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::CmdStatus {
            opcode: op::QUERY_ISSI,
            status: 2,
            syndrome: 0x1234,
        });
    });
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.detected().issi, 0);
    assert!(sim.logs().iter().any(|(_, l)| l.contains("ISSI is 0")));
    // only ISSI 2: unusable
    let (sim, mut ctrl) = world(ModelConfig {
        issi_supported: 0b100,
        ..ModelConfig::default()
    });
    assert_eq!(
        sim.run(ctrl.enable(&sim)).unwrap_err(),
        Error::Unsupported(Unsupported::Issi { supported: 0b100 })
    );
}

#[test]
fn a_foreign_command_interface_is_refused() {
    let (sim, mut ctrl) = world(ModelConfig {
        cmdif_rev: 4,
        ..ModelConfig::default()
    });
    assert_eq!(
        sim.run(ctrl.enable(&sim)).unwrap_err(),
        Error::Unsupported(Unsupported::CmdIfRev { rev: 4 })
    );
    let (sim, mut ctrl) = world(ModelConfig {
        log_cmdq_size: 0,
        ..ModelConfig::default()
    });
    assert!(matches!(
        sim.run(ctrl.enable(&sim)).unwrap_err(),
        Error::Unsupported(Unsupported::CmdQueue { .. })
    ));
}

#[test]
fn an_infiniband_port_is_refused_at_open() {
    let (sim, mut ctrl) = world(ModelConfig {
        port_type: 0,
        ..ModelConfig::default()
    });
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(
        sim.run(ctrl.open(&sim)).unwrap_err(),
        Error::Unsupported(Unsupported::PortType { port_type: 0 })
    );
}

#[test]
fn command_status_and_delivery_failures_are_faults_not_failures() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(MFault::CmdStatus {
            opcode: op::ALLOC_PD,
            status: CmdStatus::LIM_ERR.0,
            syndrome: 0xabcd,
        });
        m.inject(MFault::CmdDelivery {
            opcode: op::ALLOC_TRANSPORT_DOMAIN,
            status: Delivery::FW_ERR.0,
        });
    });
    let e = sim.run(ctrl.create_eth_resources(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Command {
            opcode: op::ALLOC_PD,
            status: CmdStatus::LIM_ERR,
            syndrome: 0xabcd
        })
    );
    assert_eq!(ctrl.state(), State::Initialized);
    let e = sim.run(ctrl.create_eth_resources(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Delivery {
            opcode: op::ALLOC_TRANSPORT_DOMAIN,
            status: Delivery::FW_ERR
        })
    );
    // the PD the failed call made was given back
    sim.with_device(|m, _| assert_eq!(m.objects()[7], 0));
    let res = sim
        .run(ctrl.create_eth_resources(&sim))
        .expect("third time");
    sim.run(ctrl.destroy_eth_resources(&sim, res)).unwrap();
}

#[test]
fn a_command_that_never_completes_times_out_and_fails_the_device() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(MFault::CmdDrop {
            opcode: op::ALLOC_PD,
        });
    });
    let e = sim.run(ctrl.create_eth_resources(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Command {
                    opcode: op::ALLOC_PD
                },
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert!(matches!(
        sim.run(ctrl.create_eth_resources(&sim)).unwrap_err(),
        Error::Invalid(Invalid::NotReady { .. })
    ));
    // a failed device is torn down without commands: every page comes back
    sim.run(ctrl.teardown(&sim)).unwrap();
    assert_eq!(ctrl.pool().lent(), 0);
}

#[test]
fn a_vanished_device_ends_a_command_wait_as_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    let e = sim.run(ctrl.create_eth_resources(&sim)).unwrap_err();
    assert_eq!(e.kind(), Kind::Gone);
    assert_eq!(ctrl.state(), State::Failed);
    assert!(sim.now() < hw::Instant::ZERO + core::time::Duration::from_secs(1));
}

#[test]
fn an_empty_pool_fails_bring_up() {
    let sim = sim::Sim::new(
        mlx5_model::Mlx5Model::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let mut ctrl = attach(&sim, config(), 4).unwrap();
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(e, Error::Device(Fault::NoPages { wanted: 12 }));
    assert_eq!(ctrl.pool().lent(), 0);
}

#[test]
fn a_command_held_for_pages_completes_once_they_are_given() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let before = ctrl.pages_given();
    sim.with_device(|m, _| {
        m.inject(MFault::CmdNeedsPages {
            opcode: op::ALLOC_PD,
            pages: 9,
        });
    });
    let res = sim
        .run(ctrl.create_eth_resources(&sim))
        .expect("served while waiting");
    assert_eq!(ctrl.pages_given(), before + 9);
    sim.with_device(|m, _| assert_eq!(m.pages_held(), before as usize + 9));
    sim.run(ctrl.destroy_eth_resources(&sim, res)).unwrap();
}

#[test]
fn run_time_page_requests_are_served_and_returned() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let before = ctrl.pages_given();
    sim.with_device(|m, cx| m.request_pages(cx, 20));
    ctrl.service(&sim);
    assert!(ctrl.pages_pending());
    sim.run(ctrl.settle_pages(&sim)).unwrap();
    assert_eq!(ctrl.pages_given(), before + 20);
    sim.with_device(|m, cx| m.request_pages(cx, -7));
    ctrl.service(&sim);
    sim.run(ctrl.settle_pages(&sim)).unwrap();
    assert_eq!(ctrl.pages_given(), before + 13);
    assert_eq!(ctrl.pool().lent(), before as usize + 13);
    // more than the pool holds: the firmware is told the host cannot give
    let free = ctrl.pool().available();
    sim.with_device(|m, cx| m.request_pages(cx, i32::try_from(free).unwrap() + 1));
    ctrl.service(&sim);
    sim.run(ctrl.settle_pages(&sim)).unwrap();
    assert_eq!(ctrl.pages_given(), before + 13);
    sim.with_device(|m, _| {
        let ops = m.opcodes();
        let last = m.executed().last().unwrap();
        assert_eq!((last.opcode, last.op_mod), (op::MANAGE_PAGES, 0), "{ops:?}");
    });
}

#[test]
fn port_changes_reach_the_caller() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let st = sim.run(ctrl.query_vport_state(&sim)).unwrap();
    assert!(st.is_up());
    sim.with_device(|m, cx| m.set_link(cx, false));
    assert!(sim.irq_asserted(), "the async EQ was armed");
    ctrl.service(&sim);
    assert_eq!(
        ctrl.take_event(),
        Some(mlx5::wire::Event::PortChange {
            port: 1,
            subtype: mlx5::wire::eqe::port_subtype::DOWN
        })
    );
    assert_eq!(ctrl.take_event(), None);
    assert!(!sim.run(ctrl.query_vport_state(&sim)).unwrap().is_up());
    let v = sim.run(ctrl.query_nic_vport(&sim)).unwrap();
    assert_eq!(v.mac.0, ModelConfig::default().mac);
    assert_eq!(v.mtu, 1500);
}

#[test]
fn init_segment_timeouts_replace_linux_defaults() {
    let (sim, mut ctrl) = world(ModelConfig {
        // cmd_exec_to 500 ms, cmd_q_init_to 3 s
        iseg_timeouts: (500, (1 << 29) | 3),
        ..ModelConfig::default()
    });
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.detected().cmd_exec_ms, Some(500));
    assert_eq!(ctrl.detected().fw_init_ms, Some(3000));
    assert_eq!(
        ctrl.command_bound().limit,
        core::time::Duration::from_millis(1500)
    );
}

#[test]
fn ordering_violations_are_refused_by_state() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert!(matches!(
        sim.run(ctrl.open(&sim)).unwrap_err(),
        Error::Invalid(Invalid::NotReady { state: State::New })
    ));
    sim.run(ctrl.enable(&sim)).unwrap();
    assert!(matches!(
        sim.run(ctrl.alloc_uar(&sim)).unwrap_err(),
        Error::Invalid(Invalid::NotReady { .. })
    ));
}
