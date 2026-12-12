//! ACCESS_REG against the model: the host byte order at open, the DTOR
//! timeouts at enable, the port's administrative state (PAOS) and its MTU
//! (PMTU with the NIC vport context).

mod common;

use common::*;
use hw::PciId;
use hw::pci::vendor::MELLANOX;
use hw::time::{ms, s};
use mlx5::ctrl::Config;
use mlx5::wire::ifc::opcode as op;
use mlx5::wire::reg::{Paos, PortStatus};
use mlx5::{Error, Fault};
use mlx5_model::{DtorWords, Fault as MFault, ModelConfig};

#[test]
fn open_tells_the_firmware_the_host_byte_order() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.host_endianness(), None));
    sim.run(ctrl.open(&sim)).unwrap();
    let want = if cfg!(target_endian = "big") { 0x80 } else { 0 };
    sim.with_device(|m, _| assert_eq!(m.host_endianness(), Some(want)));
    // a virtual function does not (set_hca_ctrl(): !mlx5_core_is_pf())
    let vf = Config::for_pci(hw::PciKey::new(PciId::new(MELLANOX, 0x1016))).unwrap();
    let (sim, mut ctrl) = world_with(ModelConfig::default(), vf);
    sim.run(ctrl.enable(&sim)).unwrap();
    sim.run(ctrl.open(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.host_endianness(), None);
        assert!(!m.opcodes().contains(&op::ACCESS_REG));
    });
}

fn with_timeouts() -> ModelConfig {
    ModelConfig {
        // cmd_q_init_to / cmd_exec_to advertised: the firmware has DTOR
        iseg_timeouts: ((1 << 29) + 30, (1 << 29) + 2),
        dtor: DtorWords {
            pcie_toggle: 1500,
            health_poll: (1 << 29) + 4,
            fw_reset: (1 << 29) + 30,
            reclaim_pages: (1 << 29) + 9,
            tear_down: 0,
        },
        ..ModelConfig::default()
    }
}

#[test]
fn enable_takes_the_dtor_timeouts() {
    // no init-segment timeouts: no DTOR either (tout_is_supported())
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.detected().dtor, None);
    assert_eq!(ctrl.timeouts(), &config().timeouts);

    let (sim, mut ctrl) = world(with_timeouts());
    sim.run(ctrl.enable(&sim)).unwrap();
    let d = ctrl.detected().dtor.expect("DTOR read");
    assert_eq!(
        (
            d.pcie_toggle_ms,
            d.health_poll_ms,
            d.fw_reset_ms,
            d.reclaim_pages_ms
        ),
        (1500, 4000, 30_000, 9000)
    );
    let t = ctrl.timeouts();
    let l = config().timeouts;
    assert_eq!(t.pci_toggle.limit, ms(1500));
    assert_eq!(t.fw_reset.limit, ms(31_500), "fw_reset_to + pcie_toggle_to");
    assert_eq!(t.reclaim.limit, s(9));
    assert_eq!(t.health_poll, s(4));
    assert_eq!(
        (t.pci_toggle.poll, t.fw_init),
        (l.pci_toggle.poll, l.fw_init)
    );
    let mut health = ctrl.health_monitor();
    assert_eq!(health.poll(ctrl.mmio(), sim.now()).next, sim.now() + s(4));
    sim.with_device(|m, _| {
        let ops = m.opcodes();
        assert_eq!(
            &ops[ops.len() - 3..],
            [op::QUERY_PAGES, op::MANAGE_PAGES, op::ACCESS_REG]
        );
    });
}

#[test]
fn a_dtor_the_firmware_refuses_fails_enable() {
    // mlx5_function_enable(): "failed to read dtor"
    let (sim, mut ctrl) = world(with_timeouts());
    sim.with_device(|m, _| {
        m.inject(MFault::CmdStatus {
            opcode: op::ACCESS_REG,
            status: 3,
            syndrome: 0xd7,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::Command {
                opcode: op::ACCESS_REG,
                ..
            })
        ),
        "{e:?}"
    );
}

#[test]
fn the_port_follows_paos_and_pmtu() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    // open_eth started the port at MTU 1500: hardware MTU 1522 in both places
    sim.with_device(|m, _| {
        assert!(m.port_admin_up());
        assert_eq!(m.mtus(), (1522, 1522));
    });
    assert_eq!(
        sim.run(ctrl.query_port_admin(&sim)).unwrap(),
        Paos {
            admin: PortStatus::Up,
            oper: PortStatus::Up
        }
    );
    let p = sim.run(ctrl.query_port_mtu(&sim)).unwrap();
    assert_eq!((p.max, p.admin, p.oper), (9978, 1522, 1522));
    assert!(sim.run(ctrl.query_vport_state(&sim)).unwrap().is_up());

    // administratively down: the link is down and nothing arrives
    sim.run(ctrl.stop_port(&sim)).unwrap();
    assert!(!sim.run(ctrl.query_vport_state(&sim)).unwrap().is_up());
    assert_eq!(
        sim.run(ctrl.query_port_admin(&sim)).unwrap().admin,
        PortStatus::Down
    );
    assert!(!sim.with_device(|m, cx| m.inject_frame(cx, &frame(64, 1))));

    // up with jumbo frames
    assert_eq!(sim.run(ctrl.start_port(&sim, 9000)).unwrap(), 9000);
    sim.with_device(|m, _| assert_eq!(m.mtus(), (9022, 9022)));
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &frame(1600, 2))));
    // and small ones: a frame longer than the MTU is dropped by the port
    assert_eq!(sim.run(ctrl.set_mtu(&sim, 1000)).unwrap(), 1000);
    assert!(!sim.with_device(|m, cx| m.inject_frame(cx, &frame(1100, 3))));
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &frame(1000, 4))));
    sim.with_device(|m, _| assert_eq!((m.rx_oversize, m.rx_dropped), (1, 1)));
    // beyond max_mtu the firmware refuses PMTU
    assert!(matches!(
        sim.run(ctrl.set_mtu(&sim, 9978)),
        Err(Error::Device(Fault::Command {
            opcode: op::ACCESS_REG,
            ..
        }))
    ));
    eth.close(&sim, &mut ctrl);
}
