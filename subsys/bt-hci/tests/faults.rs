//! Linux's escalation ladder against injected faults: command timeout
//! (credit restored), a controller refusing commands (ncmd 0), Hardware
//! Error (recover), bad status, corrupt events, a vanished controller.

mod common;

use bt_hci::{Config, Error, Fault as HciFault, Opcode, State, Wait};
use bt_hci_model::{Fault, ModelConfig};
use common::*;

fn cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::LINUX
    }
}

#[test]
fn command_timeout_restores_the_credit() {
    let (sim, mut hci) = world_with(ModelConfig::dual_mode(), cfg());
    hci.transport()
        .inject(Fault::DropResponse(Opcode::READ_BD_ADDR));
    let r = sim.run(hci.up(&sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Command(Opcode::READ_BD_ADDR),
            ..
        })
    ));
    assert!(hci.cmd_flow().can_send());
    assert_eq!(hci.cmd_flow().outstanding(), None);
    assert_eq!(hci.stats().cmd_timeouts, 1);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("Command") && e.contains("timed out"))
    );
    // Linux's next step for a failed bring-up: close and open again.
    sim.run(hci.recover(&sim)).unwrap();
    assert_eq!(hci.state(), State::Up);
}

#[test]
fn controller_status_fails_bring_up() {
    let (sim, mut hci) = world_with(ModelConfig::dual_mode(), cfg());
    hci.transport()
        .inject(Fault::Status(Opcode::READ_LOCAL_VERSION, 0x0c));
    assert_eq!(
        sim.run(hci.up(&sim)).err(),
        Some(Error::Device(HciFault::Status {
            opcode: Opcode::READ_LOCAL_VERSION,
            status: 0x0c
        }))
    );
    // An unusable buffer size is Linux's own INVALID_PARAMETERS.
    let mut m = ModelConfig::dual_mode();
    m.acl_pkts = 0;
    let (sim, mut hci) = world_with(m, cfg());
    assert_eq!(
        sim.run(hci.up(&sim)).err(),
        Some(Error::Device(HciFault::Status {
            opcode: Opcode::READ_BUFFER_SIZE,
            status: 0x12
        }))
    );
}

#[test]
fn ncmd_zero_then_credits_only_event() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().inject(Fault::NcmdZeroFor(ms(20)));
    sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])).unwrap();
    assert!(!hci.cmd_flow().can_send());
    let t0 = sim.now();
    // The next command waits for the credits-only Command Complete.
    sim.run(hci.run(&sim, Opcode::READ_LOCAL_VERSION, &[]))
        .unwrap();
    assert!(sim.now().since(t0) >= ms(20));
}

#[test]
fn ncmd_stuck_is_a_credit_timeout() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().inject(Fault::NcmdStuck);
    // The first command still has the credit from the last answer.
    sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])).unwrap();
    let r = sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[]));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::CommandCredit,
            ..
        })
    ));
    assert!(hci.cmd_flow().ncmd_zero_since().is_some());
}

#[test]
fn hardware_error_then_recover() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().inject(Fault::HardwareError(0x42));
    let r = sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[]));
    assert_eq!(r, Err(Error::Device(HciFault::Hardware { code: 0x42 })));
    let resets = hci.transport().with(|c| c.resets);
    sim.run(hci.recover(&sim)).unwrap();
    assert_eq!(hci.transport().with(|c| c.resets), resets + 1);
    assert_eq!(hci.state(), State::Up);
}

#[test]
fn hardware_error_seen_by_poll() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().inject(Fault::HardwareError(7));
    match hci.poll(&sim).unwrap() {
        Some(bt_hci::Inbound::Event(bt_hci::Event::HardwareError { code: 7 })) => {}
        other => panic!("{other:?}"),
    }
    // Seen by the caller: it does not poison the next command.
    sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])).unwrap();
}

#[test]
fn corrupt_event_is_counted_and_times_out() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().inject(Fault::CorruptNextEvent);
    let r = sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[]));
    assert!(matches!(r, Err(Error::Timeout { .. })));
    assert_eq!(hci.stats().err_rx, 1);
    sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])).unwrap();
}

#[test]
fn bogus_nocp_is_counted_not_trusted() {
    let mut m = ModelConfig::dual_mode();
    m.peers[0].connectable = true;
    let (sim, mut hci) = bring_up(m, cfg());
    let h = sim
        .run(hci.create_connection(
            &sim,
            bt_hci::BdAddr::from_msb([0, 0x11, 0x22, 0x33, 0x44, 0x55]),
        ))
        .unwrap()
        .handle;
    hci.transport().inject(Fault::BogusNocp(h, 5));
    while hci.poll(&sim).unwrap().is_some() {}
    assert_eq!(hci.data_stats().nocp_overrun, 1);
    assert_eq!(hci.flow().acl.cnt, hci.flow().acl.pkts);
    assert_eq!(hci.flow().conn(h).unwrap().sent, 0);
}

#[test]
fn vanished_controller() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), cfg());
    hci.transport().vanish();
    assert_eq!(
        sim.run(hci.run(&sim, Opcode::READ_BD_ADDR, &[])),
        Err(Error::Gone)
    );
    assert_eq!(hci.poll(&sim).err(), Some(Error::Gone));
    assert_eq!(sim.run(hci.close(&sim)), Err(Error::Gone));
    assert_eq!(hci.state(), State::Closed);
}

#[test]
fn state_checks() {
    let (sim, mut hci) = world(ModelConfig::dual_mode());
    assert_eq!(
        sim.run(hci.run(&sim, Opcode::RESET, &[])),
        Err(Error::Invalid(bt_hci::Invalid::State))
    );
    assert!(sim.run(hci.init(&sim)).is_err());
    sim.run(hci.open(&sim)).unwrap();
    assert!(sim.run(hci.open(&sim)).is_err());
}
