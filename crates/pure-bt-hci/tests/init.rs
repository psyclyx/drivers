//! Bring-up against the model: the command sequence of `hci_init1..4_sync`
//! for three controller generations and the per-quirk deviations.

mod common;

use common::*;
use pure_bt_hci::{BdAddr, Config, Error, Opcode, Quirks, State, Unsupported};
use pure_bt_hci_model::ModelConfig;

#[test]
fn dual_mode_sequence_matches_hci_sync() {
    let (_sim, hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    #[rustfmt::skip]
    let want: &[u16] = &[
        // hci_init1_sync
        0x0c03, 0x1003, 0x1001, 0x1009,
        // hci_init2: commands, EIR (SSP capable, SSP off), inquiry mode, inquiry TX power, ext features page 1
        0x1002, 0x0c52, 0x0c45, 0x0c58, 0x1004,
        // br_init2: buffer size, class, name, voice, IAC count, IAC LAP, CA timeout
        0x1005, 0x0c23, 0x0c14, 0x0c25, 0x0c38, 0x0c39, 0x0c16,
        // le_init2: features, buffer size, states
        0x2003, 0x2002, 0x201c,
        // hci_init3: event mask, stored keys, link policy, page scan activity, page scan type, ext page 2
        0x0c01, 0x0c0d, 0x080f, 0x0c1b, 0x0c46, 0x1004,
        // le_init3: event mask, adv TX power, TX power, accept list size/clear, resolving list size/clear, RPA timeout, data length
        0x2001, 0x2007, 0x204b, 0x200f, 0x2010, 0x202a, 0x2029, 0x202e, 0x202f, 0x2023,
        // hci_init4: delete stored keys, event mask page 2 (ping), pairing options
        0x0c12, 0x0c63, 0x100c,
        // le_init4: default data length, default PHY
        0x2024, 0x2031,
    ];
    assert_eq!(opcodes(&hci), want);
    let i = hci.info();
    assert_eq!(hci.state(), State::Up);
    assert_eq!(
        i.bdaddr,
        BdAddr::from_msb([0x00, 0x1a, 0x7d, 0xda, 0x71, 0x13])
    );
    assert_eq!(i.version.hci_ver, 9);
    assert_eq!(i.version.manufacturer, 2);
    assert_eq!(
        (i.acl_mtu, i.acl_pkts, i.sco_mtu, i.sco_pkts),
        (1021, 8, 64, 8)
    );
    assert_eq!((i.le_mtu, i.le_pkts), (251, 4));
    assert_eq!(i.features.max_page, 2);
    assert_eq!(i.name_str(), Some("pure-bt-hci-model"));
    assert_eq!(i.le_accept_list_size, 0x10);
    assert_eq!(i.le_max.tx_len, 251);
    assert_eq!((hci.flow().acl.cnt, hci.flow().le.cnt), (8, 4));
    // The event mask Linux computes for these features (BR/EDR, SSP, EIR,
    // eSCO, LE).
    let m = hci.transport().with(|c| c.event_mask).unwrap();
    assert_eq!(m, [0xff, 0xff, 0xfb, 0xff, 0x07, 0xf8, 0xbf, 0x3d]);
    // LE Advertising Report, Connection Complete, Data Length Change, LTK
    // request; no enhanced connection complete.
    let l = hci.transport().with(|c| c.le_event_mask).unwrap();
    assert_eq!(l[0], 0x10 | 0x40 | 0x02 | 0x01);
    assert_eq!(l[1] & 0x02, 0);
    assert!(hci.bredr_enabled() && !hci.le_enabled());
}

#[test]
fn le_only_controller() {
    let (_sim, hci) = bring_up(ModelConfig::le_only(), Config::LINUX);
    let ops = opcodes(&hci);
    assert!(
        !ops.contains(&0x1005),
        "no Read Buffer Size on an LE-only controller"
    );
    assert!(!ops.contains(&0x0c45) && !ops.contains(&0x0c14));
    assert!(ops.contains(&0x2002));
    assert!(hci.le_enabled() && !hci.bredr_enabled());
    // LE-only default event mask: Command Complete/Status, Hardware Error,
    // Disconnection Complete, NOCP, Data Buffer Overflow, LE meta.
    let m = hci.transport().with(|c| c.event_mask).unwrap();
    assert_eq!(m[1] & 0xe0, 0xe0);
    assert_eq!(m[0] & 0x10, 0x10);
    assert_eq!(m[7], 0x20);
    assert_eq!(hci.flow().le.pkts, 4);
    assert_eq!(hci.flow().acl.pkts, 0);
}

#[test]
fn bluetooth_1_1_sequence() {
    let (_sim, hci) = bring_up(ModelConfig::bt11(), Config::LINUX);
    assert_eq!(
        opcodes(&hci),
        [
            0x0c03, 0x1003, 0x1001, 0x1009, 0x1005, 0x0c23, 0x0c14, 0x0c38, 0x0c39, 0x0c16
        ]
    );
    // No supported-commands table: no Read Voice Setting, so no SCO
    // buffers (hci_cc_read_buffer_size).
    assert_eq!(hci.info().sco_pkts, 0);
    assert_eq!(hci.transport().with(|c| c.event_mask), None);
}

#[test]
fn quirk_deviations() {
    let cases: &[(Quirks, &[u16], &[u16])] = &[
        (Quirks::RESET_ON_CLOSE, &[], &[0x0c03]),
        (Quirks::BROKEN_LOCAL_COMMANDS, &[], &[0x1002]),
        (Quirks::BROKEN_STORED_LINK_KEY, &[], &[0x0c0d, 0x0c12]),
        (Quirks::BROKEN_READ_VOICE_SETTING, &[], &[0x0c25]),
        (Quirks::BROKEN_READ_PAGE_SCAN_TYPE, &[], &[0x0c46]),
        (Quirks::BROKEN_SET_RPA_TIMEOUT, &[], &[0x202e]),
        (Quirks::BROKEN_READ_TRANSMIT_POWER, &[], &[0x204b]),
        (Quirks::SYNC_FLOWCTL_SUPPORTED, &[], &[0x0c2f]),
    ];
    for &(q, must, must_not) in cases {
        let (_sim, hci) = bring_up(ModelConfig::dual_mode(), Config::with_quirks(q));
        let ops = opcodes(&hci);
        for o in must {
            assert!(ops.contains(o), "{q:?}: {o:#06x} missing");
        }
        for o in must_not {
            assert!(!ops.contains(o), "{q:?}: {o:#06x} sent");
        }
    }
    // Page 2 is not read when the quirk caps max_page at 1.
    let (_s, hci) = bring_up(
        ModelConfig::dual_mode(),
        Config::with_quirks(Quirks::BROKEN_LOCAL_EXT_FEATURES_PAGE_2),
    );
    assert_eq!(opcodes(&hci).iter().filter(|&&o| o == 0x1004).count(), 1);
    assert_eq!(hci.info().features.max_page, 0);
    // Read Voice Setting skipped also zeroes the SCO pool.
    let (_s, hci) = bring_up(
        ModelConfig::dual_mode(),
        Config::with_quirks(Quirks::BROKEN_READ_VOICE_SETTING),
    );
    assert_eq!(hci.info().sco_pkts, 0);
}

#[test]
fn fixup_buffer_size_and_inquiry_mode() {
    let mut m = ModelConfig::dual_mode();
    m.sco_mtu = 0x30;
    m.sco_pkts = 2;
    let (_s, hci) = bring_up(m, Config::with_quirks(Quirks::FIXUP_BUFFER_SIZE));
    assert_eq!((hci.info().sco_mtu, hci.info().sco_pkts), (64, 8));
    // A 1.1 controller that claims no RSSI inquiry gets mode 1 forced.
    let (_s, hci) = bring_up(
        ModelConfig::bt11(),
        Config::with_quirks(Quirks::FIXUP_INQUIRY_MODE),
    );
    assert!(opcodes(&hci).contains(&0x0c45));
    assert_eq!(hci.transport().with(|c| c.inquiry_mode), 1);
}

#[test]
fn reset_on_close_resets_when_closing() {
    let (sim, mut hci) = bring_up(
        ModelConfig::dual_mode(),
        Config::with_quirks(Quirks::RESET_ON_CLOSE),
    );
    assert_eq!(hci.transport().with(|c| c.resets), 0);
    sim.run(hci.close(&sim)).unwrap();
    assert_eq!(hci.transport().with(|c| c.resets), 1);
    assert_eq!(hci.state(), State::Closed);
    // Without the quirk, close does not reset.
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    sim.run(hci.close(&sim)).unwrap();
    assert_eq!(hci.transport().with(|c| c.resets), 1);
}

#[test]
fn raw_and_unconfigured() {
    let (sim, mut hci) = bring_up(
        ModelConfig::dual_mode(),
        Config::with_quirks(Quirks::RAW_DEVICE),
    );
    assert_eq!(opcodes(&hci), Vec::<u16>::new());
    assert_eq!(hci.state(), State::Unconfigured);
    let mut out = [pure_bt_hci::wire::event::InquiryResponse::default(); 4];
    assert_eq!(
        sim.run(hci.inquiry(&sim, 4, 0, &mut out)),
        Err(Error::Unsupported(Unsupported::Unconfigured))
    );
    let (_s, hci) = bring_up(
        ModelConfig::dual_mode(),
        Config::with_quirks(Quirks::INVALID_BDADDR),
    );
    assert_eq!(opcodes(&hci), [0x0c03, 0x1001, 0x1009]);
    assert_eq!(hci.state(), State::Unconfigured);
    assert_eq!(hci.info().version.hci_ver, 9);
}

#[test]
fn bluetoothd_host_settings() {
    let cfg = Config {
        host: pure_bt_hci::Host::BLUETOOTHD,
        ..Config::LINUX
    };
    let (_s, hci) = bring_up(ModelConfig::dual_mode(), cfg);
    let ops = opcodes(&hci);
    // SSP on instead of clearing EIR; LE host support written; Secure
    // Connections on (the model reports SC in page 2).
    assert!(ops.contains(&0x0c56) && !ops.contains(&0x0c52));
    assert!(ops.contains(&0x0c6d));
    assert!(ops.contains(&0x0c7a));
    assert!(hci.le_enabled());
    let i = ops.iter().position(|&o| o == 0x0c6d).unwrap();
    assert!(i > ops.iter().position(|&o| o == 0x2001).unwrap());
}

#[test]
fn custom_command_reply() {
    let (sim, mut hci) = bring_up(ModelConfig::dual_mode(), Config::LINUX);
    let r = sim
        .run(hci.command(&sim, Opcode::READ_BD_ADDR, &[]))
        .unwrap();
    assert_eq!(r.status, 0);
    assert_eq!(&r.params[1..7], &hci_addr());
    // An unknown vendor command completes with Unknown HCI Command.
    let e = sim.run(hci.run(&sim, Opcode(0xfc00), &[1, 2]));
    assert_eq!(
        e,
        Err(Error::Status {
            opcode: Opcode(0xfc00),
            status: 0x01
        })
    );
}

fn hci_addr() -> [u8; 6] {
    BdAddr::from_msb([0x00, 0x1a, 0x7d, 0xda, 0x71, 0x13]).0
}
