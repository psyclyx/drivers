//! Controller bring-up against the model: attach writes nothing, the
//! probe follows `i8042_init`'s sequence (check, init, AUX detection with
//! the loopback and toggle tests, port enables), the keyboard and the
//! mouse are identified and configured the way `atkbd_connect` and
//! `psmouse_connect` do it, and bytes from both decode to events.

mod common;

use common::*;
use i8042::atkbd::{KbdEvent, Leds};
use i8042::ctrl::{Port, Selftest};
use i8042::psmouse::{MouseRx, MouseState};
use i8042::regs::{CMD_OFF, Ctr, DATA_OFF};
use i8042::wire::{MouseEvent, MouseProtocol};
use i8042::{Config, Quirks};
use i8042_model::{KbdDesc, ModelConfig, MouseDesc};
use sim::{Access, Width};

#[test]
fn attach_touches_nothing() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(
        sim.trace(),
        [] as [sim::Access; 0],
        "attach touches nothing"
    );
    assert!(!ctrl.is_present());
    assert!(!ctrl.is_direct());
    assert_eq!(ctrl.mux_version(), None);
}

#[test]
fn controller_check_flushes_and_selftest_answers_55() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    // Something stale in the output buffer gets flushed.
    sim.with_device(|m, _| m.tap(0x1c, false));
    sim.run(ctrl.controller_check(&sim)).expect("check");
    assert!(ctrl.is_present());
    let flushed = sim
        .trace()
        .iter()
        .filter(|a| matches!(a, Access::Read { offset, .. } if *offset == DATA_OFF))
        .count();
    assert_eq!(flushed, 2, "make and break were flushed");
    sim.clear_trace();
    let r = sim.run(ctrl.controller_selftest(&sim)).expect("selftest");
    assert_eq!(r, Selftest::Passed { attempts: 1 });
    let t = sim.trace();
    let cmd = find_write(&t, CMD_OFF, |v| v == 0xaa).expect("0xaa written");
    assert!(matches!(
        t[cmd],
        Access::Write {
            width: Width::W8,
            ..
        }
    ));
    assert!(t[cmd + 1..].iter().any(
        |a| matches!(a, Access::Read { offset, value, .. } if *offset == DATA_OFF && *value == 0x55)
    ));
}

#[test]
fn controller_init_follows_linux() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.controller_check(&sim)).unwrap();
    sim.clear_trace();
    let ctr = sim.run(ctrl.controller_init(&sim)).expect("init");
    // Two RCTR reads, then WCTR with KBDDIS set and KBDINT clear.
    let t = sim.trace();
    assert_eq!(count_writes(&t, CMD_OFF), 3, "{t:?}");
    let w: Vec<_> = writes(&t, CMD_OFF);
    assert_eq!(w[0].1, 0x20);
    assert_eq!(w[1].1, 0x20);
    assert_eq!(w[2].1, 0x60);
    let data: Vec<_> = writes(&t, DATA_OFF);
    assert_eq!(data, [(Width::W8, u64::from(ctr.0))]);
    assert!(ctr.is_set(Ctr::KBDDIS) && !ctr.is_set(Ctr::KBDINT));
    assert!(ctr.is_set(Ctr::XLATE), "BIOS translation kept");
    assert_eq!(ctrl.initial_ctr().0, 0x45);
    assert!(!ctrl.is_direct());
    assert_eq!(device_ctr(&sim), ctr);
}

#[test]
fn bios_left_direct_mode() {
    let (sim, mut ctrl) = world(ModelConfig {
        initial_ctr: 0x05,
        ..ModelConfig::default()
    });
    let p = bring_up(&sim, &mut ctrl);
    assert!(p.kbd);
    assert!(!p.ctr.is_set(Ctr::XLATE));
    assert!(ctrl.is_direct(), "XLATE clear at probe => direct");
    let kbd = keyboard_up(&sim, &mut ctrl);
    assert_eq!(kbd.id, 0xab83, "raw id without translation");
}

#[test]
fn probe_finds_aux_and_enables_ports() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    let p = bring_up(&sim, &mut ctrl);
    assert_eq!(
        p.selftest, None,
        "RESET_DEFAULT does not self-test at probe"
    );
    assert!(p.kbd);
    assert_eq!(p.aux, Some(None), "legacy AUX, no MUX");
    let ctr = ctrl.ctr();
    assert!(!ctr.is_set(Ctr::KBDDIS) && ctr.is_set(Ctr::KBDINT));
    assert!(!ctr.is_set(Ctr::AUXDIS) && ctr.is_set(Ctr::AUXINT));
    assert_eq!(device_ctr(&sim), ctr);
    let t = sim.trace();
    // The AUX loopback of 0x5a and the IRQ test's 0xa5 came back on AUX.
    let loop_cmd = find_write(&t, CMD_OFF, |v| v == 0xd3).expect("AUX_LOOP");
    assert!(matches!(
        t[loop_cmd + 1..]
            .iter()
            .find(|a| matches!(a, Access::Write { offset, .. } if *offset == DATA_OFF)),
        Some(Access::Write { value: 0x5a, .. })
    ));
    assert!(t.iter().any(
        |a| matches!(a, Access::Read { offset, value, .. } if *offset == DATA_OFF && *value == 0xa5)
    ));
    // AUX toggled off and on (0xa7, 0xa8) during check_aux.
    assert!(find_write(&t, CMD_OFF, |v| v == 0xa7).is_some());
    assert!(find_write(&t, CMD_OFF, |v| v == 0xa8).is_some());
    // MUX handshake attempted and refused (0xa4 echoed).
    assert!(t.iter().any(|a| matches!(a, Access::Write { offset, value, .. } if *offset == DATA_OFF && *value == 0xa4)));
    assert!(!ctrl.mux_present());
}

#[test]
fn probe_with_selftest_and_quirks() {
    let cfg = Config::LINUX.with_quirks(Quirks::RESET_ALWAYS | Quirks::NOMUX | Quirks::NOLOOP);
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let p = bring_up(&sim, &mut ctrl);
    assert_eq!(p.selftest, Some(Selftest::Passed { attempts: 1 }));
    // NOLOOP: AUX_LOOP never written; the IRQ test was skipped.
    assert!(find_write(&sim.trace(), CMD_OFF, |v| v == 0xd3).is_none());
    assert_eq!(p.aux, Some(None));
    // NOKBD leaves the keyboard port disabled (controller_init set
    // KBDDIS); NOAUX never touches AUX, so its bits stay as the BIOS left
    // them (0x45: enabled, no interrupt), exactly as i8042_controller_init.
    let cfg = Config::LINUX.with_quirks(Quirks::NOAUX | Quirks::NOKBD);
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let p = bring_up(&sim, &mut ctrl);
    assert!(!p.kbd && p.aux.is_none());
    assert!(ctrl.ctr().is_set(Ctr::KBDDIS) && !ctrl.ctr().is_set(Ctr::KBDINT));
    assert!(!ctrl.ctr().is_set(Ctr::AUXDIS) && !ctrl.ctr().is_set(Ctr::AUXINT));
    let t = sim.trace();
    for aux_cmd in [0xa7, 0xa8, 0xa9, 0xd3, 0xd4] {
        assert!(
            find_write(&t, CMD_OFF, |v| v == aux_cmd).is_none(),
            "{aux_cmd:#x}"
        );
    }
    assert_eq!(device_ctr(&sim), ctrl.ctr());
}

#[test]
fn mux_controller_is_detected_and_ports_enabled() {
    let (sim, mut ctrl) = world(ModelConfig {
        has_mux: true,
        mux_version: 0x51,
        ..ModelConfig::default()
    });
    let p = bring_up(&sim, &mut ctrl);
    assert_eq!(p.aux, Some(Some(0x51)));
    assert!(ctrl.mux_present());
    assert!(sim.with_device(|m, _| m.mux_mode()));
    // enable_mux_ports: 0x90..0x93 each followed by 0xa8.
    let w: Vec<u64> = writes(&sim.trace(), CMD_OFF)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    for n in 0x90..=0x93u64 {
        let i = w.iter().position(|&v| v == n).expect("prefix");
        assert_eq!(w[i + 1], 0xa8);
    }
    assert!(sim.logs().iter().any(|(_, l)| l.contains("rev 5.1")));
    // A mouse on MUX port 0 still works through MUX_SEND.
    let mut mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::IntelliMouse);
    assert_eq!(mouse.protocol(), MouseProtocol::IntelliMouse);
    assert!(find_write(&sim.trace(), CMD_OFF, |v| v == 0x90).is_some());
    // Its packets arrive tagged with MUX port 0 (status bits 7:6) and no
    // MUXERR, so `poll` routes them to `Port::Mux(0)` unflagged.
    sim.with_device(|m, _| {
        m.mouse_move(MouseEvent {
            dx: 4,
            dy: -1,
            dz: 0,
            dh: 0,
            buttons: MouseEvent::LEFT,
        });
    });
    sim.tick();
    let mut got = None;
    while let Some(b) = ctrl.poll() {
        assert_eq!(b.port, Port::Mux(0));
        assert!(!b.flags.timeout && !b.flags.parity);
        if let MouseRx::Packet(e) = mouse.receive_byte(b.rx()) {
            got = Some(e);
        }
        sim.tick();
    }
    let e = got.expect("one packet");
    assert_eq!((e.dx, e.dy, e.buttons), (4, -1, MouseEvent::LEFT));
}

#[test]
fn keyboard_identify_configure_and_decode() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.clear_trace();
    let mut kbd = keyboard_up(&sim, &mut ctrl);
    assert_eq!(kbd.id, 0xab41, "QEMU answers 0x41 when translating");
    assert_eq!(kbd.set(), 2);
    assert!(kbd.dec.translated);
    let m = sim.with_device(|m, _| m.keyboard().cloned().unwrap());
    assert!(m.scanning);
    assert_eq!(m.leds, 0);
    assert_eq!(m.typematic, 0);
    // The bytes went to the data register: f2, f5, ed 00, f3 00, f4.
    let data: Vec<u64> = writes(&sim.trace(), DATA_OFF)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert_eq!(data, [0xf2, 0xf5, 0xed, 0x00, 0xf3, 0x00, 0xf4]);
    // LEDs.
    let t = *ctrl.config();
    {
        let mut port = ctrl.kbd_port();
        sim.run(kbd.set_leds(
            &sim,
            &mut port,
            &t,
            Leds {
                scroll: false,
                num: true,
                caps: true,
            },
        ))
        .unwrap();
    }
    assert_eq!(sim.with_device(|m, _| m.keyboard().unwrap().leds), 6);
    // A key: set-2 0x1c ('A') arrives translated as 0x1e / 0x9e.
    sim.with_device(|m, _| m.tap(0x1c, false));
    sim.tick();
    assert_eq!(sim.asserted_vectors(), vec![1]);
    let mut events = Vec::new();
    while let Some(b) = ctrl.poll() {
        assert_eq!(b.port, Port::Kbd);
        if let Some(e) = kbd.receive_byte(b.rx()) {
            events.push(e);
        }
        sim.tick();
    }
    assert_eq!(
        events,
        [
            KbdEvent::Key {
                keycode: 30,
                scancode: 0x1e,
                release: false
            },
            KbdEvent::Key {
                keycode: 30,
                scancode: 0x1e,
                release: true
            }
        ]
    );
    // Right Ctrl: e0 14 -> e0 1d translated.
    sim.with_device(|m, _| m.key(0x14, true, false));
    sim.tick();
    let mut ev = None;
    while let Some(b) = ctrl.poll() {
        ev = kbd.receive_byte(b.rx()).or(ev);
        sim.tick();
    }
    assert_eq!(
        ev,
        Some(KbdEvent::Key {
            keycode: 97,
            scancode: 0x9d,
            release: false
        })
    );
}

#[test]
fn keyboard_on_direct_controller_decodes_set2() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        Config::LINUX.with_quirks(Quirks::DIRECT),
    );
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.is_direct() && !ctrl.ctr().is_set(Ctr::XLATE));
    let mut kbd = keyboard_up(&sim, &mut ctrl);
    assert_eq!(kbd.id, 0xab83);
    sim.with_device(|m, _| m.tap(0x5a, false)); // Enter
    sim.tick();
    let mut events = Vec::new();
    while let Some(b) = ctrl.poll() {
        if let Some(e) = kbd.receive_byte(b.rx()) {
            events.push(e);
        }
        sim.tick();
    }
    assert_eq!(
        events,
        [
            KbdEvent::Key {
                keycode: 28,
                scancode: 0x5a,
                release: false
            },
            KbdEvent::Key {
                keycode: 28,
                scancode: 0x5a,
                release: true
            }
        ]
    );
}

#[test]
fn keyboard_without_getid_is_abba() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // A keyboard that NAKs GETID (both attempts) but takes SETLEDS.
    sim.with_device(|m, _| m.inject(i8042_model::Fault::KbdNak { n: 2 }));
    let t = *ctrl.config();
    let mut kbd = i8042::Keyboard::new(true);
    let mut port = ctrl.kbd_port();
    let id = sim.run(kbd.probe(&sim, &mut port, &t, false)).unwrap();
    assert_eq!(id, 0xabba);
}

#[test]
fn mouse_reset_probe_extensions_and_packets() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.clear_trace();
    let mut mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::Explorer);
    assert_eq!(mouse.protocol(), MouseProtocol::Explorer);
    assert_eq!(mouse.state(), MouseState::Activated);
    let m = sim.with_device(|m, _| m.mouse().cloned().unwrap());
    assert_eq!(m.id, 4);
    assert!(m.reporting);
    assert_eq!(m.rate, 100);
    assert_eq!(m.resolution, 3, "200 cpi");
    assert!(!m.scale21);
    // Every byte to the mouse went through AUX_SEND (0xd4).
    let cmds: Vec<u64> = writes(&sim.trace(), CMD_OFF)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert!(cmds.iter().all(|&c| c == 0xd4), "{cmds:?}");
    let data: Vec<u64> = writes(&sim.trace(), DATA_OFF)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert_eq!(&data[..4], &[0xff, 0xf2, 0xf6, 0xf3]);
    // Motion.
    let want = MouseEvent {
        dx: -3,
        dy: 5,
        dz: 1,
        dh: 0,
        buttons: MouseEvent::LEFT | MouseEvent::SIDE,
    };
    sim.with_device(|m, _| m.mouse_move(want));
    sim.tick();
    assert_eq!(sim.asserted_vectors(), vec![12]);
    let mut got = None;
    while let Some(b) = ctrl.poll() {
        assert_eq!(b.port, Port::Aux);
        if let MouseRx::Packet(e) = mouse.receive_byte(b.rx()) {
            got = Some(e);
        }
        sim.tick();
    }
    assert_eq!(got, Some(want));
}

#[test]
fn plain_and_intellimouse_mice() {
    let (sim, mut ctrl) = world(ModelConfig {
        mouse: Some(MouseDesc {
            intellimouse: false,
            explorer: false,
            ..MouseDesc::default()
        }),
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::Explorer);
    assert_eq!(mouse.protocol(), MouseProtocol::Ps2);
    let (sim, mut ctrl) = world(ModelConfig {
        mouse: Some(MouseDesc {
            intellimouse: true,
            explorer: false,
            ..MouseDesc::default()
        }),
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::Explorer);
    assert_eq!(mouse.protocol(), MouseProtocol::IntelliMouse);
    // max_proto caps the search.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::Ps2);
    assert_eq!(mouse.protocol(), MouseProtocol::Ps2);
}

#[test]
fn poll_routes_both_devices_and_reset_restores_ctr() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut kbd = keyboard_up(&sim, &mut ctrl);
    let mut mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::IntelliMouse);
    sim.with_device(|m, _| {
        m.tap(0x16, false); // '1'
        m.mouse_move(MouseEvent {
            dx: 1,
            dy: 1,
            dz: 0,
            dh: 0,
            buttons: 0,
        });
    });
    sim.tick();
    let (mut keys, mut packets) = (0, 0);
    while let Some(b) = ctrl.poll() {
        match b.port {
            Port::Kbd => {
                if kbd.receive_byte(b.rx()).is_some() {
                    keys += 1;
                }
            }
            Port::Aux | Port::Mux(_) => {
                if matches!(mouse.receive_byte(b.rx()), MouseRx::Packet(_)) {
                    packets += 1;
                }
            }
        }
        sim.tick();
    }
    assert_eq!((keys, packets), (2, 1));
    sim.run(ctrl.controller_reset(&sim, false));
    assert_eq!(device_ctr(&sim).0, 0x45, "BIOS CTR restored");
    assert!(sim.with_device(|m, _| m.stats.bad_width == 0 && m.stats.bad_offset == 0));
}

#[test]
fn custom_register_offsets() {
    let mc = ModelConfig {
        data_off: 0x10,
        cmd_off: 0x18,
        ..ModelConfig::default()
    };
    let cfg = Config {
        data_off: 0x10,
        cmd_off: 0x18,
        ..Config::LINUX
    };
    let (sim, mut ctrl) = world_with(mc, cfg);
    let p = bring_up(&sim, &mut ctrl);
    assert!(p.kbd);
    assert!(count_writes(&sim.trace(), 0x18) > 0);
    assert_eq!(count_writes(&sim.trace(), CMD_OFF), 0);
    let _ = KbdDesc::default();
}

/// Registers that are `Sync` (unlike `ArrayMmio`): the control futures
/// borrow the controller across awaits, so they are `Send` iff `M: Sync`.
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, _: usize) -> u32 {
        0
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

#[test]
fn control_futures_are_send() {
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let mut ctrl = i8042::Controller::new(SyncRegs, i8042::Config::LINUX);
    let fut = ctrl.probe(&hal);
    hw::testing::assert_send(&fut);
    // The README records these (debug build).
    let probe = size_of_val(&fut);
    drop(fut);
    let fut = bring_up_any(&hal, &mut ctrl);
    hw::testing::assert_send(&fut);
    let kbd = size_of_val(&fut);
    std::println!("probe future {probe} B, probe + keyboard bring-up {kbd} B");
    assert!(probe <= 16 * 1024 && kbd <= 32 * 1024, "{probe} {kbd}");
}
