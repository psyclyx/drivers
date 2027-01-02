//! A Synaptics pad as the PS/2 side sees it: recognised, asked, silenced,
//! and had back as a mouse.

mod common;

use common::*;
use i8042::psmouse::{Mouse, MouseRx, MouseState};
use i8042::synaptics::{Synaptics, query};
use i8042::wire::{MouseEvent, MouseProtocol};
use i8042_model::{ModelConfig, MouseDesc, SynapticsDesc};

fn with(pad: Option<SynapticsDesc>) -> (S, Ctrl) {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            mouse: Some(MouseDesc {
                synaptics: pad,
                ..MouseDesc::default()
            }),
            ..ModelConfig::default()
        },
        fast_cfg(),
    );
    bring_up(&sim, &mut ctrl);
    (sim, ctrl)
}

fn ask(sim: &S, ctrl: &mut Ctrl) -> (Mouse, Option<Synaptics>) {
    let cfg = *ctrl.config();
    let mut mouse = Mouse::new();
    let mut port = ctrl.aux_port(None);
    sim.run(mouse.reset(sim, &mut port, &cfg)).expect("reset");
    let s = sim.run(mouse.synaptics(sim, &mut port, &cfg)).expect("ask");
    (mouse, s)
}

#[test]
fn a_pad_with_a_second_bus_says_so() {
    let (sim, mut ctrl) = with(Some(SynapticsDesc::intertouch()));
    let (mut mouse, s) = ask(&sim, &mut ctrl);
    let s = s.expect("a Synaptics pad");
    assert_eq!((s.version(), s.board), (0x801, 3157));
    assert!(s.intertouch() && s.clickpad() && s.stick_buttons() && s.pass_through());
    // Silenced, as it is handed over.
    let cfg = *ctrl.config();
    let mut port = ctrl.aux_port(None);
    sim.run(mouse.deactivate(&sim, &mut port, &cfg)).unwrap();
    assert_eq!(mouse.state(), MouseState::CmdMode);
    assert!(!sim.with_device(|m, _| m.mouse().unwrap().reporting));
}

#[test]
fn it_is_an_ordinary_mouse_afterwards() {
    let (sim, mut ctrl) = with(Some(SynapticsDesc::intertouch()));
    ask(&sim, &mut ctrl);
    let mut mouse = mouse_up(&sim, &mut ctrl, MouseProtocol::Explorer);
    let e = MouseEvent {
        dx: 5,
        dy: -3,
        ..MouseEvent::default()
    };
    sim.with_device(|m, _| m.mouse_move(e));
    sim.advance(ms(1));
    let got = core::iter::from_fn(|| ctrl.poll()).find_map(|b| match mouse.receive_byte(b.rx()) {
        MouseRx::Packet(e) => Some(e),
        _ => None,
    });
    assert_eq!(got, Some(e));
}

#[test]
fn other_mice_are_none() {
    let (sim, mut ctrl) = with(None);
    assert_eq!(ask(&sim, &mut ctrl).1, None);
}

#[test]
fn old_pads_have_no_board_and_no_second_bus() {
    let old = SynapticsDesc {
        answers: vec![
            (query::IDENTIFY, [0x02, 0x47, 0x07]),
            (query::MODEL, [1, 2, 3]),
            (query::FIRMWARE_ID, [0, 0, 1]),
            // Modes are not asked before 7.5.
            (query::MODES, [0xff, 0xff, 0xff]),
            (query::CAPABILITIES, [0x00, 0x47, 0xff]),
            (query::EXT_CAPAB_0C, [0xff, 0xff, 0xff]),
        ],
    };
    let (sim, mut ctrl) = with(Some(old.clone()));
    let s = ask(&sim, &mut ctrl).1.unwrap();
    // Without the extended ones its capabilities count for nothing.
    assert_eq!((s.board, s.capabilities, s.ext_0c), (0, 0, 0));
    assert!(!s.intertouch());
    // Its submodel must be right.
    let mut odd = old;
    odd.answers[4].1[1] = 0;
    let (sim, mut ctrl) = with(Some(odd));
    assert_eq!(ask(&sim, &mut ctrl).1, None);
}

#[test]
fn the_board_whose_second_bus_is_broken() {
    let mut pad = SynapticsDesc::intertouch();
    for (q, b) in &mut pad.answers {
        if *q == query::MODES {
            *b = [0x2a, 0xa2, 0];
        }
    }
    let (sim, mut ctrl) = with(Some(pad));
    let s = ask(&sim, &mut ctrl).1.unwrap();
    assert_eq!(s.board, 2722);
    assert!(!s.intertouch() && s.clickpad());
}

#[test]
fn a_pointing_stick_says_so() {
    for (id, want) in [
        (Some([3, 6]), Some((3, 6))),
        (Some([0, 1]), None),
        (None, None),
    ] {
        let model = ModelConfig {
            mouse: Some(MouseDesc {
                trackpoint: id,
                ..MouseDesc::default()
            }),
            ..ModelConfig::default()
        };
        let (sim, mut ctrl) = world_with(model, fast_cfg());
        bring_up(&sim, &mut ctrl);
        let cfg = *ctrl.config();
        let mut mouse = Mouse::new();
        let mut port = ctrl.aux_port(None);
        sim.run(mouse.reset(&sim, &mut port, &cfg)).unwrap();
        let got = sim.run(mouse.trackpoint(&sim, &mut port, &cfg)).unwrap();
        assert_eq!(got.map(|t| (t.variant, t.firmware)), want);
    }
}
