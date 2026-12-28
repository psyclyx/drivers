//! Pad table and codec groups of the SM8850 low power island, from the
//! devicetree of the OnePlus 15.
use hw::Window;
use lpass_lpi::{
    Config, Controller, Direction, Error, Pad, Pull, Setting, Settings, Slew, Unsupported,
    codec::{Group, Mode, Profiles, Wake},
};
use lpass_lpi_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

/// Highest function of each pad. Every pad has all functions below it,
/// except pad 13, which lacks the fourth.
const LAST: [u8; 23] = [
    2, 2, 2, 2, 2, 3, 2, 2, 2, 3, 2, 2, 2, 5, 2, 2, 2, 2, 2, 3, 3, 1, 2,
];
const PADS: [Pad; 23] = {
    let mut pads = [Pad {
        slot: 0,
        functions: 0,
        slew: Some(Slew::Local(11)),
    }; 23];
    let mut i = 0;
    while i < pads.len() {
        pads[i].slot = i as u8;
        pads[i].functions = (2 << LAST[i]) - 1;
        i += 1;
    }
    pads[13].functions = 0b10_1111;
    pads
};
const fn clock(pin: u8, mux: u8) -> Setting {
    Setting {
        pin,
        settings: Settings {
            mux,
            drive_ma: 2,
            direction: Direction::Input,
            pull: Pull::None,
            slew: Some(1),
        },
    }
}
const fn data(pin: u8, mux: u8) -> Setting {
    let mut s = clock(pin, mux);
    s.settings.pull = Pull::Keeper;
    s
}
const fn sleep(pin: u8, mux: u8) -> Setting {
    let mut s = clock(pin, mux);
    s.settings.pull = Pull::Down;
    s.settings.slew = None;
    s
}
/// Capture, receive, haptics and Bluetooth links.
const TX: Profiles<'static, 4> = Profiles {
    active: &[clock(0, 1), data(1, 1), data(2, 1), data(14, 1)],
    sleep: &[sleep(0, 1), sleep(1, 1), sleep(2, 1), sleep(14, 1)],
    alternate: None,
};
const RX: Profiles<'static, 3> = Profiles {
    active: &[clock(3, 1), data(4, 1), data(5, 1)],
    sleep: &[sleep(3, 1), sleep(4, 1), sleep(5, 1)],
    alternate: None,
};
const WSA2: Profiles<'static, 2> = Profiles {
    active: &[clock(15, 2), data(16, 2)],
    sleep: &[sleep(15, 2), sleep(16, 2)],
    alternate: None,
};
const BT: Profiles<'static, 2> = Profiles {
    active: &[clock(19, 3), data(20, 3)],
    sleep: &[sleep(19, 3), sleep(20, 3)],
    alternate: None,
};
type Pins = Controller<'static, Window<SimMmio<Model>>>;
fn select<const N: usize>(pins: &mut Pins, profiles: Profiles<'static, N>) -> Vec<Setting> {
    let gates: [u8; 0] = [];
    let mut group = Group::bind(pins, profiles, Wake::Disabled, gates, |_| {
        Ok::<_, Error>(false)
    })
    .unwrap();
    group
        .vote(pins, |_, _| Ok::<_, Error>(()), 0, Mode::Active)
        .unwrap();
    profiles.active.to_vec()
}
#[test]
fn links_share_the_island_without_a_slew_window() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut pins = Controller::new(Window::new(s.mmio(), 0), None, Config::new(&PADS)).unwrap();
    pins.start(&s).unwrap();
    let mut active = select(&mut pins, TX);
    active.extend(select(&mut pins, RX));
    active.extend(select(&mut pins, WSA2));
    active.extend(select(&mut pins, BT));
    assert_eq!(active.len(), 11);
    let words = [0, 1, 3, 15, 16, 19, 20].map(|slot| s.with_device(|m, _| m.config_word(slot)));
    assert_eq!(words, [0x804, 0x806, 0x804, 0x808, 0x80a, 0x80c, 0x80e]);
    for Setting { pin, settings } in active {
        assert_eq!(pins.save(pin).unwrap().settings(), settings);
    }
}
#[test]
fn unknown_functions_are_refused() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut pins = Controller::new(Window::new(s.mmio(), 0), None, Config::new(&PADS)).unwrap();
    pins.start(&s).unwrap();
    for (pin, mux) in [(13, 4), (21, 2), (0, 3), (19, 4)] {
        assert_eq!(
            pins.configure(pin, clock(pin, mux).settings),
            Err(Error::Unsupported(Unsupported::Function(mux)))
        );
    }
    // The debug clock is the only fifth function.
    pins.configure(13, clock(13, 5).settings).unwrap();
}
