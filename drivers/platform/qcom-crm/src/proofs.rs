use crate::{
    Config,
    ctrl::position,
    regs::{Channel, Irq, Layout, Parameters},
};

fn config() -> Config {
    match kani::any::<u8>() % 3 {
        0 => Config::CAMERA,
        1 => Config::DISPLAY,
        _ => Config::PCIE,
    }
}
fn slot(l: &Layout, clients: u8) -> (u8, usize, u8, u8) {
    let (c, k, i, s): (u8, usize, u8, u8) = (kani::any(), kani::any(), kani::any(), kani::any());
    kani::assume(c < clients && k < 3 && s < l.states);
    kani::assume(i < l.room[k]);
    (c, k, i, s)
}
/// Every kept vote has its own place.
#[kani::proof]
#[kani::unwind(4)]
fn kept_votes() {
    let cfg = config();
    let (a, b) = (
        slot(cfg.layout, cfg.hardware),
        slot(cfg.layout, cfg.hardware),
    );
    let at = |v: (u8, usize, u8, u8)| position(cfg.layout, v.0, v.1, v.2, v.3);
    assert!(at(a) < 200);
    assert!(a == b || at(a) != at(b));
}
/// Votes of hardware clients never overlap each other, nor the channel
/// and software registers.
#[kani::proof]
#[kani::unwind(4)]
fn registers() {
    let cfg = config();
    let l = cfg.layout;
    let (a, b) = (slot(l, cfg.hardware), slot(l, cfg.hardware));
    let (x, y): (usize, usize) = (kani::any(), kani::any());
    kani::assume(x < 2 && y < 2);
    let at = |v: (u8, usize, u8, u8), ch| l.hardware(v.0, ch, v.1, v.2, v.3).offset;
    assert!((a, x) == (b, y) || at(a, x) != at(b, y));
    let start = usize::from(a.0) * l.client;
    assert!(at(a, x) >= start && at(a, x) < l.channel(a.0, Channel::Busy).offset);
    assert!(l.channel(a.0, Channel::Behave).offset < l.software(a.0, 0, 0, 0).offset);
    assert!(l.trigger(a.0).offset < start + l.client);
    // Software votes end before the completion of their kind begins.
    let i: u8 = kani::any();
    kani::assume(i < l.room[2]);
    assert!(l.software(0, 2, i, 2).offset < l.irq(0, 2, 0, Irq::Status).offset);
}
#[kani::proof]
fn parameters() {
    let p = Parameters::decode(kani::any(), kani::any());
    assert!(p.resources[0] < 16 && p.resources[1] < 32 && p.resources[2] < 32);
    assert!(p.hardware < 16 && p.software < 32 && p.channels < 4 && p.states < 16);
}
