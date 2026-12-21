//! Command and timing invariants.
use crate::{
    Clock, Config, Cpu, Detected,
    regs::{Command, FrameControl, Params},
    wire,
};
use soundwire::{Frame, Number, Port};
#[kani::proof]
fn command_packing() {
    let dev: u8 = kani::any();
    let reg: u16 = kani::any();
    let tag: u8 = kani::any();
    let write: Option<u8> = kani::any();
    if let Ok(cmd) = wire::command(dev, reg, tag, write) {
        assert_eq!(cmd.get(Command::DEVICE), u32::from(dev));
        assert_eq!(cmd.get(Command::REG), u32::from(reg));
        assert_eq!(cmd.get(Command::ID), u32::from(tag));
        assert_eq!(cmd.get(Command::DATA), u32::from(write.unwrap_or(1)));
        assert!(tag < 15 || dev == 15);
        assert!(Number::new(dev).is_some() || dev == 15 && write.is_some());
    }
}
#[kani::proof]
fn command_tags() {
    let tag: u8 = kani::any();
    let n = wire::next_tag(tag);
    assert!(n < 15);
    if tag < 15 {
        assert_eq!(n, (tag + 1) % 15);
    }
}
#[kani::proof]
fn frame_shape() {
    let hz: u32 = kani::any();
    let v = Clock::Mhz9p6;
    let shape = Frame::decode(15).unwrap();
    let old = FrameControl(kani::any());
    if let Ok(ctl) = v.control(hz, shape, old) {
        assert_eq!(hz << ctl.get(FrameControl::CLK_DIV), v as u32);
        assert_eq!(ctl.0 & 255, 15);
        assert_eq!(ctl.0 & 0xff00_f800, old.0 & 0xff00_f800);
        assert_eq!((ctl.get(FrameControl::SSP_PERIOD) + 1) * 3_200_000, 2 * hz);
    }
}
#[kani::proof]
fn bit_rate_selection() {
    let rate: u32 = kani::any();
    let clock = Clock::Mhz12p288;
    if let Ok(hz) = clock.bus_hz(rate) {
        assert!(hz >= rate && hz <= clock as u32);
        assert!((clock as u32 / hz).is_power_of_two());
    } else {
        assert!(rate > clock as u32);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn detect_limits() {
    let p = Params(kani::any());
    let cfg = Config::new(Clock::Mhz9p6, Cpu::Primary);
    if let Ok(c) = Detected::from_raw(0x0106_0000, p, cfg) {
        assert!(c.ports > 0 && c.ports <= 8);
        assert!(c.devices > 0 && c.devices <= 6);
        assert!(c.write_depth > 0 && c.read_depth > 0);
        assert!(Port::new(c.ports).is_some());
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn group_clock_sum() {
    use soundwire::Request;
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let requests = [
        Request {
            rate: a,
            ..Request::EMPTY
        },
        Request {
            rate: b,
            ..Request::EMPTY
        },
    ];
    let sum = u64::from(a) + u64::from(b);
    match crate::mapping::aggregate(&requests) {
        Ok(rate) => assert_eq!(u64::from(rate), sum),
        Err(_) => assert!(sum > u64::from(u32::MAX)),
    }
}

#[kani::proof]
#[kani::unwind(25)]
fn active_frame() {
    let rate: u32 = kani::any();
    let clk = Clock::Mhz9p6;
    if let Ok(frame) = clk.frame_for(rate, true) {
        assert_eq!(
            frame.columns(),
            if (1..=600_000).contains(&rate) { 2 } else { 16 }
        );
        assert_eq!(frame.rows(), 50);
        assert!(
            clk.control(clk.bus_hz(rate).unwrap(), frame, FrameControl(0))
                .is_ok()
        );
    }
}
