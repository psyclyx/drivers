//! QMP v3 bounded field proofs.
use crate::{Drive, Layout, Level, Link, Mode, Orientation, Rate, Wake, Write};
use core::time::Duration;
use hw::Reg;

#[kani::proof]
#[kani::unwind(6)]
fn usb_program_isolated() {
    let offset: usize = kani::any();
    let entry = Write {
        reg: Reg::new(offset),
        value: kani::any(),
        delay: Duration::ZERO,
    };
    if entry.valid() {
        assert!(offset >= 0x1000 && offset + 4 <= 0x2000);
        assert!(offset % 4 == 0);
        assert!(offset < 0x1a00 || offset >= 0x1c0c);
        assert!(offset != 0x1cd8 && offset != 0x1cdc);
        assert!(offset != 0x1d74);
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn sm8850_program_isolated() {
    let layout = Layout::SM8850;
    let offset: usize = kani::any();
    if layout.accepts(&Write::new(offset, kani::any())) {
        assert!(offset >= 0x1000 && offset < 0x2200 && offset % 4 == 0);
        for owned in [
            layout.sw_reset,
            layout.power_down,
            layout.start,
            layout.autonomous,
            layout.wake_clear,
            layout.wake_status,
        ] {
            assert!(offset != owned.offset);
        }
        assert!(offset != layout.status.offset && offset != layout.clamp.offset);
    }
}

#[kani::proof]
fn wake_bits() {
    let old: u32 = kani::any();
    let wake = match kani::any::<u8>() {
        0 => Wake::HostIdle,
        1 => Wake::Receiver,
        _ => Wake::SuperSpeed,
    };
    let result = wake.autonomous(old);
    assert_eq!(result & !0x13, old & !0x13);
    assert_eq!(result & 1 != 0, wake != Wake::HostIdle);
    assert_eq!(result & 2 != 0, wake == Wake::SuperSpeed);
    assert_eq!(result & 16 != 0, wake == Wake::Receiver);
}

#[kani::proof]
fn port_and_lane_budget() {
    let mode = match kani::any::<u8>() {
        0 => Mode::Usb,
        1 => Mode::Dp,
        2 => Mode::UsbDp,
        3 => Mode::UsbCombo,
        _ => Mode::ExternalDp,
    };
    assert_eq!(mode.held() & 12 != 0, !mode.usb());
    assert_eq!(mode.held() & 3 != 0, mode.bits() & 2 == 0);
    assert_eq!(mode.dp_lanes() == 4, !mode.usb());
    assert_eq!(mode.dp_lanes() == 2, mode == Mode::UsbDp);
    let orientation = if kani::any() {
        Orientation::Reverse
    } else {
        Orientation::Normal
    };
    let lanes = if kani::any() { 4 } else { 2 };
    let link = Link {
        rate: Rate::Hbr,
        lanes,
    };
    let (pd, mux) = link.mux(orientation);
    assert_eq!(pd & 0x18 == 0x18, lanes == 4);
    assert_eq!(pd & 8 != 0, lanes == 4 || orientation.port() == 3);
    assert_eq!(mux == 0x5c, orientation.port() == 2);
}

fn rate() -> Rate {
    match kani::any::<u8>() {
        0 => Rate::Rbr,
        1 => Rate::Hbr,
        2 => Rate::Hbr2,
        _ => Rate::Hbr3,
    }
}

#[kani::proof]
fn clock_ratios() {
    let rate = rate();
    let c = rate.clocks();
    let mbps: u64 = match rate {
        Rate::Rbr => 1620,
        Rate::Hbr => 2700,
        Rate::Hbr2 => 5400,
        Rate::Hbr3 => 8100,
    };
    let divide = match c.div {
        0 => 6,
        1 => 2,
        2 => 4,
        _ => 0,
    };
    assert_eq!(u64::from(c.link) * 10, mbps * 1_000_000);
    assert_eq!(u64::from(c.pixel) * divide, mbps * 1_000_000);
}

#[kani::proof]
#[kani::unwind(6)]
fn drive_ranges() {
    let a = Level {
        swing: kani::any(),
        pre: kani::any(),
    };
    let b = Level {
        swing: kani::any(),
        pre: kani::any(),
    };
    let levels = [a, b, a, b];
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= 4);
    let drive = Drive::for_lanes(rate(), &levels[..n]);
    let swing = if n == 1 {
        a.swing
    } else {
        a.swing.max(b.swing)
    };
    let pre = if n == 1 { a.pre } else { a.pre.max(b.pre) };
    assert_eq!(
        drive.is_some(),
        matches!(n, 1 | 2 | 4) && u16::from(swing) + u16::from(pre) <= 3
    );
    if let Some(d) = drive {
        assert_eq!(d.voltage & 0xe0, 0x20);
        assert_eq!(d.emphasis & 0xe0, 0x20);
    }
}
