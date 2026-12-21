//! Link packing checks.
#[kani::proof]
fn aux_header() {
    let addr: u32 = kani::any();
    let n: u8 = kani::any();
    if let Ok(q) = dp::aux::Request::new(dp::aux::Command::NativeRead, addr, n.into()) {
        let v = crate::aux::header(q);
        assert_eq!(v.0 >> 28, 9);
        assert_eq!((v.0 >> 8) & 0xfffff, addr);
        assert_eq!((v.0 & 63) + 1, u32::from(n));
    }
}

#[kani::proof]
fn timer_fields_fit() {
    let mhz: u16 = kani::any();
    let div = crate::wire::divisors(mhz);
    assert_eq!(div.is_some(), (2..=256).contains(&mhz));
    if let Some([hpd, hdcp, gtc, aux, man, a10]) = div {
        assert!(hpd <= 0x7ffff && hdcp <= 0xfff && gtc <= 0x3ffff);
        assert!(aux <= 255 && man <= 255 && a10 <= 0xfff);
        assert_eq!(a10, (aux + 1) * 10);
    }
}

#[kani::proof]
fn packed_pcm_frames() {
    use crate::{Audio, Format, Sampling};
    let channels: u8 = kani::any();
    let packed: bool = kani::any();
    let audio = Audio {
        channels,
        format: if packed {
            Format::Packed16
        } else {
            Format::Word24
        },
        rate: Sampling::Hz48000,
        allocation: 0,
    };
    let fifo = audio.fifo(hw::BusAddr(0));
    assert_eq!(
        fifo.is_ok(),
        (2..=8).contains(&channels) && (!packed || channels & 1 == 0)
    );
    if let Ok(p) = fifo {
        assert!(p.burst >= 1 && p.burst <= 8);
        assert_eq!(
            p.burst_bytes(),
            u32::from(channels) * if packed { 2 } else { 4 }
        );
        assert_eq!((audio.packet().unwrap()[0] & 7) + 1, channels);
    }
}

#[kani::proof]
fn link_budget() {
    use crate::{Depth, Lanes, Link, Rate, wire::Transport};
    let link = Link::new(Rate::Hbr2, Lanes::Two);
    let clock: u32 = kani::any();
    let result = Transport::new(link, clock, Depth::Eight);
    assert_eq!(result.is_ok(), clock > 0 && clock <= 360_000);
    if let Ok(t) = result {
        assert!(t.whole <= 32);
        assert!(t.fraction < 1_000_000_000);
        assert_eq!(t.mn, [clock, 540_000]);
    }
}

#[kani::proof]
fn training_encoding() {
    use crate::Pattern;
    let pattern = match kani::any::<u8>() {
        0 => Pattern::Normal,
        1 => Pattern::Tps1,
        2 => Pattern::Tps2,
        3 => Pattern::Tps3,
        _ => Pattern::Tps4,
    };
    let (code, bypass) = crate::training::pattern(pattern);
    let dpcd = pattern.encode();
    assert_eq!(bypass, dpcd & 32 != 0);
    assert_eq!(code, if dpcd == 7 { 5 } else { u32::from(dpcd & 7) });
}

#[kani::proof]
fn crc_access_is_scoped() {
    let base: u64 = kani::any();
    let off: usize = kani::any();
    let write: bool = kani::any();
    let phys = crate::integrity::address(base, off, write);
    let known = matches!(off, 0x58e0 | 0x550c) || !write && matches!(off, 0x5500 | 0x5504 | 0x5508);
    assert_eq!(
        phys.is_some(),
        known && base.is_multiple_of(4) && base <= u64::from(u32::MAX).saturating_sub(off as u64)
    );
    if let Some(addr) = phys {
        assert_eq!(base.checked_add(off as u64), Some(u64::from(addr)));
    }
}

#[kani::proof]
fn fifo_status() {
    let buffer: u32 = kani::any();
    let latency: u32 = kani::any();
    let sample =
        crate::FifoStatus::decode(crate::regs::Buffer(buffer), crate::regs::Latency(latency));
    assert_eq!(u32::from(sample.level), (buffer >> 5) & 127);
    assert_eq!(sample.request, latency & (1 << 18) != 0);
    assert_eq!(sample.acknowledge, latency & (1 << 21) != 0);
}
