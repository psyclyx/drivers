//! Clock, channel mapping and numerical invariants.
use crate::{
    Bank, Config, Detected, Divider, Family, Input, Root, Timeouts, Version, clock::Demand,
    dma_input, impedance_gain, rate_code,
};
use lpass_clock::Mask;
#[kani::proof]
fn identity() {
    let low: u8 = kani::any();
    let high: u8 = kani::any();
    let r = Detected::decode(low, high);
    assert_eq!(r.is_ok(), matches!((low, high), (1, 15) | (2, 14)));
    if let Ok(id) = r {
        assert!(id.tx <= 8 && id.va <= 4);
    }
}
/// The revision byte only ever adds 2.8, and never changes an older chip.
#[kani::proof]
fn revisions() {
    let ids: [u8; 3] = kani::any();
    let r = Detected::identify(ids);
    if ids[2] >> 4 != 8 {
        assert_eq!(r, Detected::decode(ids[0], ids[1]));
    }
    if let Ok(id) = r {
        assert!(id.tx <= 8 && id.va <= 4);
        if id.version == Version::V2p8 {
            assert!(ids[0] == 2 && ids[1] & 0xe == 0xe);
        }
    }
}
#[kani::proof]
fn dma() {
    let n: u8 = kani::any();
    let r = dma_input(n);
    assert_eq!(r.is_ok(), n < 6);
    if let Ok((p, m)) = r {
        assert!(p < 4 && matches!(m, 1 | 2));
        assert_eq!(if p < 2 { 2 * p + m - 1 } else { p + 2 }, n);
    }
}
#[kani::proof]
fn sources() {
    let n: u8 = kani::any();
    let local = Input::Dmic(n).fields();
    let wire = Input::SoundWire(n).fields();
    assert_eq!(local.is_ok(), n < 8);
    assert_eq!(wire.is_ok(), n < 12);
    if let Ok((v, sel)) = local {
        assert_eq!(v >> 4, n + 1);
        assert_eq!(v & 15 | sel, 0);
    }
    if let Ok((v, sel)) = wire {
        assert_eq!(v, n + 1);
        assert!(v < 16 && sel == 1);
    }
}
#[kani::proof]
fn clock_divider() {
    let hz: u32 = kani::any();
    if let Some(d) = Divider::from_hz(hz) {
        assert_eq!(hz, d.hz());
        assert!((d as u8) << 1 <= 0xe);
    }
}
#[kani::proof]
fn rates() {
    let hz: u32 = kani::any();
    if let Ok((c, family)) = rate_code(hz) {
        assert!(c < 16 && hz > 0);
        assert_eq!(family == Family::Native, hz.is_multiple_of(44100));
    }
}
#[kani::proof]
fn gain_ceiling() {
    let z: u16 = kani::any();
    let (value, trim) = impedance_gain(z);
    assert!((-14..=0).contains(&value));
    assert_eq!(value == 0, z >= 13);
    assert_eq!(trim, z == 6 || z == 12);
}
#[kani::proof]
fn migration() {
    let d = Demand {
        rx: if kani::any() {
            Some(if kani::any() {
                Family::Integer
            } else {
                Family::Native
            })
        } else {
            None
        },
        link: if kani::any() {
            Some(if kani::any() { Bank::Tx } else { Bank::Va })
        } else {
            None
        },
        tx: kani::any(),
        va: kani::any(),
        haptics: kani::any(),
    };
    let cfg = Config {
        hardware: Mask::AUDIO,
        npl: Mask(kani::any::<u16>() & 0xa8),
        rx_root: Root::Transmit,
        va_root: Root::Dedicated,
        capture_bus: Bank::Va,
        reset_links: true,
        frame_sync: true,
        tx_dmic: Divider::Div2,
        va_dmic: Divider::Div16,
        bcl: None,
        timeouts: Timeouts::LINUX,
    };
    let m = d.clocks(cfg);
    assert!(m.valid() && m.contains(Mask::AUDIO));
    assert!(!m.contains(Mask::TX | Mask::VA));
    assert_eq!(m.contains(Mask::WSA2_TX), d.haptics);
    assert_eq!(m.contains(Mask::RX), d.rx == Some(Family::Native));
    assert_eq!(
        m.contains(Mask::TX),
        d.tx || d.rx == Some(Family::Integer) || d.link == Some(Bank::Tx)
    );
    if d.va {
        assert!(m.intersects(Mask::TX | Mask::VA));
    }
}

#[kani::proof]
fn receive_channel_pairs() {
    let n: u8 = kani::any();
    let inputs: u8 = kani::any();
    if let Ok((port, bit)) = dma_input(n) {
        let mask = crate::dma::pair_mask(port, inputs).unwrap();
        assert_eq!(mask & bit != 0, inputs & (1 << n) != 0);
        assert!(mask <= if port < 2 { 3 } else { 1 });
    }
}

#[kani::proof]
fn capture_groups() {
    let mask: u8 = kani::any();
    let width: u8 = kani::any();
    let rate: u32 = kani::any();
    if let Ok(d) = crate::Dma::capture(mask, rate, width) {
        assert_eq!(d.mask(), mask);
        assert_eq!(u32::from(d.channels()), mask.count_ones());
        assert!((1..=8).contains(&d.channels()));
        assert_eq!(d.rate(), rate);
        assert!(matches!(d.width(), 16 | 24));
    }
}
