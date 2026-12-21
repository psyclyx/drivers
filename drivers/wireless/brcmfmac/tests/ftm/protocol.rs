//! Firmware notification validation and time units.
use super::CONFIG;
use brcmfmac::wire::wl::{
    event::{Event, Kind},
    ftm::{Config, Interval, Notice},
};
use proptest::prelude::*;

fn event(data: &[u8]) -> Event<'_> {
    Event {
        flags: 0,
        kind: Kind::PROXD,
        status: 0,
        reason: 0,
        auth: 0,
        peer: CONFIG.peer,
        name: b"wlan0",
        interface: 0,
        bss: 0,
        data,
    }
}
fn put(data: &mut [u8], i: usize, v: usize) {
    data[i..i + 2].copy_from_slice(&(v as u16).to_le_bytes());
}

fn burst(v: usize) -> Vec<u8> {
    let (tag, body, base, sample, size) = match v {
        1 => (515, 84, 0, 24, 44),
        2 => (520, 96, 4, 44, 52),
        _ => (521, 100, 4, 44, 56),
    };
    let at = 16 + base;
    let mut d = vec![0; 16 + body];
    put(&mut d, 0, 0x400);
    put(&mut d, 2, 16 + body);
    put(&mut d, 4, 5);
    put(&mut d, 6, 4);
    put(&mut d, 8, CONFIG.id() as usize);
    put(&mut d, 12, tag);
    put(&mut d, 14, body);
    put(&mut d, at, CONFIG.id() as usize);
    d[at + 8..at + 14].copy_from_slice(&CONFIG.peer.0);
    if v != 1 {
        put(&mut d, 16, v);
        put(&mut d, 18, 44);
        put(&mut d, 16 + sample, v);
        put(&mut d, 18 + sample, size);
    }
    put(&mut d, at + sample + 8, 5);
    d[16 + if v == 1 { 74 } else { 34 }] = 1;
    d
}
#[test]
fn records_are_complete_and_unambiguous() {
    for v in 1..=3 {
        let bytes = burst(v);
        assert!(
            Notice::parse(event(&bytes))
                .unwrap()
                .unwrap()
                .burst
                .is_some()
        );
        for n in 0..bytes.len() {
            let mut prefix = bytes[..n].to_vec();
            if n >= 12 {
                put(&mut prefix, 2, n);
            }
            if n >= 16 {
                put(&mut prefix, 14, n - 16);
            }
            assert!(Notice::parse(event(&prefix)).is_err(), "{v} {n}");
        }
        let mut two = bytes.clone();
        two.extend_from_slice(&bytes[12..]);
        let len = two.len();
        put(&mut two, 2, len);
        assert!(Notice::parse(event(&two)).is_err());
        for i in [
            8,
            10,
            16 + if v == 1 { 0 } else { 4 },
            16 + if v == 1 { 78 } else { 38 },
        ] {
            let mut corrupt = bytes.clone();
            corrupt[i] ^= 1;
            assert!(Notice::parse(event(&corrupt)).is_err());
        }
    }
}

proptest! {
    #[test]
    fn exact_units(n: u32, unit in 0u16..=8, slot: u8) {
        let value = Interval::decode(n,unit).map(Interval::picoseconds);
        let scale = if unit == 0 {Some(1024 * 1_000_000u128)}
            else if unit <= 5 {Some(1000u128.pow(5-u32::from(unit)))}
            else {None};
        prop_assert_eq!(value, scale.map(|v| v*u128::from(n)));
        let id = Config {slot,..CONFIG}.id();
        prop_assert_eq!(id & 0xff00,0x7c00);
        prop_assert_eq!(id as u8,slot);
    }

    #[test]
    fn arbitrary_option_lists(bytes in proptest::collection::vec(any::<u8>(),0..512), end:bool) {
        let mut data=vec![0;12];
        put(&mut data,0,0x400);
        put(&mut data,2,bytes.len()+12);
        put(&mut data,4,if end {6} else {5});
        put(&mut data,6,4);
        put(&mut data,8,usize::from(CONFIG.id()));
        data.extend_from_slice(&bytes);
        if let Ok(Some(note))=Notice::parse(event(&data)){
            prop_assert!(end || note.burst.is_some());
            if let Some(b)=note.burst {
                prop_assert_eq!(b.report.id,CONFIG.id());
                prop_assert_eq!(b.report.peer,CONFIG.peer);
                prop_assert!(b.samples().count() <= bytes.len()/44);
            }
        }
    }
}
