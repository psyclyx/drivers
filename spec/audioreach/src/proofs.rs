//! Bounds, size and codec proofs.
use crate::{
    Command, Error,
    apm::{Handle, Manage, Map, Operation, Region, Watermarks, translation},
    data::{Buffer, Flags, Notice, Read, Write},
    media::{Channels, Pcm},
    param::{Parameter, Setting},
    prm::{Clock, Resource, Vote},
};
fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
#[kani::proof]
fn region_contains_is_a_subrange() {
    let r = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    kani::assume(r.check().is_ok());
    let (a, n): (u64, u32) = (kani::any(), kani::any());
    let end = u128::from(a) + u128::from(n);
    let inside = n != 0 && a >= r.address && end <= u128::from(r.address) + u128::from(r.bytes);
    assert_eq!(r.contains(a, n), inside);
}
#[kani::proof]
#[kani::unwind(8)]
fn write_command_fields() {
    let map = Handle::new(kani::any());
    kani::assume(map.is_ok());
    let c = Write {
        instance: kani::any(),
        buffer: Buffer {
            address: kani::any(),
            map: map.unwrap(),
            bytes: kani::any(),
        },
        timestamp: kani::any(),
        flags: Flags(kani::any()),
    };
    let mut out = [0; 44];
    match c.encode(&mut out) {
        Ok(e) => {
            assert!(e.len == 44 && e.destination == c.instance && c.instance != 0);
            let address = u64::from(word(&out, 0)) | u64::from(word(&out, 4)) << 32;
            assert!(address == c.buffer.address && word(&out, 12) == c.buffer.bytes);
            assert!(address.checked_add(u64::from(c.buffer.bytes) - 1).is_some());
        }
        Err(e) => assert!(e == Error::Range || e == Error::Identifier),
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn short_output_is_an_error() {
    let n: usize = kani::any();
    kani::assume(n < 32);
    let c = Read {
        instance: 0x6001,
        buffer: Buffer {
            address: 0x1000,
            map: Handle::new(1).unwrap(),
            bytes: 64,
        },
    };
    let mut out = [0; 32];
    assert_eq!(c.encode(&mut out[..n]), Err(Error::Space));
    assert!(c.encode(&mut out).is_ok());
}
#[kani::proof]
#[kani::unwind(10)]
fn vote_sizes() {
    let enable = kani::any();
    let clock = Clock::new(kani::any(), kani::any());
    let mut out = [0; 56];
    if let Ok(e) = (Vote {
        resource: Resource::Clock(clock),
        enable,
    })
    .encode(&mut out)
    {
        assert_eq!(e.len, if enable { 52 } else { 40 });
        assert_eq!(word(&out, 12) as usize, e.len - 16);
        assert_eq!(word(&out, 24) as usize, e.len - 32);
        assert_eq!(word(&out, 36), clock.id);
    } else {
        assert!(clock.id == 0 || clock.rate == 0);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn notices_never_read_past_the_end() {
    let b: [u8; 64] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 64);
    let _ = Notice::parse(kani::any(), &b[..n]);
    let _ = translation(kani::any(), &b[..n]);
}
#[kani::proof]
#[kani::unwind(10)]
fn pcm_frame_is_exact() {
    let count: u8 = kani::any();
    let bits: u16 = kani::any();
    if let Ok(channels) = Channels::standard(count) {
        let pcm = Pcm {
            rate: 48000,
            bits,
            channels,
        };
        if pcm.check().is_ok() {
            assert_eq!(pcm.frame() * 8, u32::from(count) * u32::from(bits));
        }
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn a_setting_starts_and_ends_aligned() {
    let mut out = [0; 80];
    let settings = [
        Setting::new(1, Parameter::Enable(kani::any())),
        Setting::new(2, Parameter::Volume(kani::any())),
    ];
    let e = crate::apm::Configure {
        destination: 1,
        settings: &settings,
    }
    .encode(&mut out)
    .unwrap();
    assert_eq!(e.len, 16 + 24 + 20);
    assert_eq!(word(&out, 40), 2);
}
#[kani::proof]
#[kani::unwind(8)]
fn watermark_levels_do_not_wrap() {
    let levels: u32 = kani::any();
    kani::assume(levels <= 3);
    let step: u32 = kani::any();
    let mut out = [0; 64];
    if let Ok(e) = (Watermarks {
        instance: 1,
        step,
        levels,
    })
    .encode(&mut out)
    {
        assert_eq!(word(&out, e.len - 4) / step, levels);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn lifecycle_and_map_sizes() {
    let mut out = [0; 64];
    let ids: [u32; 2] = kani::any();
    if let Ok(e) = (Manage {
        operation: Operation::Start,
        sub_graphs: &ids,
    })
    .encode(&mut out)
    {
        assert!(e.len == 48 && ids[0] != 0 && ids[1] != 0);
    }
    let r = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let m = Map {
        property: 0,
        regions: &[r],
    };
    if let Ok(e) = m.encode(&mut out) {
        assert!(e.len == 20 && r.bytes % 4096 == 0 && r.address % 4096 == 0);
    }
}
