//! Packed path and address bounds.
use crate::{Config, Filter, Format, Selector, wire::ADDRESS};
fn config(format: Format) -> Config {
    Config {
        selector: Selector {
            base: 3,
            offset: 4,
            point: 6,
            mux: kani::any(),
        },
        id: coresight::TraceId::new(27).unwrap(),
        filter: Filter {
            path: kani::any(),
            ignore_path: kani::any(),
            rdwr: kani::any(),
            format,
        },
    }
}
#[kani::proof]
fn address() {
    let value: u64 = kani::any();
    let ignore: u64 = kani::any();
    let c = config(Format::Address { value, ignore });
    let result = c.image();
    assert_eq!(result.is_ok(), value <= ADDRESS && ignore <= ADDRESS);
    if let Ok(v) = result {
        for (field, want) in [(v.matches, value), (v.masks, ignore)] {
            let n = (u64::from(field[0] & 0x3fff_ffff) << 6) | u64::from(field[1] & 63);
            assert_eq!(n, want);
        }
        assert_eq!((v.matches[1] >> 17) as u8, c.filter.path);
        assert_eq!((v.masks[1] >> 17) as u8, c.filter.ignore_path);
    }
}
#[kani::proof]
fn path() {
    let c = config(Format::Path);
    let v = c.image().unwrap();
    assert_eq!((v.matches[0] >> 8) as u8, c.filter.path);
    assert_eq!((v.masks[0] >> 8) as u8, c.filter.ignore_path);
    assert_eq!(
        v.matches[0] >> 24,
        u32::from(c.filter.rdwr.unwrap_or(false))
    );
    assert_eq!(v.masks[0] & (1 << 24) != 0, c.filter.rdwr.is_none());
    assert_eq!(v.masks[1], u32::MAX);
}
#[kani::proof]
fn selector() {
    let mut c = config(Format::Path);
    c.selector.point = kani::any();
    c.selector.base = kani::any();
    c.selector.offset = kani::any();
    let r = c.image();
    let s = c.selector;
    let n = u32::from(s.base) + u32::from(s.point);
    assert_eq!(
        r.is_ok(),
        s.offset.is_multiple_of(4) && (1..=6).contains(&s.point) && n <= 0xffff
    );
    if let Ok(v) = r {
        assert_eq!(v.control, (n << 16) | 0x101);
    }
}
