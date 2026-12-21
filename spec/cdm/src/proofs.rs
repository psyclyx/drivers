//! Field, span and no-partial-write invariants.
use crate::{Command, Error, Interrupt, Span, decode};

#[kani::proof]
fn dma_aperture() {
    let addr = kani::any::<u64>();
    let len = kani::any::<usize>();
    let span = Span::new(addr, len);
    let ok = addr <= u64::from(u32::MAX)
        && addr % 4 == 0
        && len > 0
        && len <= 65536
        && len % 4 == 0
        && addr + len as u64 <= 1 << 32;
    assert_eq!(span.is_ok(), ok);
    if let Ok(span) = span {
        assert_eq!(span.addr() as u64, addr);
        assert_eq!(span.bytes(), len);
        assert_eq!(usize::from(span.field()) + 1, len);
    }
}

#[kani::proof]
fn fifo_byte() {
    let index = kani::any::<u8>();
    let tag = kani::any::<u8>();
    let result = Interrupt::Fifo { index, tag }.words();
    assert_eq!(result.is_ok(), index < 4);
    if let Ok([header, value]) = result {
        assert_eq!(header & 1, 1);
        assert_eq!((header >> 1) & 3, u32::from(index));
        assert_eq!(value >> (index * 8), u32::from(tag));
        assert_eq!(value & !(255 << (index * 8)), 0);
    }
}
#[kani::proof]
#[kani::unwind(17)]
fn two_registers() {
    let offset = kani::any::<u32>();
    let values = kani::any::<[u32; 2]>();
    let c = Command::Continuous {
        offset,
        values: &values,
    };
    let mut dst = [u32::MAX; 4];
    let result = c.encode(&mut dst);
    assert!(
        result.is_ok() == (offset <= 0xff_fff8 && offset % 4 == 0),
        "offset acceptance"
    );
    if result.is_ok() {
        assert!(dst[0] == 0x0300_0002, "op");
        assert!(dst[1] == offset, "offset");
        assert!(dst[2] == values[0], "v0");
        assert!(dst[3] == values[1], "v1");
    } else {
        for d in dst {
            assert!(d == u32::MAX, "no partial");
        }
    }
}
#[kani::proof]
#[kani::unwind(17)]
fn short_output_unchanged() {
    let values = [[0, kani::any()], [4, kani::any()]];
    let mut dst = kani::any::<[u32; 4]>();
    let old = dst;
    assert_eq!(
        Command::Random(&values).encode(&mut dst),
        Err(Error::Capacity)
    );
    assert_eq!(dst, old);
}
#[kani::proof]
#[kani::unwind(5)]
fn short_prefix_decoder() {
    let src = kani::any::<[u32; 3]>();
    let len = kani::any::<usize>();
    kani::assume(len <= 3);
    if let Ok((c, tail)) = decode(&src[..len]) {
        let n = c.words().unwrap();
        assert!(n > 0);
        assert_eq!(n + tail.len(), len);
    }
}
