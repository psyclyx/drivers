//! Reference scaler and color conversion of the video pipes, independent
//! of the driver's arithmetic. The offsets follow those of DMA0, twelve
//! pipes above VIG0.
use hw::{BusAddr, Reg};
use qcom_sde13::regs::{
    SSPP_OUT_SIZE, SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE, SSPP_SRC_SIZE, SSPP_SRC_UNPACK_PATTERN,
    SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, SSPP_SRC_YSTRIDE1, SSPP_SRC0_ADDR, SSPP_SRC1_ADDR,
    SSPP_SRC2_ADDR,
};
use sim::Ctx;

const CSC: Reg<u32> = Reg::new(0x9_9800);
pub(crate) const QSEED3_OP_MODE: Reg<u32> = Reg::new(0x9_a004);
const STEP: Reg<u32> = Reg::new(0x9_a010);
const LUMA: Reg<u32> = Reg::new(0x9_a040);
const CHROMA: Reg<u32> = Reg::new(0x9_a044);
const OUTPUT: Reg<u32> = Reg::new(0x9_a048);
const START: Reg<u32> = Reg::new(0x9_a090);
const ONE: u64 = 1 << 21;

/// Bilinear value at an output position, with the last sample repeated.
fn scale(
    (col, row): (u32, u32),
    start: [u32; 2],
    step: [u32; 2],
    size: u32,
    texel: impl Fn(u32, u32) -> u32,
) -> u32 {
    let axis = |i: usize, n: u32, len: u32| {
        let at = u64::from(start[i]) + u64::from(step[i]) * u64::from(n);
        let first = ((at / ONE) as u32).min(len - 1);
        (first, (first + 1).min(len - 1), at % ONE)
    };
    let (x0, x1, fx) = axis(0, col, size & 0xffff);
    let (y0, y1, fy) = axis(1, row, size >> 16);
    let mix = |a: u32, b: u32, f: u64| ((u64::from(a) * (ONE - f) + u64::from(b) * f) / ONE) as u32;
    let line = |y| mix(texel(x0, y), texel(x1, y), fx);
    mix(line(y0), line(y1), fy)
}

/// One output pixel of a running scaler, as G, B, R and A.
pub(crate) fn sample(cx: &Ctx, get: &impl Fn(Reg<u32>) -> u32, at: (u32, u32)) -> Option<[u32; 4]> {
    let (format, mode, op) = (
        get(SSPP_SRC_FORMAT),
        get(SSPP_SRC_OP_MODE),
        get(QSEED3_OP_MODE),
    );
    let (crop, origin) = (get(SSPP_SRC_SIZE), get(SSPP_SRC_XY));
    let yuv = format >> 15 & 1 != 0;
    // Bilinear filters, sizes that agree with the fetch, and linear memory.
    if op >> 16 & 3 != 3
        || get(LUMA) != crop
        || get(OUTPUT) != get(SSPP_OUT_SIZE)
        || crop.trailing_zeros() >= 16
        || crop >> 16 == 0
        || format >> 30 != 0
        || (op >> 14 & 1 != 0) != (format >> 14 & 1 == 0)
    {
        return None;
    }
    let reg = |r: Reg<u32>, i: usize| get(r.at(i, 4));
    let pair = |r: Reg<u32>, i: usize| [reg(r, i), reg(r, i + 1)];
    // Reflections reverse the fetch.
    let place = |x: u32, y: u32, size: u32, origin: u32| {
        let (w, h) = (size & 0xffff, size >> 16);
        let x = if mode >> 13 & 1 != 0 { w - 1 - x } else { x };
        let y = if mode >> 14 & 1 != 0 { h - 1 - y } else { y };
        (x + (origin & 0xffff), y + (origin >> 16))
    };
    let pitches = [get(SSPP_SRC_YSTRIDE0), get(SSPP_SRC_YSTRIDE1)];
    let byte = |plane: usize, x: u32, y: u32| {
        let base = [SSPP_SRC0_ADDR, SSPP_SRC1_ADDR, SSPP_SRC2_ADDR][plane];
        let pitch = pitches[plane % 2] >> (plane / 2 * 16) & 0xffff;
        let mut b = [0];
        let at = u64::from(get(base)) + u64::from(y) * u64::from(pitch) + u64::from(x);
        cx.read(BusAddr(at), &mut b);
        u32::from(b[0])
    };
    let unpack = get(SSPP_SRC_UNPACK_PATTERN).to_le_bytes().map(u32::from);
    let deep = format >> 14 & 1 != 0;
    if !yuv {
        if format & 0xff != 0xff || format >> 9 & 7 != 3 {
            return None;
        }
        let part = |k: u32| {
            let part = unpack.iter().position(|&c| c == k).unwrap_or(0) as u32;
            scale(at, pair(START, 0), pair(STEP, 0), crop, |x, y| {
                let (x, y) = place(x, y, crop, origin);
                let word = (0..4).fold(0, |v, n| v | byte(0, x * 4 + n, y) << (8 * n));
                match (deep, part) {
                    (true, 3) => (word >> 30) * 0x155,
                    (true, _) => word >> (10 * part) & 0x3ff,
                    (false, _) => {
                        let v = word >> (8 * part) & 0xff;
                        v << 2 | v >> 6
                    }
                }
            })
        };
        let opaque = format >> 8 & 1 == 0;
        // Alpha needs its own filter.
        if !opaque && op >> 10 & 1 == 0 {
            return None;
        }
        return Some([
            part(0),
            part(1),
            part(2),
            if opaque { 0x3ff } else { part(3) },
        ]);
    }
    if op >> 12 & 1 == 0 || op >> 24 & 3 != 3 || get(CSC) != 3 {
        return None;
    }
    let (dx, dy) = match format >> 23 & 3 {
        0 => (1, 1),
        1 => (2, 1),
        2 => (1, 2),
        _ => (2, 2),
    };
    let small = ((crop & 0xffff) / dx) | (((crop >> 16) / dy) << 16);
    if get(CHROMA) != small {
        return None;
    }
    // Left-aligned words or bytes.
    let (tight, loose) = (format >> 17 & 1 != 0, format >> 18 & 1 != 0);
    let wide = deep && loose && !tight;
    if deep != wide {
        return None;
    }
    let value = |plane: usize, i: u32, y: u32| {
        if wide {
            (byte(plane, 2 * i, y) | byte(plane, 2 * i + 1, y) << 8) >> 6
        } else {
            byte(plane, i, y) << 2
        }
    };
    let planes = format >> 19 & 3;
    let luma = |x: u32, y: u32| {
        let (x, y) = place(x, y, crop, origin);
        if planes == 0 {
            let own = unpack.iter().enumerate().filter(|(_, c)| **c == 0);
            let i = own.map(|v| v.0 as u32).nth((x % 2) as usize).unwrap_or(0);
            value(0, x / 2 * 4 + i, y)
        } else {
            value(0, x, y)
        }
    };
    let start = ((origin & 0xffff) / dx) | (((origin >> 16) / dy) << 16);
    let chroma = |k: u32, x: u32, y: u32| {
        let (x, y) = place(x, y, small, start);
        let i = unpack.iter().position(|&c| c == k).unwrap_or(0);
        match planes {
            0 => value(0, x * 4 + i as u32, y),
            // The first element is in the last plane.
            1 => value(2 - i, x, y),
            _ => value(1, x * 2 + i as u32, y),
        }
    };
    let first = scale(at, pair(START, 0), pair(STEP, 0), crop, luma);
    let [blue, red] = [1, 2].map(|k| {
        scale(at, pair(START, 2), pair(STEP, 2), small, |x, y| {
            chroma(k, x, y)
        })
    });
    // Clamp, offset, matrix with nine fraction bits, offset, clamp.
    let csc = |i: usize| get(CSC.at(1 + i, 4));
    let limit = |v: i64, r: u32| v.clamp(i64::from(r >> 16), i64::from(r & 0xffff));
    let signed = |v: u32| i64::from((v as u16).cast_signed());
    let mut input = [0; 3];
    for (i, v) in [first, blue, red].into_iter().enumerate() {
        input[i] = limit(i64::from(v), csc(5 + i)) + signed(csc(11 + i));
    }
    let factor = |n: usize| {
        let v = i64::from(csc(n / 2) >> (n % 2 * 16) & 0x1fff);
        if v & 0x1000 == 0 { v } else { v - 0x2000 }
    };
    let row = |r: usize| {
        let sum: i64 = (0..3).map(|c| factor(r * 3 + c) * input[c]).sum();
        let v = limit((sum >> 9) + signed(csc(14 + r)), csc(8 + r));
        u32::try_from(v).unwrap_or(0)
    };
    Some([row(1), row(2), row(0), 0x3ff])
}
