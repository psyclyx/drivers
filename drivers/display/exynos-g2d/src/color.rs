//! Matrix and polyphase coefficients.
//! CSC fields follow AOSP libacryl's YCbCr matrices. Signed values are
//! in units of 1/512. Scaling uses Samsung CAL taps in tap-major order.
use crate::{Format, Scale};
use exynos_color::{HORIZONTAL, VERTICAL, tap};
use scanout::{Matrix, Range};

/// YCbCr to RGB. Unity (full range) or the expanded limited-range
/// luma scale is the first column of all three rows.
const fn inverse(matrix: Matrix, full: bool) -> [i16; 9] {
    let y = if full { 512 } else { 596 };
    let (red, cb, cr, blue) = match (matrix, full) {
        (Matrix::Bt601, false) => (817, -201, -416, 1033),
        (Matrix::Bt601, true) => (702, -172, -357, 887),
        (Matrix::Bt709, false) => (918, -109, -273, 1082),
        (Matrix::Bt709, true) => (788, -94, -234, 929),
        (Matrix::Bt2020, false) => (859, -96, -333, 1097),
        (Matrix::Bt2020, true) => (738, -82, -286, 942),
        (Matrix::DciP3, false) => (942, -106, -274, 1110),
        (Matrix::DciP3, true) => (809, -91, -235, 953),
    };
    [y, 0, red, y, cb, cr, y, blue, 0]
}

const fn forward(matrix: Matrix, full: bool) -> [i16; 9] {
    let (luma, cb, cr, u) = match (matrix, full) {
        (Matrix::Bt601, false) => ([131, 258, 50], [-76, -149], [-188, -37], 225),
        (Matrix::Bt601, true) => ([153, 301, 58], [-88, -173], [-219, -43], 262),
        (Matrix::Bt709, false) => ([93, 314, 32], [-52, -173], [-204, -21], 225),
        (Matrix::Bt709, true) => ([109, 366, 37], [-60, -202], [-238, -24], 262),
        (Matrix::Bt2020, false) => ([116, 298, 26], [-63, -166], [-207, -18], 225),
        (Matrix::Bt2020, true) => ([135, 347, 30], [-73, -189], [-241, -21], 262),
        (Matrix::DciP3, _) => ([107, 369, 35], [-58, -198], [-234, -22], 256),
    };
    [luma[0], luma[1], luma[2], cb[0], cb[1], u, u, cr[0], cr[1]]
}

pub(crate) fn csc(format: Format, bank: Option<u32>, emit: &mut impl FnMut(u32, u32)) {
    if !format.pixel.yuv() {
        return;
    }
    let full = format.range == Range::Full;
    let (base, matrix) = match bank {
        Some(n) => (0x2000 + 0x24 * n, inverse(format.matrix, full)),
        None => (0x2100, forward(format.matrix, full)),
    };
    for (i, v) in matrix.into_iter().enumerate() {
        emit(base + 4 * i as u32, u32::from(v.cast_unsigned()));
    }
}

pub(crate) fn filters(scale: Scale, bank: u32, emit: &mut impl FnMut(u32, u32)) {
    for (i, [h, v]) in [scale.luma, scale.chroma].into_iter().enumerate() {
        let base = 0x6000 + bank * 0x400 + (i as u32) * 0x200;
        // The SFR clear installs the interpolation kernel at bank zero.
        if v != 0 {
            coefficients(base, &VERTICAL[v as usize], emit);
        }
        if h != 0 {
            coefficients(base + 0x90, &HORIZONTAL[h as usize], emit);
        }
    }
}
fn coefficients(base: u32, rows: &[[i16; 9]], emit: &mut impl FnMut(u32, u32)) {
    for (i, &value) in rows.iter().flatten().enumerate() {
        emit(base + (i as u32) * 4, tap(value));
    }
}
