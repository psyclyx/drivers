//! Separable 8×8 DCT and nearest-integer quantization. This model uses
//! the ideal T.81 transform rounded to Q14, independent of silicon rounding.
use jpeg::{Block, ZIGZAG};

// 2^14 * C(u) * cos((2x + 1) u π / 16) / 2, C(0) = 1 / √2.
#[rustfmt::skip]
const DCT:[[i64;8];8]=[
    [5793,5793,5793,5793,5793,5793,5793,5793],
    [8035,6811,4551,1598,-1598,-4551,-6811,-8035],
    [7568,3135,-3135,-7568,-7568,-3135,3135,7568],
    [6811,-1598,-8035,-4551,4551,8035,1598,-6811],
    [5793,-5793,-5793,5793,5793,-5793,-5793,5793],
    [4551,-8035,1598,6811,-6811,-1598,8035,-4551],
    [3135,-7568,7568,-3135,-3135,7568,-7568,3135],
    [1598,-4551,6811,-8035,8035,-6811,4551,-1598],
];

fn rounded(n: i64, d: i64) -> i64 {
    if n < 0 {
        -((-n + d / 2) / d)
    } else {
        (n + d / 2) / d
    }
}

fn transform(block: &[i64; 64], inverse: bool) -> [i64; 64] {
    let weight = |u: usize, x: usize| if inverse { DCT[x][u] } else { DCT[u][x] };
    let mut tmp = [0i64; 64];
    let mut result = [0i64; 64];
    for row in 0..8 {
        for u in 0..8 {
            tmp[8 * row + u] = (0..8).map(|x| weight(u, x) * block[8 * row + x]).sum();
        }
    }
    for v in 0..8 {
        for col in 0..8 {
            result[v * 8 + col] = (0..8).map(|y| weight(v, y) * tmp[y * 8 + col]).sum();
        }
    }
    result
}

pub(crate) struct Raster {
    pub(crate) width: usize,
    pub(crate) height: usize,
    data: Vec<[u8; 3]>,
}

impl Raster {
    pub(crate) fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            data: vec![[128; 3]; width * height],
        }
    }
    pub(crate) fn put(&mut self, x: usize, y: usize, s: [u8; 3]) {
        self.data[y * self.width + x] = s;
    }
    pub(crate) fn sample(&self, x: usize, y: usize) -> [u8; 3] {
        self.data[y.min(self.height - 1) * self.width + x.min(self.width - 1)]
    }

    pub(crate) fn average(&self, x: usize, y: usize, sx: usize, sy: usize, c: usize) -> u8 {
        let mut sum = 0usize;
        for v in 0..sy {
            for u in 0..sx {
                sum += usize::from(self.sample(x + u, y + v)[c]);
            }
        }
        ((sum + sx * sy / 2) / (sx * sy)) as u8
    }

    pub(crate) fn forward(&self, loc: Block, q: &[u8; 64], out: &mut [i16; 64]) {
        let (sx, sy) = (usize::from(loc.sx), usize::from(loc.sy));
        let values = core::array::from_fn(|i| {
            let x = usize::from(loc.x) + (i % 8) * sx;
            let y = usize::from(loc.y) + (i / 8) * sy;
            i64::from(self.average(x, y, sx, sy, usize::from(loc.component))) - 128
        });
        let spectrum = transform(&values, false);
        for (i, &k) in ZIGZAG.iter().enumerate() {
            out[i] = rounded(spectrum[k], i64::from(q[i]) << 28) as i16;
        }
    }

    pub(crate) fn inverse(&mut self, loc: Block, q: &[u8; 64], coeff: &[i16; 64]) {
        let mut spectrum = [0i64; 64];
        for (i, &k) in ZIGZAG.iter().enumerate() {
            spectrum[k] = i64::from(coeff[i]) * i64::from(q[i]);
        }
        let values = transform(&spectrum, true);
        let (sx, sy) = (usize::from(loc.sx), usize::from(loc.sy));
        for (i, &value) in values.iter().enumerate() {
            let x = usize::from(loc.x) + (i % 8) * sx;
            let y = usize::from(loc.y) + (i / 8) * sy;
            let pixel = (128 + rounded(value, 1 << 28))
                .clamp(0, 255)
                .cast_unsigned() as u8;
            for row in y..(y + sy).min(self.height) {
                for col in x..(x + sx).min(self.width) {
                    self.data[row * self.width + col][usize::from(loc.component)] = pixel;
                }
            }
        }
    }
}
