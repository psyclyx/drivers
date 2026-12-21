//! Snapshot the entire enabled master set at GO. Invalid mappings
//! generate hardware fault latches before touching the simulated bus.
use crate::{OpeModel, pixels::Codec};
use hw::{BusAddr, DmaBuffer, Reg};
use qcom_ope::{Port, regs as r};
use sim::Ctx;

/// Input to a synthetic processing callback.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    /// Destination master.
    pub port: Port,
    /// Horizontal sample in this stripe.
    pub x: u16,
    /// Vertical line.
    pub y: u16,
    /// Nearest source sample before output packing.
    pub value: u128,
    /// Raw stripe location and pixel pattern.
    pub metadata: u8,
}

#[derive(Clone, Copy)]
pub(crate) struct Mapping {
    base: u64,
    len: u64,
}
impl Mapping {
    pub(crate) fn new(d: &impl DmaBuffer) -> Self {
        Self {
            base: d.bus_addr().0,
            len: d.len() as u64,
        }
    }
    pub(crate) fn physical(range: hw::Segment) -> Self {
        Self {
            base: range.addr.0,
            len: u64::from(range.len),
        }
    }
    fn contains(self, start: u64, bytes: u64) -> bool {
        start
            .checked_sub(self.base)
            .and_then(|a| a.checked_add(bytes))
            .is_some_and(|end| end <= self.len)
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum Failure {
    Input(u32),
    Output(u32),
    Size(u32),
}

#[derive(Clone, Copy)]
struct Buffer {
    addr: u32,
    width: u16,
    height: u16,
    stride: u32,
    start: u32,
    mode: u32,
    meta: u8,
}
impl Buffer {
    fn check(self, codec: Codec, map: Mapping, limit: usize) -> Option<(usize, usize)> {
        let size = usize::from(self.width) * usize::from(self.height);
        if size == 0 || size > limit || self.start > u32::from(u16::MAX) {
            return None;
        }
        let left = codec.bytes(self.start as usize)?;
        let row = codec.bytes(usize::from(self.width))?;
        if (self.stride as usize) < left + row {
            return None;
        }
        let end = u64::from(self.stride) * u64::from(self.height - 1) + (left + row) as u64;
        if end + u64::from(self.addr) > 1 << 32 || !map.contains(u64::from(self.addr), end) {
            return None;
        }
        Some((left, row))
    }
    fn address(self, y: usize, left: usize) -> BusAddr {
        BusAddr(u64::from(self.addr) + u64::from(self.stride) * y as u64 + left as u64)
    }

    fn load(self, cx: &Ctx, map: Mapping, limit: usize) -> Option<Image> {
        let codec = Codec::input(self.mode)?;
        let (_, row) = self.check(codec, map, limit)?;
        let width = usize::from(self.width);
        let height = usize::from(self.height);
        let mut pixels = vec![0; width * height];
        let mut bytes = vec![0; row];
        for (y, samples) in pixels.chunks_exact_mut(width).enumerate() {
            cx.try_read(self.address(y, 0), &mut bytes).ok()?;
            codec.decode(&bytes, samples)?;
        }
        Some(Image {
            width,
            height,
            pixels,
            metadata: self.meta,
        })
    }

    fn store(
        self,
        cx: &mut Ctx,
        map: Mapping,
        m: &OpeModel,
        image: &Image,
        port: Port,
    ) -> Result<(), Failure> {
        let bit = 1u32 << (port as u8);
        let codec = Codec::output(self.mode).ok_or(Failure::Size(bit))?;
        let (left, row) = self
            .check(codec, map, m.cfg.max_samples)
            .ok_or(Failure::Output(bit))?;
        let width = usize::from(self.width);
        let height = usize::from(self.height);
        let mut samples = vec![0; width];
        let mut bytes = vec![0; row];
        for y in 0..height {
            let src_y = y * image.height / height;
            for (x, sample) in samples.iter_mut().enumerate() {
                let src_x = x * image.width / width;
                let value = image.pixels[src_y * image.width + src_x];
                *sample = m.cfg.process.map_or(value, |process| {
                    process(Sample {
                        port,
                        x: x as u16,
                        y: y as u16,
                        value,
                        metadata: image.metadata,
                    })
                });
            }
            codec
                .encode(&samples, &mut bytes)
                .ok_or(Failure::Size(bit))?;
            cx.try_write(self.address(y, left), &bytes)
                .map_err(|_| Failure::Output(bit))?;
        }
        Ok(())
    }
}

struct Image {
    width: usize,
    height: usize,
    pixels: Vec<u128>,
    metadata: u8,
}

pub(crate) struct Transfer {
    security: u32,
    input: [Option<Buffer>; 2],
    output: [Option<Buffer>; 8],
}
impl Transfer {
    pub(crate) fn snapshot(m: &OpeModel) -> Self {
        let input = core::array::from_fn(|i| {
            let v = |reg: Reg<u32>| m.word(reg.at(i, 0xa0));
            let size = v(r::RM_SIZE);
            (v(r::RM_CORE) & 1 != 0).then(|| Buffer {
                addr: v(r::RM_ADDRESS),
                width: (size >> 16) as u16,
                height: size as u16,
                stride: v(r::RM_STRIDE),
                start: 0,
                mode: v(r::RM_UNPACK),
                meta: v(r::RM_META) as u8,
            })
        });
        let output = core::array::from_fn(|i| {
            let v = |reg: Reg<u32>| m.word(reg.at(i, 0x100));
            let size = v(r::WM_SIZE);
            (v(r::WM_CORE) & 1 != 0).then(|| Buffer {
                addr: v(r::WM_ADDRESS),
                width: size as u16,
                height: (size >> 16) as u16,
                stride: v(r::WM_STRIDE),
                start: v(r::WM_X_INIT),
                mode: v(r::WM_PACK),
                meta: 0,
            })
        });
        Self {
            input,
            output,
            security: m.word(r::RD_SECURITY),
        }
    }

    pub(crate) fn run(&self, m: &OpeModel, cx: &mut Ctx) -> Result<(u32, u32), Failure> {
        let [input, output] = m.mapped.ok_or(Failure::Input(1))?;
        if self.security != u32::from(m.secure) {
            return Err(Failure::Input(1));
        }
        let primary = self.input[0]
            .and_then(|b| b.load(cx, input, m.cfg.max_samples))
            .ok_or(Failure::Input(1))?;
        let secondary = if let Some(b) = self.input[1] {
            Some(
                b.load(cx, input, m.cfg.max_samples)
                    .ok_or(Failure::Input(2))?,
            )
        } else {
            None
        };
        let mut mask = 0;
        for port in Port::ALL {
            if let Some(out) = self.output[port as usize] {
                let src = if matches!(port, Port::VideoC | Port::DisplayC) {
                    secondary.as_ref().unwrap_or(&primary)
                } else {
                    &primary
                };
                out.store(cx, output, m, src, port)?;
                mask |= 1u32 << (port as u8);
            }
        }
        if mask == 0 {
            return Err(Failure::Size(0xff));
        }
        Ok((if secondary.is_some() { 3 } else { 1 }, mask))
    }
}
