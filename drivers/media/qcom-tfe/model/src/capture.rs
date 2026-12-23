//! Frame triggers, DMA writes and optional pixel packing. The producer
//! supplies statistics and any sensor-specific PDAF extraction.
use crate::{Buffer, TfeModel};
use csi2::Raw;
use hw::BusAddr;
use qcom_tfe::{Path, Port, regs as r};
use sim::Ctx;

/// One active output's unpadded data after upstream processing.
#[derive(Debug, Clone, Copy)]
pub struct Payload<'a> {
    /// Output port.
    pub port: Port,
    /// Number of equal-size rows. Use one for a statistics payload.
    pub rows: u16,
    /// Concatenated packed bytes.
    pub bytes: &'a [u8],
}

/// Write master bitmaps for a single incoming frame.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Outcome {
    /// Buffers written.
    pub written: u16,
    /// Frames suppressed by the configured pattern.
    pub dropped: u16,
    /// Enabled outputs with no queued address.
    pub starved: u16,
    /// Bad size or missing mapping.
    pub failed: u16,
}

#[derive(Debug, Clone, Copy)]
enum Failure {
    Size,
    Mapping,
}

fn packer(code: u32) -> Option<Raw> {
    match code {
        1 => Some(Raw::Bits8),
        12 => Some(Raw::Bits10),
        13 => Some(Raw::Bits12),
        0x15 | 0x16 => Some(Raw::Bits16),
        _ => None,
    }
}

impl Buffer {
    fn pixels(self, samples: &[u16]) -> Option<Vec<u8>> {
        let width = usize::from(self.width);
        let rows = usize::from(self.height);
        if self.frame || width > 4096 || rows > 4096 || samples.len() != width * rows {
            return None;
        }
        let raw = packer(self.pack)?;
        let row = raw.row_bytes(u32::from(self.width))? as usize;
        let mut bytes = vec![0; row * rows];
        if self.pack == 0x15 || self.pack == 0x16 {
            let shift = if self.pack == 0x15 { 6 } else { 4 };
            for (&v, dst) in samples.iter().zip(bytes.as_chunks_mut::<2>().0) {
                if v > u16::MAX >> shift {
                    return None;
                }
                *dst = (v << shift).to_le_bytes();
            }
        } else {
            for (src, dst) in samples.chunks_exact(width).zip(bytes.chunks_exact_mut(row)) {
                raw.pack(src, dst).ok()?;
            }
        }
        Some(bytes)
    }
    fn transfer(self, cx: &mut Ctx, wm: usize, payload: Payload<'_>) -> Result<(), Failure> {
        let data = payload.bytes;
        if data.is_empty() || data.len() > self.bytes as usize {
            return Err(Failure::Size);
        }
        let base = BusAddr(u64::from(self.addr));
        if self.frame {
            if (2..=6).contains(&wm) && !data.len().is_multiple_of(8) {
                return Err(Failure::Size);
            }
            cx.try_write(base, data).map_err(|_| Failure::Mapping)?;
            return Ok(());
        }
        if self.height == 0
            || self.height != payload.rows
            || !data.len().is_multiple_of(usize::from(self.height))
        {
            return Err(Failure::Size);
        }
        let n = data.len() / usize::from(self.height);
        let left = if self.pack == 10 {
            if n.div_ceil(8) != usize::from(self.width) || self.start != 0 {
                return Err(Failure::Size);
            }
            0
        } else {
            let raw = packer(self.pack).ok_or(Failure::Size)?;
            if raw.row_bytes(u32::from(self.width)) != Some(n as u32) {
                return Err(Failure::Size);
            }
            if self.start == 0 {
                0
            } else {
                raw.row_bytes(self.start).ok_or(Failure::Size)? as usize
            }
        };
        if left
            .checked_add(n)
            .is_none_or(|end| end > self.stride as usize)
            || u64::from(self.stride) * u64::from(self.height) > u64::from(self.bytes)
        {
            return Err(Failure::Size);
        }
        for (i, line) in data.chunks_exact(n).enumerate() {
            cx.try_write(base.offset((i * self.stride as usize + left) as u64), line)
                .map_err(|_| Failure::Mapping)?;
        }
        Ok(())
    }
}

impl TfeModel {
    fn path(&self, wm: usize) -> Path {
        match wm {
            7 => Path::Rdi0,
            8 => Path::Rdi1,
            9 if self.word(r::CORE_CFG_0) & 4 != 0 => Path::Rdi2,
            _ => Path::Camif,
        }
    }
    fn write_plane(
        &self,
        cx: &mut Ctx,
        wm: usize,
        b: Buffer,
        payloads: &[Payload<'_>],
    ) -> Result<(), Failure> {
        let addr = u64::from(b.addr);
        let protected =
            self.secure && (matches!(wm, 0 | 1 | 7 | 8) || wm == 9 && self.path(9) == Path::Rdi2);
        if !self.mapped.iter().any(|&(base, len, grant)| {
            grant == protected
                && addr >= base
                && addr + u64::from(b.bytes) <= base.saturating_add(len as u64)
        }) {
            return Err(Failure::Mapping);
        }
        let payload = payloads
            .iter()
            .find(|p| p.port.wm() == wm && p.port.path() == self.path(wm))
            .ok_or(Failure::Size)?;
        b.transfer(cx, wm, *payload)
    }
    fn add(&mut self, r: hw::Reg<u32>, n: u32) {
        self.set(r, self.word(r).wrapping_add(n));
    }

    /// Trigger the pixel path from right-aligned u16 samples. The
    /// programmed full and raw-dump packers produce packed or MSB-aligned
    /// rows. Supply statistics and PDAF outputs separately in `extra`.
    #[must_use]
    pub fn pixels(&mut self, cx: &mut Ctx, samples: &[u16], extra: &[Payload<'_>]) -> Outcome {
        let (outcome, groups) = self.write_pixels(cx, samples, extra);
        self.signal(groups);
        outcome
    }
    pub(super) fn write_pixels(
        &mut self,
        cx: &mut Ctx,
        samples: &[u16],
        extra: &[Payload<'_>],
    ) -> (Outcome, u32) {
        let mut payloads = extra.to_vec();
        let buffers = [Port::Full, Port::RawDump].map(|port| {
            let b = *self.queues[port.wm()].front()?;
            Some((port, b.height, b.pixels(samples)?))
        });
        for (port, rows, bytes) in buffers.iter().flatten() {
            payloads.push(Payload {
                port: *port,
                rows: *rows,
                bytes,
            });
        }
        self.write_frame(cx, Path::Camif, &payloads)
    }

    /// Deliver one source frame and signal frame events. Each active
    /// write master consumes at most one address. A missing, undersized
    /// or overlong payload raises a bus size violation.
    #[must_use]
    pub fn capture(&mut self, cx: &mut Ctx, path: Path, payloads: &[Payload<'_>]) -> Outcome {
        let (outcome, groups) = self.write_frame(cx, path, payloads);
        self.signal(groups);
        outcome
    }
    pub(super) fn signal(&mut self, groups: u32) {
        if groups != 0 {
            self.raise_bus(groups << 8);
        }
    }
    pub(super) fn write_frame(
        &mut self,
        cx: &mut Ctx,
        path: Path,
        payloads: &[Payload<'_>],
    ) -> (Outcome, u32) {
        let mut result = Outcome::default();
        if !self.presence.is_present()
            || self.reset.is_some()
            || self.word(r::INPUT_MODULE_CFG.at(path as usize, 0x200)) & 1 == 0
        {
            return (result, 0);
        }
        let mut groups = 0u32;
        let mut waiting = 0u32;
        let mut size = 0;
        let mut fault = 0;
        for (wm, group) in [0, 1, 2, 2, 3, 3, 4, 5, 6, 7].into_iter().enumerate() {
            if self.path(wm) != path || self.word(r::WM_CFG.at(wm, 0x100)) & 1 == 0 {
                continue;
            }
            let phase = self.phase[wm];
            let period = self.word(r::WM_FRAMEDROP_PERIOD.at(wm, 0x100)) as u8 & 31;
            self.phase[wm] = if phase >= period { 0 } else { phase + 1 };
            if self.word(r::WM_FRAMEDROP_PATTERN.at(wm, 0x100)) & (1 << phase) == 0 {
                result.dropped |= 1 << wm;
                continue;
            }
            let Some(buffer) = self.queues[wm].pop_front() else {
                result.starved |= 1 << wm;
                waiting |= 1 << group;
                continue;
            };
            match self.write_plane(cx, wm, buffer, payloads) {
                Ok(()) => {
                    result.written |= 1 << wm;
                    let addr = self.substitute.take().unwrap_or(buffer.addr);
                    // The lower bits read as zeros.
                    self.set(r::WM_ADDR_STATUS_0.at(wm, 0x100), addr & !0xfff);
                    if self.word(r::WM_IRQ_SUBSAMPLE_PATTERN.at(wm, 0x100)) & (1 << phase) != 0 {
                        groups |= 1 << group;
                    }
                    if wm == 0 {
                        self.add(r::PERF_LINE_COUNT, u32::from(buffer.height));
                        self.add(
                            r::PERF_PIXEL_COUNT,
                            u32::from(buffer.width) * u32::from(buffer.height),
                        );
                    }
                }
                Err(Failure::Size) => {
                    waiting |= 1 << group;
                    size |= 1 << wm;
                    result.failed |= 1 << wm;
                }
                Err(Failure::Mapping) => {
                    waiting |= 1 << group;
                    fault |= 1 << wm;
                    result.failed |= 1 << wm;
                }
            }
        }
        if size != 0 {
            self.raise(r::IMAGE_SIZE_VIOLATION_STATUS, size);
            self.raise_bus(1 << 31);
        }
        if fault != 0 {
            self.raise(r::CCIF_VIOLATION_STATUS, fault);
            self.raise_bus(1 << 30);
        }
        self.raise(r::TOP_IRQ_STATUS.at(1, 4), 7 << (4 * path as u8));
        self.add(r::DIAG_SENSOR_FRAME_CNT_STATUS, 1);
        (result, groups & !waiting)
    }
}
