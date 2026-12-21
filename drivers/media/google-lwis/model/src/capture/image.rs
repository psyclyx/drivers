//! Native logical channel image writer. Queue wire payloads by
//! receiver link. DMA format, geometry and address come from MMIO.
use super::{Core, Edge, Fault, Payload};
use csi2::Raw;
use google_lwis::zuma::capture::regs as r;
use hw::{BusAddr, Reg};
use sim::Ctx;

const N: usize = 7;
const LINKS: usize = 12;

#[derive(Default)]
pub(super) struct Writers {
    enabled: u32,
    links: [Option<Payload>; LINKS],
}
impl Core {
    /// Present the next primary image on this receiver link, without
    /// CSI headers or filler. Replace any unconsumed image on that link.
    pub fn image<'a>(&mut self, link: u8, rows: impl IntoIterator<Item = &'a [u8]>) {
        self.writers.links[usize::from(link)] = Some(Payload::rows(rows));
    }

    fn field(&self, channel: usize, reg: Reg<u32>) -> u32 {
        self.word(reg.offset + channel * 0x400)
    }

    /// All native writer gates released. An asserted logical channel
    /// or armed destination prevents a successful unmap.
    #[must_use]
    pub fn images_stopped(&self) -> bool {
        self.writers.enabled == 0
            && (0..N).all(|i| {
                self.field(i, r::LOCH_WDMA_CTX_EN) == 0
                    && self.field(i, r::LOCH_WDMA_CFG_EN) == 0
                    && self.field(i, r::LOCH_WDMA_EN) == 0
            })
    }

    fn link(&self, i: usize) -> usize {
        (self.field(i, r::LOCH_CTL) >> 24) as usize
    }

    pub(super) fn images_pending(&self) -> bool {
        self.stall != Some(Fault::Stall)
            && (0..N).any(|i| {
                let mask = self.armed & self.writers.enabled;
                mask & (1 << i) != 0
                    && self
                        .writers
                        .links
                        .get(self.link(i))
                        .is_some_and(Option::is_some)
            })
    }

    pub(super) fn image_write(&mut self, off: usize, value: u32) {
        if off == r::CORE_LOCH_EN_SET.offset {
            self.writers.enabled |= value;
            return;
        }
        if off == r::CORE_LOCH_EN_CLR.offset {
            self.writers.enabled &= !value;
            return;
        }
        let Some(i) = (0..N).find(|i| off == r::LOCH_WDMA_CFG_EN.offset + i * 0x400) else {
            return;
        };
        if value == 0 {
            self.armed &= !(1 << i);
            return;
        }
        if value != 1
            || self.writers.enabled & (1 << i) == 0
            || self.word(r::FE_HW_MODE_CFG0.offset) != 15
            || self.word(r::FE_HW_MODE_CFG2.offset) != 1
            || self.field(i, r::LOCH_WDMA_CTX_EN) != 1
            || self.field(i, r::LOCH_WDMA_EN) != 1
            || self.field(i, r::LOCH_WDMA_CROP_EN) != 0
            || self.field(i, r::LOCH_BATCH_CTL) != 0
            || self.field(i, r::LOCH_CTL) & 0x00ff_ffff != 0x200
            || self.link(i) >= LINKS
            || [
                r::LOCH_BATCH_MSK_SOF,
                r::LOCH_BATCH_MSK_EOF,
                r::LOCH_BATCH_MSK_DMA,
                r::LOCH_BATCH_MSK_FRAME,
            ]
            .into_iter()
            .any(|reg| self.field(i, reg) != 1)
        {
            self.raise(i, Edge::Error(1 << 11));
        } else {
            self.armed |= 1 << i;
            self.raise(i, Edge::Process(8 & self.field(i, r::LOCH_PROC_IER) as u8));
        }
    }

    pub(super) fn receive_images(&mut self, cx: &mut Ctx) {
        let mut consumed = 0u16;
        for i in 0..N {
            if self.armed & self.writers.enabled & (1 << i) == 0 {
                continue;
            }
            let link = self.link(i);
            let Some(Some(p)) = self.writers.links.get(link) else {
                continue;
            };
            consumed |= 1 << link;
            let result = self.transfer_image(cx, i, p);
            let enabled = self.field(i, r::LOCH_PROC_IER) as u8;
            self.raise(
                i,
                result.map_or_else(Edge::Error, |()| Edge::Process(0x13 & enabled)),
            );
            self.armed &= !(1 << i);
        }
        for (i, slot) in self.writers.links.iter_mut().enumerate() {
            if consumed & (1 << i) != 0 {
                *slot = None;
            }
        }
    }

    fn transfer_image(&self, cx: &mut Ctx, i: usize, p: &Payload) -> Result<(), u16> {
        const SIZE: u16 = 1 << 2;
        const DMA: u16 = 1 << 5;
        const CONFIG: u16 = 1 << 12;
        let geometry = self.field(i, r::LOCH_ISP_RESOL);
        let width = geometry as u16;
        let height = (geometry >> 16) as usize;
        let packed = usize::from(Raw::Bits10.word_count(width.into()).ok_or(SIZE)?);
        if height == 0 || p.width != packed || p.data.len() != packed * height {
            return Err(SIZE);
        }
        let count = match self.field(i, r::LOCH_WDMA_MEM_FORMAT) {
            2 => usize::from(width) * 2,
            4 => packed,
            _ => return Err(CONFIG),
        };
        let addr = u64::from(self.field(i, r::LOCH_WDMA_BASE_LSB))
            | u64::from(self.field(i, r::LOCH_WDMA_BASE_MSB)) << 32;
        let pitch = self.field(i, r::LOCH_WDMA_STRIDE) as usize;
        let bytes = pitch.checked_mul(height).ok_or(DMA)?;
        if pitch < count
            || !pitch.is_multiple_of(32)
            || !addr.is_multiple_of(32)
            || !self.mapped.contains(addr, bytes as u64)
        {
            return Err(DMA);
        }
        let mut samples = vec![0u16; usize::from(width)];
        let mut expanded = vec![0u8; count];
        for (y, row) in p.data.chunks_exact(packed).enumerate() {
            let data = if count == packed {
                row
            } else {
                Raw::Bits10
                    .unpack_wire(row, &mut samples)
                    .map_err(|_| SIZE)?;
                for (word, sample) in expanded.as_chunks_mut::<2>().0.iter_mut().zip(&samples) {
                    word.copy_from_slice(&sample.to_le_bytes());
                }
                &expanded
            };
            cx.try_write(BusAddr(addr + (y * pitch) as u64), data)
                .map_err(|_| DMA)?;
        }
        Ok(())
    }
}
