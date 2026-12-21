//! Per-frame channel binding. All pointers in these three SFR layouts
//! are 32-bit byte addresses. Only the named channels implement the
//! optional virtual-link and compression fields.
use crate::{Block, Detail, Image, Invalid, Packing, Result, Size, regs};
use blit::{Access, Address, Layout, Plan, Storage};
use hw::{BusAddr, DmaBuffer, Reg};
use pablo_cmdq::{
    self as q, Sink,
    detail::End,
    dma::{self, Channel},
    wire::Addressing,
};

/// Byte-map geometry used by ISP statistics and temporal weights.
/// The active line may be shorter than the transfer pitch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    pub(crate) width: u32,
    pub(crate) rows: u32,
    pub(crate) pitch: u32,
}
impl Plane {
    pub(crate) const fn bytes_per_line(width: u32, rows: u32, tight: bool) -> Self {
        Self {
            width,
            rows,
            pitch: if tight {
                width
            } else {
                width.next_multiple_of(16)
            },
        }
    }
    /// Active byte count in one statistics row.
    #[must_use]
    pub const fn width(self) -> u32 {
        self.width
    }
    /// Rows of samples.
    #[must_use]
    pub const fn rows(self) -> u32 {
        self.rows
    }
    /// Distance in bytes between adjacent rows.
    #[must_use]
    pub const fn pitch(self) -> u32 {
        self.pitch
    }
    /// Total allocation size.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        self.pitch * self.rows
    }
    fn layout(self) -> Result<Layout> {
        Layout::sequential(
            [self.pitch, 0, 0, 0],
            [self.bytes(), 0, 0, 0],
            [16, 1, 1, 1],
        )
        .map_err(|e| Invalid::Buffer(e).into())
    }
}

pub(crate) trait Resolver {
    fn resolve(&mut self, storage: Storage, layout: Layout, access: Access)
    -> Result<[BusAddr; 2]>;
}
pub(crate) struct Sizing;
impl Resolver for Sizing {
    fn resolve(&mut self, _: Storage, _: Layout, _: Access) -> Result<[BusAddr; 2]> {
        Ok([BusAddr(0); 2])
    }
}
impl<D: DmaBuffer, const N: usize> Resolver for Plan<'_, D, N, 1> {
    fn resolve(
        &mut self,
        storage: Storage,
        layout: Layout,
        access: Access,
    ) -> Result<[BusAddr; 2]> {
        let p = self
            .image(storage, layout, access)
            .map_err(Invalid::Buffer)?;
        Ok([p.segments[0].addr, p.segments[1].addr])
    }
}

#[derive(Clone, Copy)]
struct Transfer {
    gate: Reg<u32>,
    data: BusAddr,
    geometry: Plane,
    packing: Packing,
}

// Largest set is MCFP with eleven readers and three writers.
#[derive(Default)]
pub(crate) struct Channels {
    active: [Option<Transfer>; 14],
    detail: Option<(Detail, BusAddr)>,
}
impl Channels {
    fn add(&mut self, t: Transfer) -> Result<()> {
        let slot = self
            .active
            .iter_mut()
            .find(|entry| entry.is_none())
            .ok_or(Invalid::Route)?;
        *slot = Some(t);
        Ok(())
    }

    pub(crate) fn pair(
        &mut self,
        plan: &mut impl Resolver,
        gate: Reg<u32>,
        size: Size,
        image: Image,
        access: Access,
    ) -> Result<()> {
        let layout = image.packing.layout(size)?;
        let geometry = Plane {
            width: size.width(),
            rows: size.height(),
            pitch: layout.pitch[0],
        };
        for (i, data) in plan
            .resolve(image.storage, layout, access)?
            .into_iter()
            .enumerate()
        {
            self.add(Transfer {
                gate: gate.at(i, 0x200),
                data,
                geometry,
                packing: image.packing,
            })?;
        }
        Ok(())
    }

    pub(crate) fn plane(
        &mut self,
        plan: &mut impl Resolver,
        gate: Reg<u32>,
        at: Address,
        geometry: Plane,
        access: Access,
    ) -> Result<()> {
        let [data, _] = plan.resolve(Storage::Packed(at), geometry.layout()?, access)?;
        self.add(Transfer {
            gate,
            data,
            geometry,
            packing: Packing::Bits8,
        })
    }

    pub(crate) fn detail(
        &mut self,
        plan: &mut impl Resolver,
        at: Address,
        detail: Detail,
    ) -> Result<()> {
        let [width, rows] = detail.high();
        let layout = Plane::bytes_per_line(width, rows, false).layout()?;
        let [data, _] = plan.resolve(Storage::Packed(at), layout, Access::Write)?;
        self.detail = Some((detail, data));
        Ok(())
    }

    pub(crate) fn valid(&self, gates: &[Reg<u32>]) -> bool {
        self.active.iter().flatten().enumerate().all(|(i, t)| {
            gates.contains(&t.gate) && self.active[..i].iter().flatten().all(|p| p.gate != t.gate)
        }) && (self.detail.is_none() || gates.contains(&regs::rgbp::DETAIL))
    }

    pub(crate) fn emit(
        &self,
        out: &mut impl Sink,
        block: Block,
        gates: &[Reg<u32>],
    ) -> q::Result<()> {
        for &gate in gates {
            let ch = Channel::new(gate, Addressing::Bits32)?;
            if block == Block::Rgbp && gate == regs::rgbp::DETAIL {
                if let Some((detail, address)) = self.detail {
                    detail.emit(out, ch, End::Writer, address)?;
                } else {
                    ch.write(out, dma::VOTF_EN, 0)?;
                    ch.write(out, dma::ENABLE, 0)?;
                }
                continue;
            }
            let Some(t) = self.active.iter().flatten().find(|t| t.gate == gate) else {
                ch.write(out, dma::ENABLE, 0)?;
                continue;
            };
            let p = t.geometry;
            if block == Block::Yuvp {
                // Only the two image pairs implement VOTF. The maps
                // deliberately leave these channel words unassigned.
                if gate.offset < regs::yuvp::SEGMENT.offset
                    || gate.offset >= regs::yuvp::WRITE.offset
                {
                    ch.write(out, dma::VOTF_EN, 0)?;
                }
            } else {
                ch.write(out, dma::COMP_CONTROL, 0)?;
            }
            ch.write(out, dma::DATA_FORMAT, t.packing as u32)?;
            out.consecutive(ch.reg(dma::WIDTH)?, &[p.width, p.rows, p.pitch])?;
            ch.write(out, dma::BUSINFO, 0)?;
            ch.image(out, 0, 0, t.data)?;
            ch.write(out, dma::ENABLE, 1)?;
        }
        Ok(())
    }
}
