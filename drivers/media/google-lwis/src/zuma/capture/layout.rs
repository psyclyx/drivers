//! CSIS_CORE port topology. linux: zuma-isp-event-info.dtsi,
//! dt-bindings/lwis/platform/zuma/isp_fe.h and lwis_interrupt.c.
use super::regs;
use crate::{
    Bank, Invalid, Kind, Register, Registers, Result,
    zuma::{Group, isp_fe},
};

/// A global channel number in the aggregate interrupt status. The
/// logical virtual channel index is independent of a CSI-2 packet VC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port(u8);

impl Port {
    /// Number of destination channels.
    pub const WRITERS: u8 = 28;
    /// Number of channels including input replay.
    pub const COUNT: u8 = 30;
    /// Decode one status bit index.
    #[must_use]
    pub const fn new(index: u8) -> Option<Self> {
        if index < Self::COUNT {
            Some(Self(index))
        } else {
            None
        }
    }
    /// Select an image channel by its zero-based family index.
    #[must_use]
    pub const fn image(index: u8) -> Option<Self> {
        if index < 7 { Some(Self(index)) } else { None }
    }
    /// Select a phase-detection channel by its zero-based family index.
    #[must_use]
    pub const fn phase(index: u8) -> Option<Self> {
        if index < 7 {
            Some(Self(index + 7))
        } else {
            None
        }
    }
    /// Select an auxiliary virtual channel by its zero-based family index.
    #[must_use]
    pub const fn virtual_channel(index: u8) -> Option<Self> {
        if index < 14 {
            Some(Self(index + 14))
        } else {
            None
        }
    }
    /// Select an input replay channel by its zero-based family index.
    #[must_use]
    pub const fn reader(index: u8) -> Option<Self> {
        if index < 2 {
            Some(Self(index + 28))
        } else {
            None
        }
    }
    /// Bit index, including the 28-channel displacement on readers.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0
    }
    /// Mask in the aggregate register.
    #[must_use]
    pub const fn bit(self) -> u32 {
        1u32 << self.0
    }
    /// A memory source instead of a capture destination.
    #[must_use]
    pub const fn reads(self) -> bool {
        self.0 >= Self::WRITERS
    }
    /// Local group instance and event groups in hardware bank order.
    pub(super) const fn banks(self) -> (u8, &'static [Group]) {
        let (start, groups): (u8, &'static [Group]) = match self.0 {
            0..=6 => (
                0,
                &[
                    isp_fe::CSIS_CORE_IMG_ABORT_DONE,
                    isp_fe::CSIS_CORE_IMG_PROC,
                    isp_fe::CSIS_CORE_IMG_ERR,
                    isp_fe::CSIS_CORE_IMG_MUTE,
                ],
            ),
            7..=13 => (
                7,
                &[
                    isp_fe::CSIS_CORE_PD_ABORT_DONE,
                    isp_fe::CSIS_CORE_PD_PROC,
                    isp_fe::CSIS_CORE_PD_ERR,
                    isp_fe::CSIS_CORE_PD_MUTE,
                ],
            ),
            14..=27 => (
                14,
                &[
                    isp_fe::CSIS_CORE_VC_ABORT_DONE,
                    isp_fe::CSIS_CORE_VC_PROC,
                    isp_fe::CSIS_CORE_VC_ERR,
                    isp_fe::CSIS_CORE_VC_MUTE,
                ],
            ),
            28..=29 => (
                28,
                &[
                    isp_fe::CSIS_CORE_RDMA_ABORT_DONE,
                    isp_fe::CSIS_CORE_RDMA_PROC,
                    isp_fe::CSIS_CORE_RDMA_ERR,
                ],
            ),
            _ => unreachable!(),
        };
        (self.0 - start, groups)
    }
}

/// Build a subset of the interrupt map. A selected channel owns its
/// full set of leaf registers, and unrelated aggregate bits are retained.
/// EBUF is shared across all channels and must have one owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    pub(super) block: u8,
    pub(super) origin: usize,
    selected: u32,
}

impl Layout {
    /// Summary position when this layout starts at bank zero.
    pub const SUMMARY: usize = 0;
    /// Elastic buffer position when this layout starts at bank zero.
    pub const EBUF: usize = 1;
    /// Maximum bank count with every channel present.
    pub const MAX: usize = 120;
    /// Minimum subwindow length to include every IRQ register.
    pub const BYTES: usize = regs::READ_ERR_MASK.offset + 0x400 + 4;
    /// Bind an aligned CSIS_CORE window and one or more distinct ports.
    pub fn new(block: u8, origin: usize, ports: &[Port]) -> Result<Self> {
        if !origin.is_multiple_of(4) || origin.checked_add(Self::BYTES).is_none() {
            return Err(Invalid::Offset(origin).into());
        }
        let mut selected = 0;
        for &port in ports {
            selected |= port.bit();
        }
        if selected == 0 || selected.count_ones() as usize != ports.len() {
            return Err(Invalid::Paths.into());
        }
        Ok(Self {
            block,
            origin,
            selected,
        })
    }
    /// Summary bits managed by this layout.
    #[must_use]
    pub const fn mask(self) -> u32 {
        self.selected
    }
    /// Number of descriptors and maximum number of simultaneous IRQ
    /// snapshots, including both root banks.
    #[must_use]
    pub const fn count(self) -> usize {
        let readers = (self.selected >> Port::WRITERS).count_ones();
        2 + (self.selected.count_ones() * 4 - readers) as usize
    }
    /// Build a complete interrupt map in caller storage. Use `append`
    /// for a nonzero position inside a larger controller.
    pub fn banks<'a>(self, out: &'a mut [Bank<'static>]) -> Result<&'a [Bank<'static>]> {
        let used = self.append(out, 0)?;
        Ok(&out[..used])
    }
    /// Install this layout at `first` in a larger interrupt table.
    /// Returns the first unused index.
    pub fn append(self, out: &mut [Bank<'static>], first: usize) -> Result<usize> {
        let end = first
            .checked_add(self.count())
            .filter(|end| *end <= out.len())
            .ok_or(Invalid::Storage)?;
        self.walk(first, |i, b| {
            out[i] = b;
            Ok(())
        })?;
        Ok(end)
    }

    pub(super) fn walk(
        self,
        first: usize,
        mut bank: impl FnMut(usize, Bank<'static>) -> Result<()>,
    ) -> Result<()> {
        let src = |offset| Register::dword(self.block, self.origin + offset);
        let mapping = |group: Group, index, bits, critical| {
            group.select(index, bits, critical).ok_or(Invalid::Paths)
        };
        bank(
            first,
            Bank {
                kind: Kind::Aggregate,
                registers: Some(Registers::w1c(
                    src(regs::CMN.offset),
                    self.origin + regs::CMN_MASK.offset,
                )),
                mapping: mapping(isp_fe::CSIS_CORE_CMN_CTL, 0, self.selected, 0)?,
            },
        )?;
        bank(
            first + 1,
            Bank::regular(
                Registers {
                    overflow: Some(self.origin + regs::EBUF_OVER.offset),
                    ..Registers::w1c(src(regs::EBUF.offset), self.origin + regs::EBUF_MASK.offset)
                },
                mapping(isp_fe::CSIS_CORE_EBUF_CTL, 0, 1, 1)?,
            ),
        )?;
        let mut selected = self.selected;
        let mut next = first + 2;
        while selected != 0 {
            let bit = selected.trailing_zeros() as u8;
            let port = Port(bit);
            let (index, groups) = port.banks();
            for (id, &group) in groups.iter().enumerate() {
                let r = leaf(port, id);
                let critical = if id == 2 { group.bits() } else { 0 };
                bank(
                    next,
                    Bank {
                        kind: Kind::Leaf { parent: first, bit },
                        registers: Some(Registers {
                            overflow: Some(self.origin + r[1]),
                            ..Registers::w1c(src(r[0]), self.origin + r[2])
                        }),
                        mapping: mapping(group, index, group.bits(), critical)?,
                    },
                )?;
                next += 1;
            }
            selected &= selected - 1;
        }
        Ok(())
    }
}

/// Status, overflow and mask relative to CSIS_CORE.
fn leaf(port: Port, bank: usize) -> [usize; 3] {
    let (src, over, mask) = match (port.reads(), bank) {
        (false, 0) => (
            regs::WRITE_ABORT,
            regs::WRITE_ABORT_OVER,
            regs::WRITE_ABORT_MASK,
        ),
        (false, 1) => (
            regs::WRITE_PROC,
            regs::WRITE_PROC_OVER,
            regs::WRITE_PROC_MASK,
        ),
        (false, 2) => (regs::WRITE_ERR, regs::WRITE_ERR_OVER, regs::WRITE_ERR_MASK),
        (false, 3) => (
            regs::WRITE_MUTE,
            regs::WRITE_MUTE_OVER,
            regs::WRITE_MUTE_MASK,
        ),
        (true, 0) => (
            regs::READ_ABORT,
            regs::READ_ABORT_OVER,
            regs::READ_ABORT_MASK,
        ),
        (true, 1) => (regs::READ_PROC, regs::READ_PROC_OVER, regs::READ_PROC_MASK),
        (true, 2) => (regs::READ_ERR, regs::READ_ERR_OVER, regs::READ_ERR_MASK),
        _ => unreachable!(),
    };
    let index = if port.reads() {
        port.index() - Port::WRITERS
    } else {
        port.index()
    };
    [src, over, mask].map(|r| r.at(usize::from(index), 0x400).offset)
}
