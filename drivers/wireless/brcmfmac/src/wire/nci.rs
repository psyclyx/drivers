//! BOOKER NCI enumeration.
//! linux: `nciutils.c` nci_initial_parse, nci_scan, nci_get_curmap,
//! nci_save_slaveport_addr and nci_update_shared_pmni_iface.
use crate::{Fault, Result, Unsupported};

/// Chipcommon enumeration space.
pub const ENUM_BASE: u32 = 0x1800_0000;
/// PCIe Gen2.
pub const PCIE2: u16 = 0x83c;
/// Cortex A7.
pub const CA7: u16 = 0x847;
/// System RAM controller.
pub const SYSMEM: u16 = 0x849;

/// One core, retaining the non-shared reset wrappers in EROM order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Core {
    /// Hardware revision.
    pub revision: u8,
    /// First APB slave address.
    pub base: u32,
    /// OOB router DMP control, if any.
    pub control: Option<u32>,
    wrappers: [u32; 15],
}
impl Core {
    const EMPTY: Self = Self {
        revision: 0,
        base: 0,
        control: None,
        wrappers: [0; 15],
    };
    /// Unique interfaces, reversed for reset programming.
    pub fn reset_order(&self) -> impl Iterator<Item = u32> + '_ {
        self.wrappers.iter().rev().copied().filter(|&a| a != 0)
    }
}

/// Devices needed for a PCIe firmware boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Directory {
    /// PCIe revision controls register selection.
    pub pcie: u8,
    /// Embedded CPU.
    pub arm: Core,
    /// RAM.
    pub memory: Core,
}

struct Cursor<F> {
    read: F,
    ptr: u32,
    page: u32,
}
impl<F: FnMut(u32) -> Result<u32>> Cursor<F> {
    fn peek(&mut self) -> Result<u32> {
        if self.ptr & !0xfff != self.page {
            return Err(Fault::Directory.into());
        }
        (self.read)(self.ptr)
    }
    fn pop(&mut self) -> Result<u32> {
        let value = self.peek()?;
        self.ptr = self.ptr.checked_add(4).ok_or(Fault::Directory)?;
        Ok(value)
    }
    fn core(&mut self, info: u32) -> Result<(u16, u32, Core)> {
        let oobr = info & (1 << 27) == 0;
        let offset = info & 0x1fff;
        if offset & 3 != 0 || offset > 0xff4 {
            return Err(Fault::Directory.into());
        }
        let addr = if oobr { self.page & !0x1fff } else { self.page } + offset;
        let word = (self.read)(addr)?;
        let conf = (self.read)(addr + 4)?;
        let count = (conf >> 12) & 15;
        if word == u32::MAX || conf == u32::MAX || count == 0 {
            return Err(Fault::Directory.into());
        }
        let mut id = (word & 0xfff) as u16;
        if id < 0xff {
            id |= 0x800;
        }
        Ok((
            id,
            count,
            Core {
                control: oobr.then_some(addr + 8),
                revision: (word >> 12) as u8,
                ..Core::EMPTY
            },
        ))
    }
    fn addresses(&mut self, info: u32) -> Result<u32> {
        let count = (info >> 24) & 3;
        if info & (1 << 26) != 0 {
            return if count == 0 {
                Ok(0)
            } else {
                Err(Fault::Directory.into())
            };
        }
        let delta = info >> 28;
        let more = delta > 1 || (delta == 0 && self.peek()? != u32::MAX);
        let mut base = 0;
        for i in 0..count + u32::from(more) {
            let address = self.pop()?;
            let mut high = 0;
            if address & 0x20 != 0 {
                high = self.pop()?;
                self.pop()?;
                self.pop()?;
            } else if address & 0x40 != 0 {
                self.pop()?;
            }
            if i == 0 && high == 0 {
                base = address & !255;
            }
        }
        Ok(base)
    }
}

// The same PMNI may describe several cores. Resetting it would
// disconnect unrelated users. Count *all* cores before retention.
#[derive(Default)]
struct PeripheralNodes([(u32, bool); 10]);
impl PeripheralNodes {
    fn add(&mut self, node: u32) -> Result<()> {
        if node == 0 {
            return Ok(());
        }
        let entry = self
            .0
            .iter_mut()
            .find(|(addr, _)| *addr == node || *addr == 0)
            .ok_or(Fault::Directory)?;
        *entry = (node, entry.0 == node);
        Ok(())
    }
    fn retain_unique(&self, core: &mut Core) -> Result<()> {
        for addr in &mut core.wrappers {
            if self.0.contains(&(*addr, true)) {
                *addr = 0;
            }
            if *addr != 0 && !register_page(*addr) {
                return Err(Fault::Directory.into());
            }
        }
        if !register_page(core.base)
            || core.control.is_none()
            || core.reset_order().next().is_none()
        {
            return Err(Unsupported::Core.into());
        }
        Ok(())
    }
}

fn register_page(addr: u32) -> bool {
    addr & 0xff00_0fff == ENUM_BASE
}

/// Parse a 4 KiB EROM page through a backplane read callback.
/// The all-ones end marker is legal. Check device presence separately
/// when the transport can return all ones on removal.
pub fn scan(erom: u32, read: impl FnMut(u32) -> Result<u32>) -> Result<Directory> {
    let page = erom & !0xfff;
    if !register_page(page) {
        return Err(Fault::Directory.into());
    }
    let mut cursor = Cursor {
        read,
        ptr: erom & !7,
        page,
    };
    let mut nodes = PeripheralNodes::default();
    let (mut pcie, mut arm, mut memory) = (None, None, None);
    while cursor.peek()? != u32::MAX {
        let mut node = cursor.pop()?;
        let mut info = cursor.pop()?;
        let (id, count, mut core) = cursor.core(info)?;
        for i in 0..count {
            if i > 0 {
                node = cursor.pop()?;
                info = cursor.pop()?;
            }
            let base = cursor.addresses(info)?;
            let pmni = info & (1 << 26) == 0 && (2..=8).contains(&((info >> 20) & 15));
            let addr = node & !7;
            if pmni {
                nodes.add(addr)?;
                if core.base == 0 {
                    core.base = base;
                }
            }
            core.wrappers[i as usize] = addr;
        }
        let duplicate = match id {
            PCIE2 => pcie.replace(core.revision).is_some(),
            CA7 => arm.replace(core).is_some(),
            SYSMEM => memory.replace(core).is_some(),
            _ => false,
        };
        if duplicate {
            return Err(Fault::Directory.into());
        }
        if info >> 28 == 0 {
            break;
        }
    }
    let mut result = Directory {
        pcie: pcie.ok_or(Unsupported::Core)?,
        arm: arm.ok_or(Unsupported::Core)?,
        memory: memory.ok_or(Unsupported::Core)?,
    };
    nodes.retain_unique(&mut result.arm)?;
    nodes.retain_unique(&mut result.memory)?;
    if result.pcie < 64 {
        return Err(Unsupported::Core.into());
    }
    Ok(result)
}

/// ROM and RAM bank counts from the system memory CoreInfo register.
/// linux: `include/sbsysmem.h` SYSMEM_ROMNB, SYSMEM_SRNB.
pub const fn banks(revision: u8, info: u32) -> (u8, u8) {
    if revision < 12 {
        (((info >> 5) & 31) as u8, (info & 31) as u8)
    } else {
        ((info >> 24) as u8, (info >> 16) as u8)
    }
}

/// RAM bank size in bytes.
/// linux: `siutils.c` sysmem_banksize.
pub const fn bank_bytes(info: u32) -> u32 {
    ((info & 0x7f) + 1) << 13
}
