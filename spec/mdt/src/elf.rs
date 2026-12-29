//! Checked ELF32 and ELF64 program access.
use crate::{Error, PT_LOAD, RELOCATABLE, Result, TYPE_HASH, TYPE_MASK};
use hw::ByteSource;
/// ELF word size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// 32-bit program headers.
    Elf32,
    /// 64-bit program headers.
    Elf64,
}

impl Class {
    const fn sizes(self) -> (usize, usize, usize) {
        match self {
            Self::Elf32 => (52, 32, 40),
            Self::Elf64 => (64, 56, 64),
        }
    }
}
/// Decoded ELF file header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Record format.
    pub class: Class,
    /// Target architecture.
    pub machine: u16,
    /// Untranslated entry point.
    pub entry: u64,
    /// Program table count.
    pub programs: u16,
    /// Section table count.
    pub sections: u16,
}

/// A single ELF program record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Program {
    /// Zero-based program index, also the split file suffix number.
    pub index: u16,
    /// ELF p_type.
    pub kind: u32,
    /// ELF p_flags, including MDT attributes.
    pub flags: u32,
    /// Payload offset in a full image.
    pub offset: u64,
    /// Link-time virtual address.
    pub virtual_address: u64,
    /// Link-time physical address.
    pub address: u64,
    /// Payload bytes.
    pub file_size: u64,
    /// In-memory extent in bytes.
    pub size: u64,
    /// Requested alignment.
    pub alignment: u64,
}

impl Program {
    fn read(class: Class, index: u16, src: &[u8]) -> Self {
        let kind = src.u32_at(0);
        match class {
            Class::Elf32 => Self {
                index,
                kind,
                offset: u64::from(src.u32_at(4)),
                virtual_address: u64::from(src.u32_at(8)),
                address: u64::from(src.u32_at(12)),
                file_size: u64::from(src.u32_at(16)),
                size: u64::from(src.u32_at(20)),
                flags: src.u32_at(24),
                alignment: u64::from(src.u32_at(28)),
            },
            Class::Elf64 => Self {
                index,
                kind,
                flags: src.u32_at(4),
                offset: src.u64_at(8),
                virtual_address: src.u64_at(16),
                address: src.u64_at(24),
                file_size: src.u64_at(32),
                size: src.u64_at(40),
                alignment: src.u64_at(48),
            },
        }
    }
    /// Hash and certificate record.
    pub const fn hash(self) -> bool {
        self.flags & TYPE_MASK == TYPE_HASH
    }
    /// Relocation flag before applying the caller's image policy.
    pub const fn relocatable(self) -> bool {
        self.flags & RELOCATABLE != 0
    }
    /// A memory destination. Hash and empty records are never copied.
    pub const fn loadable(self) -> bool {
        self.kind == PT_LOAD && !self.hash() && self.size != 0
    }
}
/// A complete program table and an optional embedded image.
#[derive(Clone, Copy, Debug)]
pub struct Image<'a> {
    pub(crate) bytes: &'a [u8],
    header: Header,
    table: usize,
    section_offset: u64,
    section_stride: usize,
    pub(crate) table_end: usize,
}
impl<'a> Image<'a> {
    /// Validate the ELF header and program table. Split images can omit
    /// sections. Use [`Self::check_sections`] for a complete ELF.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 16 || &bytes[..4] != b"\x7fELF" {
            return Err(Error::Header);
        }
        let class = match bytes[4] {
            1 => Class::Elf32,
            2 => Class::Elf64,
            _ => return Err(Error::Class),
        };
        if bytes[5] != 1 || bytes[6] != 1 {
            return Err(Error::Class);
        }
        let (header_size, stride, _) = class.sizes();
        if bytes.len() < header_size || bytes.u32_at(20) != 1 {
            return Err(Error::Header);
        }
        let (entry, offset, section_offset, base) = match class {
            Class::Elf32 => (
                u64::from(bytes.u32_at(24)),
                u64::from(bytes.u32_at(28)),
                u64::from(bytes.u32_at(32)),
                40,
            ),
            Class::Elf64 => (bytes.u64_at(24), bytes.u64_at(32), bytes.u64_at(40), 52),
        };
        if usize::from(bytes.u16_at(base)) != header_size {
            return Err(Error::Header);
        }
        let programs = bytes.u16_at(base + 4);
        let table = usize::try_from(offset).map_err(|_| Error::Programs)?;
        if programs == 0
            || programs == u16::MAX
            || table < header_size
            || usize::from(bytes.u16_at(base + 2)) != stride
        {
            return Err(Error::Programs);
        }
        let table_end = table
            .checked_add(stride * usize::from(programs))
            .filter(|&n| n <= bytes.len())
            .ok_or(Error::Programs)?;
        let header = Header {
            class,
            machine: bytes.u16_at(18),
            entry,
            programs,
            sections: bytes.u16_at(base + 8),
        };
        Ok(Self {
            bytes,
            header,
            table,
            section_offset,
            section_stride: usize::from(bytes.u16_at(base + 6)),
            table_end,
        })
    }
    /// File identity, counts and original entry.
    pub const fn header(self) -> Header {
        self.header
    }
    /// Validate section stride and bounds when section records are present.
    /// Section contents are independent of secure image loading.
    pub fn check_sections(self) -> Result<()> {
        let count = self.header.sections;
        if count == 0 && self.section_stride == 0 {
            return Ok(());
        }
        let (size, _, stride) = self.header.class.sizes();
        let offset = usize::try_from(self.section_offset).map_err(|_| Error::Sections)?;
        if self.section_stride != stride
            || (count != 0 && offset < size)
            || offset
                .checked_add(stride * usize::from(count))
                .is_none_or(|end| end > self.bytes.len())
        {
            return Err(Error::Sections);
        }
        Ok(())
    }
    fn read(self, index: u16) -> Program {
        let stride = self.header.class.sizes().1;
        let start = self.table + stride * usize::from(index);
        Program::read(self.header.class, index, &self.bytes[start..start + stride])
    }
    /// Retrieve the program at a split-file index.
    pub fn program(self, index: u16) -> Option<Program> {
        (index < self.header.programs).then(|| self.read(index))
    }
    /// All programs, retaining the original order.
    pub fn programs(self) -> impl ExactSizeIterator<Item = Program> + 'a {
        (0..self.header.programs).map(move |i| self.read(i))
    }
    /// Destination segments, omitting hash, null and zero-length records.
    pub fn loads(self) -> impl Iterator<Item = Program> + 'a {
        self.programs().filter(|p| p.loadable())
    }
    /// True if at least one program's file range is outside the ELF file.
    /// Records without bytes do not count, as an MDT is not padded up to one
    /// at its end. linux: qcom_mdt_bins_are_split in 6.12
    /// The caller can also select split storage explicitly.
    pub fn split(self) -> bool {
        self.programs().filter(|p| p.file_size != 0).any(|p| {
            p.offset
                .checked_add(p.file_size)
                .is_none_or(|end| end > self.bytes.len() as u64)
        })
    }
}
