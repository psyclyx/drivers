//! Linux AArch64 ELF core header used as the KELF_HEADER record.
//! linux: msm_minidump_add_header and md_update_ss_toc.
use super::{
    Config, Entry, Layout,
    wire::{EH, ELF, PH, REGION, SH, VALID},
};
use hw::DmaBuffer;

struct Writer<'a, D> {
    d: &'a mut D,
    layout: Layout,
    string: usize,
}
struct Section<'a> {
    name: &'a [u8],
    offset: u64,
    address: u64,
    size: u64,
    flags: u64,
}
impl<D: DmaBuffer> Writer<'_, D> {
    fn header(&mut self, count: usize) {
        let base = self.layout.elf;
        self.d.write_bytes(base, b"\x7fELF\x02\x01\x01\0");
        self.d.write_u16_le(base + 16, 4); // ET_CORE
        self.d.write_u16_le(base + 18, 183); // EM_AARCH64
        self.d.write_u32_le(base + 20, 1);
        self.d.write_u64_le(base + 32, self.layout.programs as u64);
        self.d.write_u64_le(base + 40, EH as u64);
        self.d.write_u16_le(base + 52, EH as u16);
        self.d.write_u16_le(base + 54, PH as u16);
        self.d.write_u16_le(base + 56, (1 + count) as u16);
        self.d.write_u16_le(base + 58, SH as u16);
        self.d.write_u16_le(base + 60, (4 + count) as u16);
        self.d.write_u16_le(base + 62, 1);
    }
    fn section(&mut self, index: usize, s: &Section<'_>) {
        let at = self.layout.elf + EH + SH * index;
        let name = self.layout.elf + self.layout.strings + self.string;
        self.d.write_bytes(name, s.name);
        self.d.write_u32_le(at, self.string as u32);
        self.string += s.name.len() + 1;
        // SHT_STRTAB for index 1, SHT_PROGBITS elsewhere.
        self.d.write_u32_le(at + 4, if index == 1 { 3 } else { 1 });
        self.d.write_u64_le(at + 8, s.flags);
        self.d.write_u64_le(at + 16, s.address);
        self.d.write_u64_le(at + 24, s.offset);
        self.d.write_u64_le(at + 32, s.size);
    }
    fn load(&mut self, index: usize, s: &Section<'_>, physical: u64) {
        let at = self.layout.elf + self.layout.programs + PH * index;
        self.d.write_u32_le(at, 1); // PT_LOAD
        self.d.write_u32_le(at + 4, 6); // PF_R | PF_W
        self.d.write_u64_le(at + 8, s.offset);
        self.d.write_u64_le(at + 16, s.address);
        self.d.write_u64_le(at + 24, physical);
        self.d.write_u64_le(at + 32, s.size);
        self.d.write_u64_le(at + 40, s.size);
    }
    fn region(&mut self, index: usize, name: &[u8], addr: u64, len: u64) {
        let at = index * REGION;
        self.d.write_bytes(at, name);
        // The name is unique and sequence zero was set by the clear.
        self.d.write_u64_le(at + 24, addr);
        self.d.write_u64_le(at + 32, len);
        self.d.write_u32_le(at + 20, VALID);
    }
}
/// Precondition: the layout and every region have passed validation.
/// The caller clears publication before rewriting an active table.
pub(super) fn encode(d: &mut impl DmaBuffer, layout: Layout, cfg: Config<'_>, entries: &[Entry]) {
    d.zero(0, layout.bytes);
    let elf = d.bus_addr_at(layout.elf);
    let mut w = Writer {
        d,
        layout,
        string: 1,
    };
    w.header(entries.len());
    w.region(0, ELF, elf.0, layout.header as u64);
    w.section(
        1,
        &Section {
            name: b"STR_TBL",
            offset: layout.strings as u64,
            address: 0,
            size: (layout.banner - layout.strings) as u64,
            flags: 0,
        },
    );
    w.section(
        2,
        &Section {
            name: b"minidump_table",
            offset: 0,
            address: cfg.table_virtual,
            size: 0,
            flags: 0,
        },
    );
    let banner = Section {
        name: b"linux_banner",
        offset: layout.banner as u64,
        address: cfg.banner_virtual,
        size: (cfg.banner.len() + 1) as u64,
        flags: 1,
    };
    w.section(3, &banner);
    w.load(0, &banner, cfg.banner_physical.0);
    w.d.write_bytes(layout.elf + layout.banner, cfg.banner.as_bytes());
    let mut offset = layout.header as u64;
    for (i, e) in entries.iter().enumerate() {
        let section = Section {
            name: e.name.bytes(),
            offset,
            address: e.virtual_addr,
            size: u64::from(e.payload.len),
            flags: 1,
        };
        w.section(4 + i, &section);
        w.load(1 + i, &section, e.payload.addr.0);
        w.region(1 + i, section.name, e.payload.addr.0, section.size);
        offset += section.size;
    }
}
