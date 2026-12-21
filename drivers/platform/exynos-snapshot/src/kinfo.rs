//! Packed GKI and vendor bootloader metadata. Linux drivers/android/debug_kinfo.h
//! and debug-snapshot-debug-kinfo.c. No kernel address is followed.
use crate::{Fault, Invalid, Result, wire::Span};
use hw::{Barrier, DmaBuffer, Fence};
/// DEBUG_KINFO_MAGIC.
pub const MAGIC: u32 = 0xccee_ddff;
/// Packed Android 14 6.1 kernel_info payload without magic and checksum.
pub const GENERIC: usize = 476;
/// Packed vendor_kernel_info payload.
pub const VENDOR: usize = 372;
/// Size of a kernel_all_info prefix.
pub const PREFIX: usize = 8;
/// Vendor half of the metadata page, supplied by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info<'a> {
    /// Kernel release.
    pub release: &'a str,
    /// Symbol name table size.
    pub names_len: u32,
    /// Optional suspend diagnostics tag.
    pub suspend: u64,
    /// Virtual address width.
    pub va_bits: u32,
    /// Kernel linear map start.
    pub page_offset: u64,
    /// End of the linear mapping.
    pub page_end: u64,
    /// Physical memory base.
    pub phys_offset: u64,
    /// Kernel image displacement.
    pub image_offset: u64,
    /// Active frequency domain names.
    pub frequencies: &'a [&'a str],
}

impl Info<'_> {
    /// Encode the unaligned packed record, clearing all unused name bytes.
    pub fn encode(&self) -> Result<[u8; VENDOR]> {
        if self.release.len() >= 64
            || self.release.as_bytes().contains(&0)
            || self.frequencies.len() > 32
            || !(1..=64).contains(&self.va_bits)
        {
            return Err(Invalid::Record.into());
        }
        let mut b = [0; VENDOR];
        b[..self.release.len()].copy_from_slice(self.release.as_bytes());
        b[64..68].copy_from_slice(&self.names_len.to_le_bytes());
        b[68..76].copy_from_slice(&self.suspend.to_le_bytes());
        b[76..80].copy_from_slice(&self.va_bits.to_le_bytes());
        for (chunk, value) in b[80..112].as_chunks_mut::<8>().0.iter_mut().zip([
            self.page_offset,
            self.page_end,
            self.phys_offset,
            self.image_offset,
        ]) {
            chunk.copy_from_slice(&value.to_le_bytes());
        }
        for (dst, name) in b[112..368]
            .as_chunks_mut::<8>()
            .0
            .iter_mut()
            .zip(self.frequencies)
        {
            if name.is_empty() || name.len() >= 8 || name.as_bytes().contains(&0) {
                return Err(Invalid::Record.into());
            }
            dst[..name.len()].copy_from_slice(name.as_bytes());
        }
        b[368..].copy_from_slice(&(self.frequencies.len() as u32).to_le_bytes());
        Ok(b)
    }
}
/// XOR of the little-endian words of a packed record.
pub fn checksum(b: &[u8]) -> u32 {
    b.as_chunks::<4>().0.iter().fold(0, |sum, w| {
        sum ^ u32::from_le_bytes([w[0], w[1], w[2], w[3]])
    })
}
fn write(h: &(impl Barrier + ?Sized), d: &mut impl DmaBuffer, offset: usize, record: &[u8]) {
    d.write_u32_le(offset, 0);
    d.sync_for_device(offset, 4);
    h.fence(Fence::DmaWrite);
    d.write_bytes(offset + PREFIX, record);
    d.write_u32_le(offset + 4, checksum(record));
    d.sync_for_device(offset + 4, record.len() + 4);
    h.fence(Fence::DmaWrite);
    d.write_u32_le(offset, MAGIC);
    d.sync_for_device(offset, 4);
    h.fence(Fence::DmaWrite);
}
fn midpoint(d: &impl DmaBuffer) -> Result<usize> {
    Span::new(d.bus_addr(), d.bus_addr().0, d.len())?;
    Ok(d.len() / 2)
}
/// Publish an already encoded, authorized GKI record followed by the
/// vendor half. Serialize with any other owner of this dedicated page.
pub fn publish(
    h: &(impl Barrier + ?Sized),
    d: &mut impl DmaBuffer,
    generic: &[u8; GENERIC],
    info: &Info<'_>,
) -> Result<()> {
    let half = midpoint(d)?;
    let vendor = info.encode()?;
    if checksum(generic) == 0 {
        return Err(Invalid::Record.into());
    }
    d.write_u32_le(half, 0);
    d.sync_for_device(half, 4);
    h.fence(Fence::DmaWrite);
    write(h, d, 0, generic);
    write(h, d, half, &vendor);
    Ok(())
}
/// Attach to a stable GKI publication without modifying its half.
/// A missing, unready or corrupt GKI block can be retried by the host.
pub fn update(h: &(impl Barrier + ?Sized), d: &mut impl DmaBuffer, info: &Info<'_>) -> Result<()> {
    let half = midpoint(d)?;
    d.sync_for_cpu(0, PREFIX);
    let sum = d.read_u32_le(4);
    if d.read_u32_le(0) != MAGIC || sum == 0 {
        return Err(Fault::Info.into());
    }
    h.fence(Fence::DmaRead);
    d.sync_for_cpu(PREFIX, GENERIC);
    let mut data = [0; GENERIC];
    d.read_bytes(PREFIX, &mut data);
    h.fence(Fence::DmaRead);
    d.sync_for_cpu(0, PREFIX);
    if checksum(&data) != sum || d.read_u32_le(0) != MAGIC || d.read_u32_le(4) != sum {
        return Err(Fault::Info.into());
    }
    write(h, d, half, &info.encode()?);
    Ok(())
}
