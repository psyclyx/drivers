//! Synthetic unsigned ELF input. Test data only.
use mdt::{Image, Layout, PT_LOAD, Plan, RELOCATABLE, Relocation, Segment, Storage, TYPE_HASH};
/// In-memory ELF with a single load and a fixed-length dummy hash.
pub struct Firmware {
    /// Complete ELF bytes.
    pub bytes: Vec<u8>,
}
impl Firmware {
    /// Build a test image. BSS follows the initialized payload.
    pub fn new(address: u32, relocatable: bool, bytes: &[u8], bss: u32) -> Self {
        const HEADER: u32 = 52 + 32 * 3;
        let mut data = vec![0; HEADER as usize + 16];
        data[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
        data[16] = 2;
        data[18] = 164;
        data[20] = 1;
        data[28] = 52;
        data[40] = 52;
        data[42] = 32;
        data[44] = 3;
        data[24..28].copy_from_slice(&address.to_le_bytes());
        let len = u32::try_from(bytes.len()).unwrap();
        let flags = if relocatable { RELOCATABLE } else { 0 };
        for (slot, program) in data[52..HEADER as usize]
            .as_chunks_mut::<32>()
            .0
            .iter_mut()
            .zip([
                [0, 0, 0, 0, HEADER, 0, 0, 0],
                [0, HEADER, 0, 0, 16, 0, TYPE_HASH, 0],
                [
                    PT_LOAD,
                    HEADER + 16,
                    address,
                    address,
                    len,
                    len + bss,
                    flags,
                    4096,
                ],
            ])
        {
            for (dst, value) in slot.as_chunks_mut::<4>().0.iter_mut().zip(program) {
                dst.copy_from_slice(&value.to_le_bytes());
            }
        }
        data[HEADER as usize..].fill(0xd3);
        data.extend_from_slice(bytes);
        Self { bytes: data }
    }
    /// Decode this image.
    pub fn layout(&self) -> Layout<'_> {
        Image::parse(&self.bytes)
            .unwrap()
            .layout(Relocation::Individual)
            .unwrap()
    }
    /// Place the test image into the specified physical region.
    pub fn plan<'a, 'b>(&'a self, base: u64, scratch: &'b mut [Segment<'a>]) -> Plan<'a, 'b> {
        let layout = self.layout();
        layout
            .place(
                Storage::Embedded,
                layout.relocatable().then_some(base),
                scratch,
            )
            .unwrap()
    }
}
