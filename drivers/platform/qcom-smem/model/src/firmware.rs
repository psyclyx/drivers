//! Independent SBL header, partition construction and cached records.
fn put(b: &mut [u8], i: usize, v: usize) {
    b[i..i + 4].copy_from_slice(&(v as u32).to_le_bytes());
}
fn half(b: &mut [u8], i: usize, v: u16) {
    b[i..i + 2].copy_from_slice(&v.to_le_bytes());
}
fn word(b: &[u8], i: usize) -> usize {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as usize
}
/// Version 11 global heap without private entries.
pub fn legacy(b: &mut [u8]) {
    assert!(b.len() >= 8400);
    b.fill(0);
    put(b, 92, 11 << 16);
    put(b, 192, 1);
    put(b, 196, 8400);
    put(b, 200, b.len() - 8400);
}
/// Version 12 image with one global and one private area per peer.
/// Returns the partition offsets, global first.
pub fn partitioned(b: &mut [u8], hosts: &[u16], items: u16) -> Vec<usize> {
    let n = hosts.len() + 1;
    assert!(n <= 15 && b.len() >= 8192 + 128 * n);
    let table = b.len() - 4096;
    let size = ((table - 4096) / n) & !63;
    b.fill(0);
    put(b, 92, 12 << 16 | 1);
    put(b, 192, 1);
    b[table..table + 4].copy_from_slice(b"$TOC");
    put(b, table + 4, 1);
    put(b, table + 8, n);
    let mut result = vec![];
    for i in 0..n {
        let (a, z) = if i == 0 {
            (0xfffe, 0xfffe)
        } else if i % 2 == 0 {
            (0, hosts[i - 1])
        } else {
            (hosts[i - 1], 0)
        };
        let addr = 4096 + i * size;
        let offset = table + 32 + i * 48;
        put(b, offset, addr);
        put(b, offset + 4, size);
        half(b, offset + 12, a);
        half(b, offset + 14, z);
        put(b, offset + 16, 64);
        b[addr..addr + 4].copy_from_slice(b"$PRT");
        half(b, addr + 4, a);
        half(b, addr + 6, z);
        put(b, addr + 8, size);
        put(b, addr + 12, 32);
        put(b, addr + 16, size);
        result.push(addr);
    }
    let info = table + 32 + n * 48;
    b[info..info + 4].copy_from_slice(b"SIII");
    put(b, info + 4, 20);
    half(b, info + 16, items);
    result
}
/// Insert a peer allocation into the cache-line-aligned end of a
/// partition built by [partitioned]. Returns the data offset.
pub fn cached(b: &mut [u8], p: usize, id: u16, bytes: &[u8]) -> usize {
    let end = p + word(b, p + 16);
    let header = end - 64;
    let size = bytes.len().next_multiple_of(64);
    let data = header - size;
    assert!(data >= p + word(b, p + 12));
    half(b, header, 0xa5a5);
    half(b, header + 2, id);
    put(b, header + 4, size);
    half(b, header + 8, (size - bytes.len()) as u16);
    half(b, header + 10, 48);
    b[data..data + bytes.len()].copy_from_slice(bytes);
    put(b, p + 16, data - p);
    data
}
/// Insert an uncached item with nonzero header padding.
pub fn uncached(b: &mut [u8], p: usize, id: u16, bytes: &[u8], pad: u16) -> usize {
    let header = p + word(b, p + 12);
    let data = header + 16 + usize::from(pad);
    let size = bytes.len().next_multiple_of(8);
    assert!(data + size <= p + word(b, p + 16));
    half(b, header, 0xa5a5);
    half(b, header + 2, id);
    put(b, header + 4, size);
    half(b, header + 8, (size - bytes.len()) as u16);
    half(b, header + 10, pad);
    b[data..data + bytes.len()].copy_from_slice(bytes);
    put(b, p + 12, data + size - p);
    data
}
/// Inspect the AP's append-only item list as a peer would.
pub fn unpack(b: &[u8], part: usize) -> Vec<(u16, &[u8])> {
    let end = part + word(b, part + 12);
    let mut entries = vec![];
    let mut header = part + 32;
    while header < end {
        assert_eq!(word(b, header) & 0xffff, 0xa5a5);
        let id = (word(b, header) >> 16) as u16;
        let n = word(b, header + 4);
        let padding = word(b, header + 8);
        let start = header + 16 + (padding >> 16);
        let bytes = n - (padding & 0xffff);
        entries.push((id, &b[start..start + bytes]));
        header = start + n;
    }
    assert_eq!(header, end);
    entries
}
