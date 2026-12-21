//! Synthetic ECT images for model tests. Directories put their records
//! in reverse order to exercise lookup by relative byte offset.
use ect::Range;
/// Serialize a list of little-endian words.
pub fn words(values: &[u32]) -> Vec<u8> {
    values.iter().copied().flat_map(u32::to_le_bytes).collect()
}
/// Encode the length, NUL byte and alignment padding of a key.
pub fn name(s: &str) -> Vec<u8> {
    let mut field = words(&[s.len() as u32]);
    field.extend(s.as_bytes());
    field.push(0);
    while !field.len().is_multiple_of(4) {
        field.push(0);
    }
    field
}
/// Append an offset directory and records to a block or image header.
pub fn index(mut prefix: Vec<u8>, rows: &[(&str, Vec<u8>)]) -> Vec<u8> {
    prefix.extend(words(&[rows.len() as u32]));
    let mut offsets = Vec::new();
    for (key, _) in rows {
        prefix.extend(name(key));
        offsets.push(prefix.len());
        prefix.extend([0; 4]);
    }
    // Record order is deliberately opposite to the index.
    for ((_, data), off) in rows.iter().zip(offsets).rev() {
        let start = prefix.len() as u32;
        prefix[off..off + 4].copy_from_slice(&start.to_le_bytes());
        prefix.extend(data);
    }
    prefix
}
/// Assemble a complete ECT file from named blocks.
pub fn image(rows: &[(&str, Vec<u8>)]) -> Vec<u8> {
    let mut out = index(b"PARA1010----".to_vec(), rows);
    let length = out.len() as u32;
    out[8..12].copy_from_slice(&length.to_le_bytes());
    out
}

/// A named block, such as GEN or THERMAL.
pub fn block(revision: u32, rows: &[(&str, Vec<u8>)]) -> Vec<u8> {
    index(words(&[revision, 1]), rows)
}
/// A PIDTM entry with temperatures in degrees Celsius.
pub fn pid(temperatures: &[u32], fields: &[(&str, i32)]) -> Vec<u8> {
    let mut row = words(&[temperatures.len() as u32]);
    row.extend(words(temperatures));
    row.extend(words(&[fields.len() as u32]));
    for (s, _) in fields {
        row.extend(name(s));
    }
    for (_, v) in fields {
        row.extend(v.to_le_bytes());
    }
    row
}
/// A THERMAL entry in trip index order.
pub fn ranges(items: &[Range]) -> Vec<u8> {
    let mut row = words(&[items.len() as u32]);
    for item in items {
        row.extend(words(&[
            item.lower,
            item.upper,
            item.maximum,
            item.trip,
            item.flags,
        ]));
    }
    row
}
/// A revision 3 DVFS domain with one synthetic SFR clock. Levels
/// are enabled and listed in the supplied order.
pub fn rates(khz: &[u32], boot: Option<u32>, resume: Option<u32>) -> Vec<u8> {
    let mut row = words(&[
        khz.iter().copied().max().unwrap_or(0),
        khz.iter().copied().min().unwrap_or(0),
        boot.unwrap_or(u32::MAX),
        resume.unwrap_or(u32::MAX),
        2,
        1,
        khz.len() as u32,
        0x100,
    ]);
    for &f in khz {
        row.extend(words(&[f, 1]));
    }
    for n in 0..khz.len() as u32 {
        row.extend(n.to_le_bytes());
    }
    row
}
