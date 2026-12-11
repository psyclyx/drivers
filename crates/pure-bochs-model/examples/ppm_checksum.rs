//! Checksum a QEMU `screendump` (binary PPM, `P6`) the way the guest
//! checksums the frame it drew and the model checksums its scanout
//! (`Frame::checksum`: FNV-1a over `XRGB` words, little-endian, row by
//! row), so `scripts/qemu-screendump.sh` can compare them.
//!
//! ```text
//! cargo run -p pure-bochs-model --example ppm_checksum -- screen.ppm
//! ```

#![allow(clippy::std_instead_of_core)]

use pure_bochs_model::Frame;

fn token<'a>(it: &mut impl Iterator<Item = &'a [u8]>) -> Option<&'a [u8]> {
    it.find(|t| !t.is_empty())
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: ppm_checksum <file.ppm>");
    let data = std::fs::read(&path).expect("read the screendump");
    // Header: "P6" width height maxval, whitespace separated, then one
    // whitespace byte and the pixels.
    let mut header_end = 0;
    let mut fields = 0;
    let mut in_token = false;
    for (i, &b) in data.iter().enumerate() {
        let ws = b.is_ascii_whitespace();
        if !ws && !in_token {
            fields += 1;
            in_token = true;
        } else if ws && in_token {
            in_token = false;
            if fields == 4 {
                header_end = i + 1;
                break;
            }
        }
    }
    let header = &data[..header_end];
    let mut it = header.split(u8::is_ascii_whitespace);
    let magic = token(&mut it).expect("magic");
    assert_eq!(magic, b"P6", "not a binary PPM");
    let num = |t: &[u8]| -> u32 { std::str::from_utf8(t).unwrap().parse().unwrap() };
    let width = num(token(&mut it).expect("width"));
    let height = num(token(&mut it).expect("height"));
    let maxval = num(token(&mut it).expect("maxval"));
    assert_eq!(maxval, 255, "8-bit PPM expected");
    let pixels: Vec<u32> = data[header_end..]
        .as_chunks::<3>()
        .0
        .iter()
        .take((width * height) as usize)
        .map(|p| (u32::from(p[0]) << 16) | (u32::from(p[1]) << 8) | u32::from(p[2]))
        .collect();
    assert_eq!(pixels.len(), (width * height) as usize, "truncated PPM");
    let f = Frame {
        width,
        height,
        pixels,
    };
    println!("{:#018x} {}x{}", f.checksum(), width, height);
}
