//! Build synthetic RAM, descriptors and coefficient files for tests.
use cirrus_dsp::{Algorithm, Space};

/// Arbitrary synthetic algorithm, with data after the HALO header.
pub const ROOT: Algorithm = Algorithm {
    id: 0x1ace,
    version: 0x01_0203,
    x: 128,
    x_words: 128,
    y: 0,
    y_words: 32,
};

/// WMFW v3 body under construction.
pub struct Image(Vec<u8>);
fn pad(bytes: &mut Vec<u8>) {
    bytes.resize(bytes.len().next_multiple_of(4), 0);
}
fn name(out: &mut Vec<u8>, text: &[u8]) {
    out.push(text.len().try_into().unwrap());
    out.extend(text);
    pad(out);
}
fn record(out: &mut Vec<u8>, header: u32, payload: &[u8]) {
    out.extend(header.to_le_bytes());
    out.extend((payload.len() as u32).to_le_bytes());
    out.extend(payload);
    pad(out);
}
fn entry(out: &mut Vec<u8>, a: Algorithm) {
    for v in [a.id, a.version, a.x, a.x_words, a.y, a.y_words] {
        out.extend(v.to_be_bytes());
    }
}
impl Image {
    /// An image with a HALO ID block and a terminated algorithm list.
    pub fn new(root: Algorithm, algorithms: &[Algorithm]) -> Self {
        let mut header = Vec::from(*b"WMFW");
        header.extend(40u32.to_le_bytes());
        header.extend([0, 3, 4, 3]);
        header.resize(40, 0);
        let mut body = vec![0u8; 12];
        entry(&mut body, root);
        body.extend((algorithms.len() as u32).to_be_bytes());
        for &a in algorithms {
            entry(&mut body, a);
        }
        body.extend(0x00be_deadu32.to_be_bytes());
        let mut image = Self(header);
        image.ram(Space::X, 0, &body);
        image
    }
    /// Raw block for malformed file tests.
    pub fn record(&mut self, header: u32, payload: &[u8]) {
        record(&mut self.0, header, payload);
    }
    /// Add a memory image.
    pub fn ram(&mut self, space: Space, word: u32, bytes: &[u8]) {
        self.record(((space as u32) << 24) | word, bytes);
    }
    /// One algorithm metadata block. Each tuple is the space, name,
    /// DSP word offset and length in bytes.
    pub fn controls(&mut self, id: u32, symbols: &[(Space, &[u8], u16, u32)]) {
        self.typed_controls(id, symbols, 4, 3);
    }
    /// Add control descriptors with an explicit WMFW type and flags.
    pub fn typed_controls(
        &mut self,
        id: u32,
        symbols: &[(Space, &[u8], u16, u32)],
        kind: u16,
        flags: u16,
    ) {
        let mut meta = Vec::from(id.to_le_bytes());
        name(&mut meta, b"Example");
        meta.extend([0; 4]);
        meta.extend((symbols.len() as u32).to_le_bytes());
        for &(space, text, offset, len) in symbols {
            let mut attr = Vec::new();
            name(&mut attr, text);
            name(&mut attr, b"descriptor");
            attr.extend([0; 4]);
            attr.extend(kind.to_le_bytes());
            attr.extend(flags.to_le_bytes());
            attr.extend(len.to_le_bytes());
            record(&mut meta, ((space as u32) << 16) | u32::from(offset), &attr);
        }
        self.record(0xf200_0000, &meta);
    }
    /// Consume the builder.
    pub fn bytes(self) -> Vec<u8> {
        self.0
    }
}
/// WMDR v1 body under construction.
pub struct Tuning(Vec<u8>);
impl Tuning {
    /// HALO version tag.
    pub fn new(version: u32) -> Self {
        let mut out = Vec::from(*b"WMDR");
        out.extend(16u32.to_le_bytes());
        out.extend((version | 0x0100_0000).to_le_bytes());
        out.extend(0x0403_0000u32.to_le_bytes());
        Self(out)
    }
    /// Add algorithm-relative, byte-addressed coefficients.
    pub fn add(&mut self, alg: Algorithm, space: Space, offset: u16, bytes: &[u8]) {
        self.0.extend(offset.to_le_bytes());
        self.0.extend((space as u16).to_le_bytes());
        self.0.extend(alg.id.to_le_bytes());
        self.0.extend((alg.version << 8).to_le_bytes());
        self.0.extend(48_000u32.to_le_bytes());
        self.0.extend((bytes.len() as u32).to_le_bytes());
        self.0.extend(bytes);
        pad(&mut self.0);
    }
    /// Consume the builder.
    pub fn bytes(self) -> Vec<u8> {
        self.0
    }
}
