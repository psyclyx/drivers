//! Substitute for the opaque hardware byte stream. The default test
//! codec uses runs and literal packets. No wire compatibility is implied.
use google_eh::PAGE;
/// Optional hardware-vector oracle or software test codec.
pub trait Codec {
    /// Produce an encoded stream for one nonzero page.
    fn compress(&self, input: &[u8; PAGE]) -> Vec<u8>;
    /// Decode exactly one page and reject malformed streams.
    fn decompress(&self, input: &[u8]) -> Option<[u8; PAGE]>;
    /// Reported page hash.
    fn hash(&self, page: &[u8; PAGE]) -> u32;
}
/// Reversible test codec.
#[derive(Default)]
pub struct Runs;
fn run(bytes: &[u8]) -> usize {
    bytes
        .iter()
        .take(130)
        .take_while(|&&x| x == bytes[0])
        .count()
}
impl Codec for Runs {
    fn compress(&self, input: &[u8; PAGE]) -> Vec<u8> {
        let mut bytes = Vec::new();
        let mut i = 0;
        while i < PAGE {
            let n = run(&input[i..]);
            if n >= 3 {
                bytes.push(0x80 | (n - 3) as u8);
                bytes.push(input[i]);
                i += n;
            } else {
                let start = i;
                while i < PAGE && i - start < 128 && run(&input[i..]) < 3 {
                    i += 1;
                }
                bytes.push((i - start - 1) as u8);
                bytes.extend_from_slice(&input[start..i]);
            }
        }
        bytes
    }
    fn decompress(&self, mut input: &[u8]) -> Option<[u8; PAGE]> {
        let mut page = [0; PAGE];
        let mut written = 0;
        while let Some((&c, rest)) = input.split_first() {
            if c & 0x80 == 0 {
                let n = usize::from(c) + 1;
                page.get_mut(written..written + n)?
                    .copy_from_slice(rest.get(..n)?);
                written += n;
                input = &rest[n..];
            } else {
                let n = usize::from(c & 0x7f) + 3;
                page.get_mut(written..written + n)?.fill(*rest.first()?);
                written += n;
                input = &rest[1..];
            }
        }
        (written == PAGE).then_some(page)
    }
    fn hash(&self, page: &[u8; PAGE]) -> u32 {
        page.iter().fold(0x811c_9dc5, |h, b| {
            (h ^ u32::from(*b)).wrapping_mul(0x0100_0193)
        })
    }
}
