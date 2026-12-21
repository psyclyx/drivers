//! MCUs, JPEG stream offsets, and table SRAM as seen from the register file.
use crate::{Mapping, SmfcModel, pixels::Surface};
use exynos_smfc::regs as r;
use hw::{BusAddr, Reg};
use jpeg::{Header, Huffman, Sampling, Tables};
use sim::Ctx;

impl SmfcModel {
    fn bytes<const N: usize>(&self, base: Reg<u32>) -> [u8; N] {
        core::array::from_fn(|i| self.word(base.at(i / 4, 4)).to_le_bytes()[i % 4])
    }

    fn codes<const N: usize>(&self, len: Reg<u32>, values: Reg<u32>) -> Option<Huffman<N>> {
        let h = Huffman {
            counts: self.bytes(len),
            symbols: self.bytes(values),
        };
        if h.is_empty() { None } else { Some(h) }
    }

    fn tables(&self, first: usize, n: usize) -> Tables {
        let mut t = Tables::new();
        for (i, table) in t.quant[..n].iter_mut().enumerate() {
            *table = Some(self.bytes(r::QTBL_BASE.at(first + i, 64)));
        }
        t.dc = [
            self.codes(r::HTBL_LUMA_DCLEN, r::HTBL_LUMA_DCVAL),
            self.codes(r::HTBL_CHROMA_DCLEN, r::HTBL_CHROMA_DCVAL),
        ];
        t.ac = [
            self.codes(r::HTBL_LUMA_ACLEN, r::HTBL_LUMA_ACVAL),
            self.codes(r::HTBL_CHROMA_ACLEN, r::HTBL_CHROMA_ACVAL),
        ];
        t
    }

    pub(crate) fn encode(&self, cx: &mut Ctx, second: bool) -> Option<u32> {
        let [input, output] = self.mapped?;
        let src = Surface::new(self, input, second)?;
        let (base, sel, len, first, select) = if second {
            (
                r::SEC_BASE,
                r::SEC_TABLE_SELECT,
                r::SEC_DHT_LEN,
                2,
                r::SEC_SELECT,
            )
        } else {
            (
                r::MAIN_BASE,
                r::MAIN_TABLE_SELECT,
                r::MAIN_DHT_LEN,
                0,
                r::MAIN_SELECT,
            )
        };
        if self.word(sel) != select {
            return None;
        }
        let expected = if src.frame.sampling == Sampling::Gray {
            r::DHT_GRAY_LEN
        } else {
            r::DHT_LEN
        };
        if self.word(len) != expected {
            return None;
        }
        let tables = self.tables(first, 2);
        let addr = u64::from(self.word(base));
        let capacity = output
            .available(addr)?
            .min(self.cfg.max_stream as u64)
            .min(src.frame.scan_bound() + 1024);
        let mut dst = vec![0; capacity as usize];
        let raster = src.read(cx);
        let n = jpeg::encode(src.frame, &tables, &mut dst, |loc, q, k| {
            raster.forward(loc, q, k);
            Ok(())
        })
        .ok()?;
        cx.write(BusAddr(addr), &dst[..n]);
        Some(n as u32)
    }

    // The hardware consumes SOS and the entropy-coded bytes beginning
    // at the *unaligned* programmed address within the initial burst.
    fn stream(&self, cx: &Ctx, input: Mapping) -> Option<Vec<u8>> {
        let base = u64::from(self.word(r::MAIN_BASE));
        let count = u64::from(self.word(r::MAIN_STREAM_SIZE));
        let burst = u64::from(self.cfg.variant.burst());
        let start = base & !(burst - 1);
        let len = count * burst;
        if count == 0 || len > input.available(start)? || len > self.cfg.max_stream as u64 {
            return None;
        }
        let mut buf = vec![0; (len - (base - start)) as usize];
        cx.read(BusAddr(base), &mut buf);
        Some(buf)
    }

    pub(crate) fn decode(&self, cx: &mut Ctx) -> Option<()> {
        let [input, output] = self.mapped?;
        let dst = Surface::new(self, output, false)?;
        let stream = self.stream(cx, input)?;
        let t = self.tables(0, 4);
        let mut f = dst.frame;
        let count = f.active().len();
        let select = self.word(r::MAIN_TABLE_SELECT);
        if select >> 16 != count as u32 {
            return None;
        }
        for (i, c) in f.components[..count].iter_mut().enumerate() {
            c.quant = ((select >> (2 * i)) & 3) as u8;
            if i > 0 || count == 1 {
                c.dc = ((select >> (2 * i + 4)) & 1) as u8;
                c.ac = ((select >> (2 * i + 5)) & 1) as u8;
            }
        }
        if stream.get(..5)? != [0xff, 0xda, 0, (6 + count * 2) as u8, count as u8] {
            return None;
        }
        for (i, c) in f.active().iter().enumerate() {
            if stream.get(5 + i * 2..7 + i * 2)? != [c.id, c.dc << 4 | c.ac] {
                return None;
            }
        }
        let entropy = 8 + count * 2;
        if stream.get(entropy - 3..entropy)? != [0, 63, 0] {
            return None;
        }
        let header = Header {
            frame: f,
            sos: 0,
            entropy,
        };
        let mut raster = dst.blank();
        header
            .decode(stream.as_slice(), &t, |loc, q, k| {
                raster.inverse(loc, q, k);
                Ok(())
            })
            .ok()?;
        dst.write(cx, &raster);
        Some(())
    }
}
