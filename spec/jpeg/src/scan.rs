//! Baseline entropy coder. ITU-T T.81 ``F.1, F.2.
//! Predictors are per component and restart intervals count whole MCUs.

use hw::ByteSource;

use crate::{
    Block, Error, Frame, Header, Huffman, Result, Tables,
    markers::{Cursor, EOI},
};

/// Category and low-order amplitude bits. Negative magnitudes use
/// the bitwise complement of the corresponding positive amplitude.
pub(crate) const fn amplitude(value: i16) -> (u8, u16) {
    let magnitude = value.unsigned_abs();
    let n = (u16::BITS - magnitude.leading_zeros()) as u8;
    let mask = ((1u32 << n) - 1) as u16;
    (
        n,
        if value < 0 {
            mask ^ magnitude
        } else {
            magnitude
        },
    )
}

/// Reconstruct a signed amplitude from at most 11 bits.
pub(crate) const fn extend(n: u8, bits: u16) -> i16 {
    if n > 0 && bits < (1 << (n - 1)) {
        (bits as i32 + 1 - (1i32 << n)) as i16
    } else {
        bits.cast_signed()
    }
}

struct Encoder<'a> {
    dst: &'a mut [u8],
    at: usize,
    word: u32,
    bits: u8,
}

impl Encoder<'_> {
    #[inline]
    fn byte(&mut self, value: u8) -> Result<()> {
        *self.dst.get_mut(self.at).ok_or(Error::Space)? = value;
        self.at += 1;
        Ok(())
    }

    #[inline]
    fn put(&mut self, value: u16, n: u8) -> Result<()> {
        // At most seven retained bits and sixteen more from one call.
        self.word = self.word << n | u32::from(value);
        self.bits += n;
        while self.bits >= 8 {
            self.bits -= 8;
            let b = (self.word >> self.bits) as u8;
            self.byte(b)?;
            if b == 0xff {
                self.byte(0)?;
            }
        }
        Ok(())
    }

    fn marker(&mut self, m: u8) -> Result<()> {
        if self.bits != 0 {
            let n = 8 - self.bits;
            self.put((1 << n) - 1, n)?;
        }
        self.byte(0xff)?;
        self.byte(m)
    }

    fn symbol<const N: usize>(&mut self, table: &Huffman<N>, sym: u8) -> Result<()> {
        let (code, n) = table.code(sym)?;
        self.put(code, n)
    }

    fn block(
        &mut self,
        dc: &Huffman<12>,
        ac: &Huffman<162>,
        prev: &mut i16,
        k: &[i16; 64],
    ) -> Result<()> {
        if !(-1024..=1023).contains(&k[0]) {
            return Err(Error::Coefficient);
        }
        let (n, bits) = amplitude(k[0] - *prev);
        *prev = k[0];
        self.symbol(dc, n)?;
        self.put(bits, n)?;
        let mut zeros = 0;
        for &v in &k[1..] {
            if v == 0 {
                zeros += 1;
                continue;
            }
            let (n, bits) = amplitude(v);
            if n > 10 {
                return Err(Error::Coefficient);
            }
            while zeros >= 16 {
                self.symbol(ac, 0xf0)?;
                zeros -= 16;
            }
            self.symbol(ac, zeros << 4 | n)?;
            self.put(bits, n)?;
            zeros = 0;
        }
        if zeros > 0 {
            self.symbol(ac, 0)?;
        }
        Ok(())
    }
}

/// Write one complete baseline JPEG frame. For each block the provider
/// fills a zero-initialized array of quantized coefficients in zigzag
/// order, given the block location and its zigzag-ordered quantizer.
/// Discard partial output on error. [`Frame::header_len`] plus
/// [`Frame::scan_bound`] suffices for any encodable input.
pub fn encode(
    frame: Frame,
    tables: &Tables,
    out: &mut [u8],
    mut provide: impl FnMut(Block, &[u8; 64], &mut [i16; 64]) -> Result<()>,
) -> Result<usize> {
    let header = frame.write_header(tables, out)?;
    let mut enc = Encoder {
        dst: out,
        at: header.entropy,
        word: 0,
        bits: 0,
    };
    let mut prev = [0i16; 3];
    let restart = u32::from(frame.restart);
    for mcu in 0..frame.mcus() {
        if restart != 0 && mcu != 0 && mcu % restart == 0 {
            enc.marker(0xd0 + (((mcu / restart) - 1) & 7) as u8)?;
            prev = [0; 3];
        }
        frame.blocks_in(mcu, |loc, c| {
            let mut coeff = [0i16; 64];
            provide(loc, tables.quantizer(&c)?, &mut coeff)?;
            enc.block(
                tables.dc(&c)?,
                tables.ac(&c)?,
                &mut prev[usize::from(loc.component)],
                &coeff,
            )
        })?;
    }
    enc.marker(EOI)?;
    Ok(enc.at)
}

struct Decoder<'a, S: ?Sized> {
    src: Cursor<'a, S>,
    word: u32,
    bits: u8,
}

impl<S: ByteSource + ?Sized> Decoder<'_, S> {
    #[inline]
    fn take(&mut self, n: u8) -> Result<u16> {
        while self.bits < n {
            let b = self.src.byte()?;
            if b == 0xff && self.src.byte()? != 0 {
                return Err(Error::Scan);
            }
            self.word = self.word << 8 | u32::from(b);
            self.bits += 8;
        }
        self.bits -= n;
        Ok(((self.word >> self.bits) & ((1 << n) - 1)) as u16)
    }

    fn marker(&mut self, expected: u8) -> Result<()> {
        let fill = (1 << self.bits) - 1;
        if self.word & fill != fill {
            return Err(Error::Scan);
        }
        self.bits = 0;
        if self.src.marker()? != expected {
            return Err(if expected == EOI {
                Error::Scan
            } else {
                Error::Restart
            });
        }
        Ok(())
    }

    fn symbol<const N: usize>(&mut self, table: &Huffman<N>) -> Result<u8> {
        let mut index = 0usize;
        let mut code = 0u32;
        for &count in &table.counts {
            code = code << 1 | u32::from(self.take(1)?);
            if code < u32::from(count) {
                return Ok(table.symbols[index + code as usize]);
            }
            code -= u32::from(count);
            index += usize::from(count);
        }
        Err(Error::Scan)
    }

    fn block(&mut self, dc: &Huffman<12>, ac: &Huffman<162>, prev: &mut i16) -> Result<[i16; 64]> {
        let n = self.symbol(dc)?;
        let value = *prev + extend(n, self.take(n)?);
        if !(-1024..=1023).contains(&value) {
            return Err(Error::Coefficient);
        }
        *prev = value;
        let mut coeff = [0; 64];
        coeff[0] = value;
        let mut k = 1;
        while k < 64 {
            match self.symbol(ac)? {
                0 => break,
                0xf0 => {
                    k += 16;
                    if k > 64 {
                        return Err(Error::Scan);
                    }
                }
                sym => {
                    k += usize::from(sym >> 4);
                    if k >= 64 {
                        return Err(Error::Scan);
                    }
                    let n = sym & 15;
                    coeff[k] = extend(n, self.take(n)?);
                    k += 1;
                }
            }
        }
        Ok(coeff)
    }
}

impl Header {
    /// Decode from the entropy offset through EOI, returning the offset
    /// just beyond EOI. Each callback receives the block location, its
    /// quantizer and 64 quantized coefficients, both in zigzag order.
    /// Discard the resulting image if any later check fails.
    pub fn decode<S: ByteSource + ?Sized>(
        &self,
        data: &S,
        tables: &Tables,
        mut consume: impl FnMut(Block, &[u8; 64], &[i16; 64]) -> Result<()>,
    ) -> Result<usize> {
        let frame = self.frame;
        frame.validate(tables)?;
        let mut dec = Decoder {
            src: Cursor {
                data,
                at: self.entropy,
                end: data.len(),
            },
            word: 0,
            bits: 0,
        };
        let mut prev = [0i16; 3];
        let restart = u32::from(frame.restart);
        for mcu in 0..frame.mcus() {
            if restart != 0 && mcu != 0 && mcu % restart == 0 {
                dec.marker(0xd0 + (((mcu / restart) - 1) & 7) as u8)?;
                prev = [0; 3];
            }
            frame.blocks_in(mcu, |loc, c| {
                let coeff = dec.block(
                    tables.dc(&c)?,
                    tables.ac(&c)?,
                    &mut prev[usize::from(loc.component)],
                )?;
                consume(loc, tables.quantizer(&c)?, &coeff)
            })?;
        }
        dec.marker(EOI)?;
        Ok(dec.src.at)
    }
}
