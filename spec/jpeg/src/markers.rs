//! Marker segments and table definitions. ITU-T T.81 ``B.1, B.2.
//! A segment cursor is clipped before interpreting any payload bytes.

use hw::ByteSource;

use crate::{Error, Frame, Huffman, Result, Sampling, Tables};

const SOI: u8 = 0xd8;
pub(crate) const EOI: u8 = 0xd9;
const SOF0: u8 = 0xc0;
const SOS: u8 = 0xda;
const DQT: u8 = 0xdb;
const DHT: u8 = 0xc4;
const DRI: u8 = 0xdd;

/// Decoded header positions relative to SOI.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Header {
    /// Dimensions, sampling and referenced table slots.
    pub frame: Frame,
    /// First 0xff byte of the SOS marker, excluding marker fill.
    pub sos: usize,
    /// First entropy-coded byte after the SOS segment.
    pub entropy: usize,
}

pub(crate) struct Cursor<'a, S: ?Sized> {
    pub(crate) data: &'a S,
    pub(crate) at: usize,
    pub(crate) end: usize,
}

impl<S: ByteSource + ?Sized> Cursor<'_, S> {
    pub(crate) fn byte(&mut self) -> Result<u8> {
        if self.at >= self.end {
            return Err(Error::Incomplete);
        }
        let value = self.data.u8_at(self.at);
        self.at += 1;
        Ok(value)
    }

    fn read(&mut self, b: &mut [u8]) -> Result<()> {
        if b.len() > self.end - self.at {
            return Err(Error::Incomplete);
        }
        self.data.read_into(self.at, b);
        self.at += b.len();
        Ok(())
    }

    fn word(&mut self) -> Result<u16> {
        Ok(u16::from_be_bytes([self.byte()?, self.byte()?]))
    }

    pub(crate) fn marker(&mut self) -> Result<u8> {
        if self.byte()? != 0xff {
            return Err(Error::Marker);
        }
        loop {
            match self.byte()? {
                0xff => (),
                0 => return Err(Error::Marker),
                m => return Ok(m),
            }
        }
    }

    fn segment(&mut self) -> Result<Cursor<'_, S>> {
        let len = usize::from(self.word()?)
            .checked_sub(2)
            .ok_or(Error::Marker)?;
        if len > self.end - self.at {
            return Err(Error::Incomplete);
        }
        let at = self.at;
        self.at += len;
        Ok(Cursor {
            data: self.data,
            at,
            end: self.at,
        })
    }

    fn huffman<const N: usize>(&mut self) -> Result<Huffman<N>> {
        let mut table = Huffman {
            counts: [0; 16],
            symbols: [0; N],
        };
        self.read(&mut table.counts)?;
        let n = table.len();
        if n > N {
            return Err(Error::Table);
        }
        self.read(&mut table.symbols[..n])?;
        table.validate()?;
        Ok(table)
    }

    fn definitions(&mut self, marker: u8, t: &mut Tables) -> Result<()> {
        if self.at == self.end {
            return Err(Error::Table);
        }
        while self.at < self.end {
            let info = self.byte()?;
            let id = usize::from(info & 15);
            match (marker, info) {
                (DQT, 0..=3) => {
                    let mut q = [0; 64];
                    self.read(&mut q)?;
                    if q.contains(&0) {
                        return Err(Error::Table);
                    }
                    t.quant[id] = Some(q);
                }
                (DHT, 0..=1) => t.dc[id] = Some(self.huffman()?),
                (DHT, 0x10..=0x11) => t.ac[id] = Some(self.huffman()?),
                _ => return Err(Error::Table),
            }
        }
        Ok(())
    }

    fn frame(&mut self) -> Result<Frame> {
        if self.byte()? != 8 {
            return Err(Error::Unsupported);
        }
        let height = self.word()?;
        let width = self.word()?;
        let n = usize::from(self.byte()?);
        if n != 1 && n != 3 {
            return Err(Error::Unsupported);
        }
        let mut f = Frame::new(width, height, Sampling::Gray);
        for (i, c) in f.components[..n].iter_mut().enumerate() {
            c.id = self.byte()?;
            let factors = self.byte()?;
            if i == 0 {
                f.sampling = Sampling::from_factors(n, factors).ok_or(Error::Unsupported)?;
            } else if factors != 0x11 {
                return Err(Error::Unsupported);
            }
            c.quant = self.byte()?;
        }
        Ok(f)
    }

    fn scan(&mut self, f: &mut Frame) -> Result<()> {
        let n = usize::from(self.byte()?);
        if n != f.sampling.components() {
            return Err(Error::Unsupported);
        }
        for c in &mut f.components[..n] {
            if self.byte()? != c.id {
                return Err(Error::Unsupported);
            }
            let table = self.byte()?;
            c.dc = table >> 4;
            c.ac = table & 15;
        }
        if [self.byte()?, self.byte()?, self.byte()?] != [0, 63, 0] {
            return Err(Error::Unsupported);
        }
        Ok(())
    }
}

/// Parse the first baseline frame through its SOS segment. The caller's
/// table store is cleared first. Discard its partial contents on error.
/// APPn and COM payloads are skipped by length without inspecting them.
/// The input must stay stable for this operation.
pub fn parse<S: ByteSource + ?Sized>(data: &S, tables: &mut Tables) -> Result<Header> {
    *tables = Tables::new();
    let mut cur = Cursor {
        data,
        at: 0,
        end: data.len(),
    };
    if cur.word()? != u16::from_be_bytes([0xff, SOI]) {
        return Err(Error::Marker);
    }
    let mut frame = None;
    let mut restart = 0;
    loop {
        let m = cur.marker()?;
        let sos = cur.at - 2;
        if matches!(m, SOI | EOI | 0xd0..=0xd7 | 1) {
            return Err(Error::Marker);
        }
        let mut seg = cur.segment()?;
        match m {
            DQT | DHT => seg.definitions(m, tables)?,
            DRI => restart = seg.word()?,
            SOF0 => {
                if frame.replace(seg.frame()?).is_some() {
                    return Err(Error::Marker);
                }
            }
            SOS => {
                let mut f = frame.ok_or(Error::Marker)?;
                seg.scan(&mut f)?;
                if seg.at != seg.end {
                    return Err(Error::Marker);
                }
                f.restart = restart;
                f.validate(tables)?;
                return Ok(Header {
                    frame: f,
                    sos,
                    entropy: cur.at,
                });
            }
            0xe0..=0xef | 0xfe => continue,
            _ => return Err(Error::Unsupported),
        }
        if seg.at != seg.end {
            return Err(Error::Marker);
        }
    }
}

impl Header {
    /// Count scan bytes, checking byte stuffing, restart count and
    /// numbering, then return the offset just beyond EOI. Trailing data
    /// is allowed. This inexpensive structural check does not decode
    /// symbols or verify the exact MCU positions of restarts.
    pub fn check_scan<S: ByteSource + ?Sized>(&self, data: &S) -> Result<usize> {
        let mut cur = Cursor {
            data,
            at: self.entropy,
            end: data.len(),
        };
        let expected = self.frame.restarts();
        let mut restarts = 0;
        let mut nonempty = false;
        loop {
            if cur.byte()? != 0xff {
                nonempty = true;
                continue;
            }
            let mut m = cur.byte()?;
            if m == 0 {
                nonempty = true;
                continue;
            }
            while m == 0xff {
                m = cur.byte()?;
            }
            if !nonempty {
                return Err(Error::Scan);
            }
            match m {
                EOI => {
                    return if restarts == expected {
                        Ok(cur.at)
                    } else {
                        Err(Error::Restart)
                    };
                }
                0xd0..=0xd7 => {
                    if restarts == expected || m != 0xd0 + (restarts & 7) as u8 {
                        return Err(Error::Restart);
                    }
                    restarts += 1;
                    nonempty = false;
                }
                _ => return Err(Error::Scan),
            }
        }
    }
}

struct Writer<'a> {
    out: &'a mut [u8],
    at: usize,
}

impl Writer<'_> {
    fn put(&mut self, data: &[u8]) {
        self.out[self.at..self.at + data.len()].copy_from_slice(data);
        self.at += data.len();
    }
    fn segment(&mut self, marker: u8, payload: usize) {
        self.put(&[0xff, marker]);
        self.put(&((payload + 2) as u16).to_be_bytes());
    }
    fn codes<const N: usize>(&mut self, info: u8, t: &Huffman<N>) {
        self.put(&[info]);
        self.put(&t.counts);
        self.put(&t.symbols[..t.len()]);
    }
}

struct Plan {
    quant: [bool; 4],
    dc: [bool; 2],
    ac: [bool; 2],
    qlen: usize,
    hlen: usize,
    len: usize,
}

impl Frame {
    fn plan(&self, t: &Tables) -> Result<Plan> {
        self.validate(t)?;
        let mut p = Plan {
            quant: [false; 4],
            dc: [false; 2],
            ac: [false; 2],
            qlen: 0,
            hlen: 0,
            len: 0,
        };
        for c in self.active() {
            if !core::mem::replace(&mut p.quant[usize::from(c.quant)], true) {
                p.qlen += 65;
            }
            if !core::mem::replace(&mut p.dc[usize::from(c.dc)], true) {
                p.hlen += 17 + t.dc(c)?.len();
            }
            if !core::mem::replace(&mut p.ac[usize::from(c.ac)], true) {
                p.hlen += 17 + t.ac(c)?.len();
            }
        }
        let n = self.sampling.components();
        p.len = 2
            + (4 + p.qlen)
            + (10 + 3 * n)
            + (4 + p.hlen)
            + (8 + 2 * n)
            + if self.restart == 0 { 0 } else { 6 };
        Ok(p)
    }

    /// Exact size of the header generated by [`Self::write_header`].
    pub fn header_len(&self, tables: &Tables) -> Result<usize> {
        Ok(self.plan(tables)?.len)
    }

    /// Write SOI, referenced tables, SOF0, optional DRI and SOS. Every
    /// field and the destination length is checked before the first byte.
    pub fn write_header(&self, t: &Tables, out: &mut [u8]) -> Result<Header> {
        let p = self.plan(t)?;
        if out.len() < p.len {
            return Err(Error::Space);
        }
        let mut w = Writer { out, at: 0 };
        w.put(&[0xff, SOI]);
        w.segment(DQT, p.qlen);
        for (i, q) in t.quant.iter().enumerate() {
            if p.quant[i] {
                w.put(&[i as u8]);
                w.put(q.as_ref().ok_or(Error::Table)?);
            }
        }
        let n = self.sampling.components();
        w.segment(SOF0, 6 + 3 * n);
        w.put(&[8]);
        w.put(&self.height.to_be_bytes());
        w.put(&self.width.to_be_bytes());
        w.put(&[n as u8]);
        for (i, c) in self.active().iter().enumerate() {
            w.put(&[
                c.id,
                if i == 0 { self.sampling.packed() } else { 0x11 },
                c.quant,
            ]);
        }
        w.segment(DHT, p.hlen);
        for i in 0..2 {
            if p.dc[i] {
                w.codes(i as u8, t.dc[i].as_ref().ok_or(Error::Table)?);
            }
            if p.ac[i] {
                w.codes(0x10 | i as u8, t.ac[i].as_ref().ok_or(Error::Table)?);
            }
        }
        if self.restart != 0 {
            w.segment(DRI, 2);
            w.put(&self.restart.to_be_bytes());
        }
        let sos = w.at;
        w.segment(SOS, 4 + 2 * n);
        w.put(&[n as u8]);
        for c in self.active() {
            w.put(&[c.id, c.dc << 4 | c.ac]);
        }
        w.put(&[0, 63, 0]);
        debug_assert_eq!(w.at, p.len);
        Ok(Header {
            frame: *self,
            sos,
            entropy: w.at,
        })
    }
}
