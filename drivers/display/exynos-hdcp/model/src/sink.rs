//! Synthetic sink and repeated-address FIFO.
use dp::hdcp::{legacy as b, modern as r};
use dp_aux::Data;
use dp_aux_model::{Memory, Receiver};
use hw::{Instant, Kind};

/// A target with deterministic public test fields and stage-dependent
/// readiness. All data is artificial.
pub struct Sink {
    /// Sparse DPCD memory for fault injection and inspection.
    pub bytes: Memory,
    /// If set, override the observed BSTATUS or RX_STATUS.
    pub status: Option<u8>,
    /// Number of empty status replies to insert before each ready bit.
    pub delay: usize,
    /// Number of selector bytes consumed by the last legacy exchange.
    pub consumed: usize,
    /// Writes that failed a field or address check.
    pub violations: usize,
    left: usize,
    stored: bool,
    modern: bool,
}
impl Sink {
    /// An HDCP 2 receiver or repeater with up to 31 downstream IDs.
    pub fn modern(devices: Option<u8>) -> Self {
        Self::new(true, devices)
    }
    /// A legacy receiver or repeater with up to 127 downstream IDs.
    pub fn legacy(devices: Option<u8>) -> Self {
        Self::new(false, devices)
    }
    fn new(modern: bool, devices: Option<u8>) -> Self {
        let mut s = Self {
            bytes: Memory::default(),
            status: None,
            delay: 0,
            consumed: 0,
            violations: 0,
            left: 0,
            stored: false,
            modern,
        };
        if modern {
            s.fill(r::CERT_RX, 522, 0x51);
            s.fill(r::RRX, 8, 0x52);
            s.bytes.set(r::RX_CAPS, 2);
            s.bytes
                .set(r::RX_CAPS + 2, if devices.is_some() { 3 } else { 2 });
            s.fill(r::H_PRIME, 32, 0x53);
            s.fill(r::EKH_KM_RD, 16, 0x54);
            s.fill(r::L_PRIME, 32, 0x55);
            if let Some(n) = devices {
                let raw = if n > 31 { 8 } else { 0x200 | u16::from(n) << 4 };
                let [hi, lo] = raw.to_be_bytes();
                s.bytes.set(r::RX_INFO, hi);
                s.bytes.set(r::RX_INFO + 1, lo);
                s.bytes.set(r::SEQ_NUM_V + 2, 1);
                s.fill(r::V_PRIME, 16, 0x56);
                s.fill(r::RECEIVER_ID_LIST, 155, 0x57);
                s.fill(r::M_PRIME, 32, 0x58);
            }
        } else {
            s.bytes.set(b::BCAPS, if devices.is_some() { 3 } else { 1 });
            s.fill(b::BKSV, 5, 0xaa);
            s.bytes.set(b::RI_PRIME, 0x61);
            s.bytes.set(b::RI_PRIME + 1, 0x62);
            if let Some(n) = devices {
                s.bytes.set(b::BINFO, n);
                s.bytes.set(b::BINFO + 1, 1);
                s.fill(b::V_PRIME, 20, 0x63);
                s.fill(b::KSV_FIFO, 15, 0x5a);
            }
        }
        s
    }
    fn fill(&mut self, base: u32, len: u32, value: u8) {
        for p in base..base + len {
            self.bytes.set(p, value);
        }
    }
    /// Publish the synthetic initial DPCD bytes to another receiver model.
    /// A static target advertises the required readiness bits together.
    pub fn seed(&self, mut write: impl FnMut(u32, &[u8])) {
        let (start, end) = if self.modern {
            (r::RTX, r::STREAM_TYPE)
        } else {
            (b::BKSV, b::KSV_FIFO + 14)
        };
        let mut bytes: Vec<_> = (start..=end).map(|p| self.bytes.get(p)).collect();
        if self.modern {
            bytes[(r::RX_STATUS - start) as usize] = self
                .status
                .unwrap_or(6 | self.bytes.get(r::RX_CAPS + 2) & 1);
        } else {
            bytes[(b::BSTATUS - start) as usize] =
                self.status.unwrap_or(2 | self.bytes.get(b::BCAPS) >> 1);
        }
        write(start, &bytes);
    }
    fn status(&mut self, addr: u32, value: u8) {
        self.bytes.set(addr, value);
        self.left = self.delay;
    }
    fn accept(&mut self, addr: u32, data: &[u8]) -> bool {
        match addr {
            b::AN => return data == [0x21; 8],
            b::AKSV if data == [0x55; 5] => {
                self.consumed = 0;
                self.status(b::BSTATUS, 2 | self.bytes.get(b::BCAPS) >> 1);
            }
            r::RTX if data == [0x11; 8] => self.status(r::RX_STATUS, 0),
            r::TX_CAPS => return data == [2, 0, 0],
            r::EKPUB_KM..=0x6929f if data == [0x12; 16] => {
                if addr == r::EKPUB_KM + 112 {
                    self.stored = false;
                    self.status(r::RX_STATUS, 2);
                }
            }
            r::EKH_KM_WR => return data == [0x13; 16],
            r::M if data == [0x14; 16] => {
                self.stored = true;
                self.status(r::RX_STATUS, 2);
            }
            r::RN => return data.len() == 8 && data.iter().all(|&v| v == data[0]),
            r::EDKEY_KS => return data == [0x17; 16],
            r::RIV if data == [0x16; 8] => {
                self.status(r::RX_STATUS, self.bytes.get(r::RX_CAPS + 2) & 1);
            }
            r::STREAM_TYPE => return data == [0],
            r::V if data == [0x18; 16] => self.status(r::RX_STATUS, 0),
            r::SEQ_NUM_M => return data == [0, 0, 2],
            r::K => return data == [0, 1],
            r::STREAM_ID_TYPE => return data == [0, 0],
            _ => return false,
        }
        true
    }
}
impl Receiver for Sink {
    fn command(&mut self, now: Instant, address: u32, data: Data<'_>) -> Result<(), Kind> {
        if let Data::Read(dst) = data {
            if matches!(address, b::BSTATUS | r::RX_STATUS) && dst.len() == 1 {
                if let Some(v) = self.status {
                    dst[0] = v;
                    return Ok(());
                }
                if self.left != 0 {
                    self.left -= 1;
                    dst[0] = 0;
                    return Ok(());
                }
            }
            if address == b::KSV_FIFO {
                let limit = usize::from(self.bytes.get(b::BINFO) & 127) * 5;
                if dst.len() > 15
                    || dst.len() + self.consumed > limit
                    || !dst.len().is_multiple_of(5)
                {
                    return Err(Kind::Invalid);
                }
                self.consumed += dst.len();
            }
            self.bytes.command(now, address, Data::Read(dst))?;
            if address == r::H_PRIME + 16 {
                self.status(r::RX_STATUS, if self.stored { 0 } else { 4 });
            }
            if address == r::EKH_KM_RD {
                self.status(r::RX_STATUS, 0);
            }
            Ok(())
        } else {
            if let Data::Write(src) = data
                && !self.accept(address, src)
            {
                self.violations += 1;
                return Err(Kind::Device);
            }
            self.bytes.command(now, address, data)
        }
    }
}
