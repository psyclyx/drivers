//! Synthetic packets entering the decoder. Image payloads are
//! interpreted only for paths whose format requests unpacking.

use crate::CsidModel;
use csi2::{DataType, Lanes, PacketId, Phy, Raw, frame, wire};
use qcom_csid::{Path, Receiver, regs as r};

/// Sensor frame with uniform long-packet lengths and optional corrupt
/// payload checksums. Packet headers use the low two VC bits.
#[derive(Debug, Clone, Copy)]
pub struct Frame<'a> {
    /// First packet's VC and data type.
    pub packet: PacketId,
    /// Frame sequence in the FS short packet.
    pub number: u16,
    /// One long packet per row.
    pub rows: u16,
    /// Concatenated payloads.
    pub bytes: &'a [u8],
    /// QTimer counters at frame start and end.
    pub ticks: [u64; 2],
    /// Received and locally computed checksum for the first long packet.
    pub crc: [u16; 2],
}

/// Model output encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// Payload preserved.
    Packed,
    /// One byte per sample.
    Plain8,
    /// Each right-aligned sample occupies a little-endian u16.
    Plain16,
    /// Pixel path, modeled as a vector of little-endian u16 samples.
    Pixels,
}

/// Forwarded frame. Packed width for opaque packets is in bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Image {
    /// Channel slot selected by the decoder.
    pub cid: u8,
    /// Width after cropping.
    pub width: u32,
    /// Height after cropping.
    pub height: u32,
    /// Output encoding.
    pub format: Output,
    /// No row padding is inserted by the decoder.
    pub bytes: Vec<u8>,
}

fn span(word: u32, limit: usize) -> Option<core::ops::Range<usize>> {
    let left = (word & 0xffff) as usize;
    let end = (word >> 16) as usize + 1;
    (left < end && end <= limit).then_some(left..end)
}
impl CsidModel {
    /// Receive the first selected image in a lane-merged CSI-2 burst.
    /// A disconnected source produces no events. Header and boundary
    /// errors abort the image. Bad payloads are forwarded with CRC status.
    pub fn receive(
        &mut self,
        phy: u8,
        lanes: Lanes,
        id: PacketId,
        bytes: &[u8],
        ticks: [u64; 2],
    ) -> Result<[Option<Image>; 4], frame::Error> {
        if !self.connected(phy, lanes) {
            return Ok(core::array::from_fn(|_| None));
        }
        if id.extension() != 0 {
            self.raise(r::RX_IRQ_STATUS, Receiver::UNMAPPED.0);
            return Err(wire::Error::Channel(id.vc()).into());
        }
        let view = match frame::Frame::inspect(lanes, id, bytes) {
            Ok((decoded, _)) => decoded,
            Err(e) => {
                let flag = match e {
                    frame::Error::Wire(wire::Error::Ecc(_)) => Receiver::ECC,
                    frame::Error::Wire(wire::Error::HeaderCrc | wire::Error::Conflict) => {
                        Receiver::CPHY_CRC
                    }
                    frame::Error::Nested => Receiver::UNBOUNDED,
                    _ => Receiver::UNDERFLOW,
                };
                self.raise(r::RX_IRQ_STATUS, flag.0);
                return Err(e);
            }
        };
        let report = view.report();
        let stats = report.stats;
        let mut payload = vec![0; report.payload_bytes()];
        view.copy(&mut payload)?;
        if stats.repaired > 0 {
            self.raise(r::RX_IRQ_STATUS, Receiver::ECC_WARNING.0);
            self.add(r::RX_ECC, stats.repaired);
        }
        if stats.damaged > 0 {
            self.raise(r::RX_IRQ_STATUS, Receiver::CRC.0);
        }
        // frame() counts FS, FE, primary rows and the first CRC pair.
        self.add(
            r::RX_TOTAL,
            stats.packets.saturating_sub(u32::from(report.rows) + 2),
        );
        self.add(
            r::RX_CRC,
            stats
                .damaged
                .saturating_sub(u32::from(!report.first.valid())),
        );
        let old = self.captured;
        let images = self.frame(Frame {
            packet: id,
            number: report.number,
            rows: report.rows,
            bytes: &payload,
            ticks,
            crc: [report.first.received, report.first.computed],
        });
        if lanes.phy() == Phy::Dphy {
            for (flag, reg, header) in [
                (2, r::RX_LONG, wire::Header::new(id, report.word_count)),
                (
                    4,
                    r::RX_SHORT,
                    wire::Header::new(id.with_type(DataType::FS), report.number),
                ),
            ] {
                if self.captured & !old & flag != 0 {
                    self.set(reg.at(1, 4), u32::from(header.dphy()?[3]));
                }
            }
        }
        Ok(images)
    }

    /// Submit FS, one or more equal-sized payloads, then FE. A malformed
    /// frame raises receiver underflow. Halted paths may still signal SOF.
    #[must_use]
    pub fn frame(&mut self, f: Frame<'_>) -> [Option<Image>; 4] {
        let mut result = core::array::from_fn(|_| None);
        if !self.presence.is_present() || self.word(r::RX_CFG1) & 1 == 0 {
            return result;
        }
        let rows = usize::from(f.rows);
        if f.packet.extension() != 0
            || f.packet.dt().short()
            || rows == 0
            || f.bytes.is_empty()
            || !f.bytes.len().is_multiple_of(rows)
            || f.bytes.len() / rows > 65535
        {
            self.raise(r::RX_IRQ_STATUS, 1 << 23);
            return result;
        }
        let row = f.bytes.len() / rows;
        self.add(r::RX_TOTAL, u32::from(f.rows) + 2);
        self.capture(f, row as u32);
        if f.crc[0] != f.crc[1] {
            self.add(r::RX_CRC, 1);
            self.raise(r::RX_IRQ_STATUS, 1 << 19);
        }
        let mut mapped = false;
        for p in Path::ALL {
            let cfg = self.word(p.reg(r::PATH_CFG0));
            if cfg >> 31 == 0 || (cfg >> 16) as u8 != f.packet.di() {
                continue;
            }
            mapped = true;
            self.raise(p.irq(r::PATH_IRQ_STATUS), (1 << 12) | (1 << 9));
            if !self.running(p) {
                continue;
            }
            let Some(image) = self.image(p, cfg, f, row) else {
                self.raise(
                    p.irq(r::PATH_IRQ_STATUS),
                    if p == Path::Ipp { 1 << 15 } else { 1 << 18 },
                );
                continue;
            };
            self.stamp(p, f.ticks);
            let i = p as usize;
            if p != Path::Ipp {
                let reg = if self.ping[i] {
                    r::RDI_BYTES_PING
                } else {
                    r::RDI_BYTES_PONG
                };
                self.set(reg.at(i - 1, 0x100), image.bytes.len() as u32);
                self.ping[i] = !self.ping[i];
            }
            result[i] = Some(image);
        }
        if !mapped {
            self.raise(r::RX_IRQ_STATUS, 1 << 22);
            self.set(r::RX_UNMAPPED, u32::from(f.packet.di()) << 16 | row as u32);
        }
        result
    }

    fn capture(&mut self, f: Frame<'_>, row: u32) {
        let v = self.word(r::RX_CAPTURE_CTRL);
        let header = (u32::from(f.packet.di()) << 16) | row;
        if v & 1 != 0 && (v >> 4) as u8 == f.packet.di() && self.captured & 2 == 0 {
            self.set(r::RX_LONG, header);
            self.set(
                r::RX_LONG.at(2, 4),
                u32::from(f.crc[0]) | u32::from(f.crc[1]) << 16,
            );
            self.captured |= 2;
            self.raise(r::RX_IRQ_STATUS, 1 << 8);
        }
        if v & 2 != 0 && (v >> 12) & 3 == u32::from(f.packet.vc()) && self.captured & 4 == 0 {
            self.set(
                r::RX_SHORT,
                u32::from(f.packet.vc()) << 22 | u32::from(f.number),
            );
            self.captured |= 4;
            self.raise(r::RX_IRQ_STATUS, 1 << 9);
        }
        if v & 4 != 0 && (v >> 14) as u8 == f.packet.di() && self.captured & 8 == 0 {
            self.set(r::RX_CPHY, header);
            self.captured |= 8;
            self.raise(r::RX_IRQ_STATUS, 1 << 10);
        }
    }

    fn stamp(&mut self, p: Path, ticks: [u64; 2]) {
        for (base, value) in [(r::PATH_SOF_LO, ticks[0]), (r::PATH_EOF_LO, ticks[1])] {
            let low = p.reg(base);
            for i in 0..2 {
                self.set(low.at(i + 2, 4), self.word(low.at(i, 4)));
            }
            self.set(low, value as u32);
            self.set(low.at(1, 4), (value >> 32) as u32);
        }
    }

    fn image(&self, path: Path, cfg: u32, input: Frame<'_>, row: usize) -> Option<Image> {
        let cid = ((cfg >> 27) & 3) as u8;
        let decode = (cfg >> 12) & 15;
        if decode == 15 {
            let width = if let Some(raw) = input.packet.dt().raw() {
                let (pixels_per_group, bytes_per_group) = raw.group();
                (row / usize::from(bytes_per_group)) * usize::from(pixels_per_group)
            } else {
                row
            };
            return Some(Image {
                cid,
                width: width as u32,
                height: u32::from(input.rows),
                format: Output::Packed,
                bytes: input.bytes.to_vec(),
            });
        }
        let raw = match decode {
            0 => Raw::Bits6,
            1 => Raw::Bits8,
            2 => Raw::Bits10,
            3 => Raw::Bits12,
            4 => Raw::Bits14,
            5 => Raw::Bits16,
            _ => return None,
        };
        let (pixels_per_group, bytes_per_group) = raw.group();
        if !row.is_multiple_of(usize::from(bytes_per_group)) {
            return None;
        }
        let cols = row / usize::from(bytes_per_group) * usize::from(pixels_per_group);
        let rows = usize::from(input.rows);
        let columns = if cfg & (1 << 5) != 0 {
            span(self.word(r::IPP_HCROP), cols)?
        } else {
            0..cols
        };
        let lines = if cfg & (1 << 6) != 0 {
            span(self.word(r::IPP_VCROP), rows)?
        } else {
            0..rows
        };
        let format = if path == Path::Ipp {
            Output::Pixels
        } else if cfg & (1 << 10) != 0 {
            Output::Plain16
        } else {
            Output::Plain8
        };
        let mut bytes = Vec::new();
        let mut line = vec![0u16; cols];
        for i in lines.clone() {
            let src = &input.bytes[i * row..(i + 1) * row];
            raw.unpack_wire(src, &mut line).ok()?;
            for &value in &line[columns.clone()] {
                if format == Output::Plain8 {
                    bytes.push(value as u8);
                } else {
                    bytes.extend_from_slice(&value.to_le_bytes());
                }
            }
        }
        Some(Image {
            cid,
            width: columns.len() as u32,
            height: lines.len() as u32,
            format,
            bytes,
        })
    }
}
