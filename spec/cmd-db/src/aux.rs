//! Auxiliary data formats, one per kind of client.
use crate::{Db, Entry};
use hw::ByteSource;

/// Bus clock manager conversion factors. linux: struct bcm_db.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bcm {
    /// Bandwidth per vote step.
    pub unit: u32,
    /// Data width of the bus in bytes.
    pub width: u16,
    /// Virtual clock domain. Votes in one domain commit together.
    pub vcd: u8,
}
impl Bcm {
    /// Zero factors read as one, as in qcom_icc_bcm_init.
    #[must_use]
    pub const fn decode(b: [u8; 8]) -> Self {
        let unit = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let width = u16::from_le_bytes([b[4], b[5]]);
        Self {
            unit: if unit == 0 { 1 } else { unit },
            width: if width == 0 { 1 } else { width },
            vcd: b[6],
        }
    }
    /// Read the factors of a bus clock manager.
    pub fn read<B: ByteSource>(db: &Db<B>, e: &Entry) -> Option<Self> {
        let mut b = [0; 8];
        (db.read(e, &mut b) == 8).then(|| Self::decode(b))
    }
}

/// Voltage corners of a rail in hardware level order.
/// linux: cmd_db_read_aux_data users rpmh_arc_votes and
/// rpmh_regulator_load_arc_level_mapping. Hardware numbers a rail's
/// corners by their position here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Levels {
    level: [u16; 32],
    used: u8,
}
impl Levels {
    /// linux: RPMH_ARC_MAX_LEVELS, 16 in mainline.
    pub const MAX: usize = 32;
    /// Collect corners. The table is zero-padded: a zero anywhere but in
    /// front ends it. Descending corners are rejected.
    #[must_use]
    pub fn new(corners: &[u16]) -> Option<Self> {
        let mut out = Self {
            level: [0; 32],
            used: 0,
        };
        for (i, &v) in corners.iter().enumerate() {
            if i > 0 && v == 0 {
                break;
            }
            if i >= Self::MAX || i > 0 && v <= out.level[i - 1] {
                return None;
            }
            out.level[i] = v;
            out.used += 1;
        }
        (out.used != 0).then_some(out)
    }
    /// Read the corners of a rail.
    pub fn read<B: ByteSource>(db: &Db<B>, e: &Entry) -> Option<Self> {
        let mut b = [0; 2 * Self::MAX];
        if e.len() > b.len() || e.len() & 1 != 0 {
            return None;
        }
        let n = db.read(e, &mut b) / 2;
        let mut v = [0; Self::MAX];
        for (i, c) in v[..n].iter_mut().enumerate() {
            *c = u16::from_le_bytes([b[2 * i], b[2 * i + 1]]);
        }
        Self::new(&v[..n])
    }
    /// Corners in hardware order.
    #[must_use]
    pub fn corners(&self) -> &[u16] {
        &self.level[..usize::from(self.used)]
    }
    /// Hardware level of the lowest corner that is at least `corner`.
    #[inline]
    #[must_use]
    pub fn at_least(&self, corner: u16) -> Option<u8> {
        self.corners()
            .iter()
            .position(|v| *v >= corner)
            .map(|i| i as u8)
    }
    /// Highest hardware level.
    #[must_use]
    pub const fn top(&self) -> u8 {
        self.used - 1
    }
}
