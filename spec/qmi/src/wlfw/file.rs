//! Fragmented board files, temperature-indexed calibration data and XO trim.
//! linux: ath10k_qmi_bdf_dnld_send_sync and ath10k_qmi_send_cal_report_req.
use super::{MAX_CAL, MAX_DATA, boolean, number, put_flag};
use crate::{Builder, Error, Message, ServiceError, ServiceResult, service};

/// One board or calibration data segment. The session owner checks
/// file identity, segment order and accumulated size across datagrams.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fragment<'a> {
    /// File number. For calibration this is a temperature index in 0..5.
    pub file: u32,
    /// Whole file size.
    pub total: u32,
    /// Zero-based fragment index.
    pub segment: u32,
    /// Counted bytes excluding the length prefix.
    pub data: &'a [u8],
    /// Last segment of the file.
    pub last: bool,
}

impl<'a> Fragment<'a> {
    fn check(self) -> ServiceResult<()> {
        if self.data.is_empty()
            || self.data.len() > MAX_DATA
            || self.data.len() > self.total as usize
        {
            return Err(ServiceError::Value(0x13));
        }
        Ok(())
    }
    pub(super) fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        self.check()?;
        w.u32(0x10, self.file)?;
        w.u32(0x11, self.total)?;
        w.u32(0x12, self.segment)?;
        // QMI_DATA_LEN is u16 for MAX_DATA > 255.
        let v = w.reserve(0x13, 2 + self.data.len())?;
        let n = u16::try_from(self.data.len()).map_err(|_| ServiceError::Value(0x13))?;
        v[..2].copy_from_slice(&n.to_le_bytes());
        v[2..].copy_from_slice(self.data);
        w.u8(0x14, u8::from(self.last))?;
        Ok(())
    }
    pub(super) fn decode(msg: Message<'a>) -> ServiceResult<Self> {
        let &[lo, hi, ref data @ ..] = msg.bytes(0x13)? else {
            return Err(Error::Width(0x13).into());
        };
        if usize::from(u16::from_le_bytes([lo, hi])) != data.len() {
            return Err(Error::Width(0x13).into());
        }
        let fragment = Self {
            file: msg.u32(0x10)?,
            total: msg.u32(0x11)?,
            segment: msg.u32(0x12)?,
            data,
            last: boolean(msg, 0x14)?.ok_or(Error::Missing(0x14))?,
        };
        fragment.check()?;
        Ok(fragment)
    }
}

/// Host calibration cache and optional oscillator calibration.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Calibration {
    /// Bit per available temperature index, least significant five bits.
    pub available: u8,
    /// XO trim byte if known.
    pub xo: Option<u8>,
    /// Support for file removal.
    pub removal: Option<bool>,
    /// Aggregate file download size.
    pub download_size: Option<u64>,
}

impl Calibration {
    pub(super) fn encode(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        if self.available >= 1 << MAX_CAL {
            return Err(ServiceError::Value(1));
        }
        let n = self.available.count_ones() as usize;
        let bytes = service::reserve_array(w, 1, MAX_CAL, 4, n)?;
        let mut ids = (0..MAX_CAL).filter(|i| self.available & (1 << i) != 0);
        for (dst, id) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(&mut ids) {
            dst.copy_from_slice(&u32::from(id).to_le_bytes());
        }
        if let Some(xo) = self.xo {
            w.u8(0x10, xo)?;
        }
        put_flag(w, 0x11, self.removal)?;
        if let Some(size) = self.download_size {
            w.u64(0x12, size)?;
        }
        Ok(())
    }
    pub(super) fn decode(msg: Message<'_>) -> ServiceResult<Self> {
        msg.validate(&[1], &[0x10, 0x11, 0x12])?;
        let bytes = service::counted(msg.bytes(1)?, 1, MAX_CAL, 4)?;
        let mut available = 0;
        for id in bytes.as_chunks::<4>().0 {
            let n = u32::from_le_bytes([id[0], id[1], id[2], id[3]]);
            check_cal(n)?;
            if available & (1 << n) != 0 {
                return Err(ServiceError::Value(1));
            }
            available |= 1 << n;
        }
        Ok(Self {
            available,
            xo: number(msg, 0x10, u8::from_le_bytes)?,
            removal: boolean(msg, 0x11)?,
            download_size: number(msg, 0x12, u64::from_le_bytes)?,
        })
    }
}
pub(super) fn check_cal(file: u32) -> ServiceResult<()> {
    if file >= u32::from(MAX_CAL) {
        return Err(ServiceError::Value(1));
    }
    Ok(())
}
