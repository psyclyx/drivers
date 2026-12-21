//! QG SDAM shutdown record. linux: qg-sdam.c, qg_store_soc_params.
use crate::{Error, Fault, Invalid, Result, error::bus, wire};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};

const VALID: u8 = 0x46;
const SOC: u8 = 0x47;
const OCV: u8 = 0x4c;
const TIME: u8 = 0x54;
const FLASH: u8 = 0x84;
/// Retained values from the last shutdown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record {
    /// Integer SOC percentage.
    pub percent: u8,
    /// Signed battery temperature in tenths of a degree Celsius.
    pub temperature: i16,
    /// Internal resistance in milliohms.
    pub resistance: u16,
    /// Open-circuit voltage in microvolts.
    pub ocv: u32,
    /// Signed current in microamps.
    pub current: i32,
    /// RTC seconds at shutdown.
    pub seconds: u32,
}
impl Record {
    /// Reject stale records and clock rollback.
    pub const fn recent(self, now: u32, limit: u32) -> bool {
        now >= self.seconds && now - self.seconds <= limit
    }
}
/// QG-compatible retained memory. Assign the complete page exclusively
/// and verify pack identity before using any previous record.
pub struct Storage(Peripheral);
impl Storage {
    /// Attach without accessing the device.
    pub const fn new(page: Peripheral) -> Self {
        Self(page)
    }
    /// Read the separate raw S7 boot value cached by firmware.
    pub async fn boot_voltage<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        let mut bytes = [0; 2];
        self.0.read(b, h, 0xbc, &mut bytes).await.map_err(bus)?;
        let raw = u16::from_le_bytes(bytes);
        if raw == 0x8000 {
            return Err(Error::Device(Fault::Sample));
        }
        Ok(wire::voltage(raw))
    }
    /// Invalidate the retained data without erasing cycle counters.
    pub async fn invalidate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.write(b, h, VALID, &[0]).await
    }
    /// Invalidate before updating and set VALID last. A partial transfer
    /// never advertises a new record as complete.
    pub async fn store<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: Record,
    ) -> Result<()> {
        if r.percent > 100 || r.ocv / 20_000 > 255 {
            return Err(Error::Invalid(Invalid::Soc));
        }
        let [t0, t1] = r.temperature.to_le_bytes();
        let [lo, hi] = r.resistance.to_le_bytes();
        let mut pair = [0; 8];
        pair[..4].copy_from_slice(&r.ocv.to_le_bytes());
        pair[4..].copy_from_slice(&r.current.to_le_bytes());
        self.invalidate(b, h).await?;
        self.write(b, h, SOC, &[r.percent, t0, t1, lo, hi]).await?;
        self.write(b, h, OCV, &pair).await?;
        self.write(b, h, TIME, &r.seconds.to_le_bytes()).await?;
        self.write(b, h, FLASH, &[(r.ocv / 20_000) as u8]).await?;
        self.write(b, h, VALID, &[1]).await
    }
    /// Return None for an invalidated or absent record.
    pub async fn load<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Record>> {
        let mut meta = [0; 6];
        self.0.read(b, h, VALID, &mut meta).await.map_err(bus)?;
        let [valid, percent, t0, t1, r0, r1] = meta;
        if valid != 1 {
            return Ok(None);
        }
        let mut pair = [0; 8];
        self.0.read(b, h, OCV, &mut pair).await.map_err(bus)?;
        let [v0, v1, v2, v3, i0, i1, i2, i3] = pair;
        let ocv = u32::from_le_bytes([v0, v1, v2, v3]);
        if percent > 100 || ocv / 20_000 > 255 {
            return Err(Error::Device(Fault::Record));
        }
        let mut time = [0; 4];
        self.0.read(b, h, TIME, &mut time).await.map_err(bus)?;
        Ok(Some(Record {
            percent,
            temperature: i16::from_le_bytes([t0, t1]),
            resistance: u16::from_le_bytes([r0, r1]),
            current: i32::from_le_bytes([i0, i1, i2, i3]),
            ocv,
            seconds: u32::from_le_bytes(time),
        }))
    }
}

const CYCLES: u8 = 0x58;
const MAGIC: u8 = 0x80;
const SIGNATURE: u32 = 0x1234_5678;
const INCOMPLETE: u32 = !SIGNATURE;
const END: u8 = 0xa4;
/// Marker left by qg_sanitize_sdam and pack updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Marker {
    /// No initialization recorded.
    Blank,
    /// History is committed with the QG signature.
    Ready,
    /// Unexpected marker, which can include a canceled update.
    Invalid(u32),
}
/// Retained learning parameters in QG SDAM byte order. Use
/// [`crate::learning`] or a host algorithm. Verify that the data
/// belongs to the current pack before use.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct History {
    /// Eight state-of-charge buckets.
    pub cycles: [u16; 8],
    /// Whole positive mAh, or zero before learning.
    pub learned_mah: u16,
    /// Charge and discharge ESR deltas, respectively.
    pub delta: [i32; 2],
    /// Charge and discharge ESR scale factors. Zero means absent.
    pub scale: [u16; 2],
    /// Battery age profile index.
    pub age: u8,
}
impl History {
    /// Convert to the signed 16-bit capacity representation used by QG.
    /// Reject unrepresentable scales and a negative encoded capacity.
    pub fn encode(self) -> Result<[u8; 31]> {
        if self.learned_mah > i16::MAX as u16
            || self
                .scale
                .iter()
                .any(|&v| v != 0 && !(5000..=20_000).contains(&v))
        {
            return Err(Invalid::History.into());
        }
        let mut out = [0; 31];
        for (slot, code) in out[..16].as_chunks_mut::<2>().0.iter_mut().zip(self.cycles) {
            slot.copy_from_slice(&code.to_le_bytes());
        }
        out[16..18].copy_from_slice(&self.learned_mah.to_le_bytes());
        out[18..22].copy_from_slice(&self.delta[0].to_le_bytes());
        out[22..26].copy_from_slice(&self.delta[1].to_le_bytes());
        out[26..28].copy_from_slice(&self.scale[0].to_le_bytes());
        out[28..30].copy_from_slice(&self.scale[1].to_le_bytes());
        out[30] = self.age;
        Ok(out)
    }
    /// Decode and check the retained learning data.
    pub fn decode(bytes: [u8; 31]) -> Result<Self> {
        let word = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        let delta =
            |i: usize| i32::from_le_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]);
        let data = Self {
            cycles: core::array::from_fn(|i| word(2 * i)),
            learned_mah: word(16),
            delta: [delta(18), delta(22)],
            scale: [word(26), word(28)],
            age: bytes[30],
        };
        data.encode().map_err(|_| Fault::Record)?;
        Ok(data)
    }
}
impl Storage {
    /// Read the QG signature. There is no implicit format or erasure.
    pub async fn marker<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Marker> {
        let mut data = [0; 4];
        self.0.read(b, h, MAGIC, &mut data).await.map_err(bus)?;
        Ok(match u32::from_le_bytes(data) {
            0 => Marker::Blank,
            SIGNATURE => Marker::Ready,
            value => Marker::Invalid(value),
        })
    }
    async fn write<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        slice: &[u8],
    ) -> Result<()> {
        let mut verify = [0; 8];
        let actual = verify.get_mut(..slice.len()).ok_or(Invalid::History)?;
        self.0.write(b, h, reg, slice).await.map_err(bus)?;
        self.0.read(b, h, reg, actual).await.map_err(bus)?;
        if actual != slice {
            return Err(Fault::Readback(reg).into());
        }
        Ok(())
    }
    /// Clear the QG-owned pack region following removal or on a new
    /// pack. Leave firmware's separate PBS boot voltage untouched.
    /// linux: qg_handle_battery_removal and qg_sanitize_sdam.
    pub async fn clear_pack<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.invalidate(b, h).await?;
        self.write(b, h, MAGIC, &u32::MAX.to_le_bytes()).await?;
        for (mut start, end) in [(SOC, MAGIC), (FLASH, END)] {
            while start < end {
                let len = (end - start).min(8);
                self.write(b, h, start, &[0; 8][..usize::from(len)]).await?;
                start += len;
            }
        }
        self.write(b, h, MAGIC, &SIGNATURE.to_le_bytes()).await
    }
    /// Read the committed cycle, capacity, ESR and age fields. An invalid
    /// signature must be resolved before use.
    pub async fn history<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<History> {
        if self.marker(b, h).await? != Marker::Ready {
            return Err(Fault::Record.into());
        }
        let mut data = [0; 31];
        for (n, slice) in data.chunks_mut(8).enumerate() {
            self.0
                .read(b, h, CYCLES + 8 * n as u8, slice)
                .await
                .map_err(bus)?;
        }
        History::decode(data)
    }
    /// Replace all learning fields in an initialized region. A failed
    /// or canceled write invalidates the marker before any field changes.
    /// Retry after recovery, preserving the caller's complete record.
    pub async fn store_history<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        data: History,
    ) -> Result<()> {
        let bytes = data.encode()?;
        match self.marker(b, h).await? {
            Marker::Ready | Marker::Invalid(INCOMPLETE) => {}
            _ => return Err(Invalid::History.into()),
        }
        self.write(b, h, MAGIC, &INCOMPLETE.to_le_bytes()).await?;
        for (n, slice) in bytes.chunks(8).enumerate() {
            let reg = CYCLES + 8 * n as u8;
            self.write(b, h, reg, slice).await?;
        }
        self.write(b, h, MAGIC, &SIGNATURE.to_le_bytes()).await
    }
}
