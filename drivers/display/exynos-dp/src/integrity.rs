//! Protected CRC access and link cipher controls.
//!
//! Authentication runs in the caller. This interface does not provision
//! keys, evaluate rights, perform revocation checks or open secure memory.
//! linux: `cal_9865/dp_reg.c` dp_hw_set_hdcp*, dp_crc_*.
use crate::{
    Controller, Error, Fault, Invalid, Result, State,
    ctrl::{change, data, read},
    regs as r,
};
use hw::{Mmio, Reg, error::BusError};

/// Cipher selected by the authentication owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cipher {
    /// Legacy HDCP 1.3.
    Hdcp13,
    /// HDCP 2.2 with secure session management.
    Hdcp22,
}
/// Access to CRC registers through the system monitor. Offsets are
/// relative to LINK. The monitor owner translates them to its ABI.
pub trait Monitor {
    /// Read a protected CRC register, or None on denial.
    fn read(&mut self, offset: usize) -> Option<u32>;
    /// Write a protected CRC register, returning true on success.
    fn write(&mut self, offset: usize, value: u32) -> bool;
    /// Error from the most recent failed access, including a lost
    /// conduit if the provider can distinguish it from a denial.
    fn failure(&self) -> Error {
        Fault::Monitor.into()
    }
}

// linux: cal_9865/dp_reg.c dp_smc_read, dp_smc_write.
// The service accepts a physical register address in W1.
const CRC: smccc::Function = smccc::Function::parse(0x8200_2070).unwrap();

pub(crate) fn address(base: u64, offset: usize, write: bool) -> Option<u32> {
    let control = offset == r::IF_CRC.offset || offset == r::SEC_CRC.offset;
    let rgb = !write && (r::SEC_CRC_RGB.offset..=r::SEC_CRC_RGB.at(2, 4).offset).contains(&offset);
    if !(control || rgb) || !offset.is_multiple_of(4) || !base.is_multiple_of(4) {
        return None;
    }
    u32::try_from(base)
        .ok()?
        .checked_add(u32::try_from(offset).ok()?)
}

/// CRC register adapter for `SMC_DRM_DPU_CRC_SEC`. Only the two
/// control words and three read-only secondary results are accessible.
pub struct Protected<'a, S: ?Sized> {
    monitor: &'a mut S,
    base: u64,
    error: Error,
}
impl<'a, S: smccc::Monitor + ?Sized> Protected<'a, S> {
    /// Bind a monitor and the physical LINK aperture. All five
    /// register addresses must fit the secure service's 32-bit ABI.
    pub fn new(monitor: &'a mut S, base: u64) -> Result<Self> {
        address(base, r::IF_CRC.offset, true).ok_or(Invalid::CrcAddress)?;
        Ok(Self {
            monitor,
            base,
            error: Fault::Monitor.into(),
        })
    }
    fn invoke(&mut self, offset: usize, write: Option<u32>) -> Result<u32> {
        let phys = address(self.base, offset, write.is_some()).ok_or(Invalid::CrcAddress)?;
        let regs = CRC.frame([
            u64::from(phys),
            u64::from(write.is_some()),
            u64::from(write.unwrap_or(0)),
            0,
            0,
            0,
            0,
        ]);
        let reply = self.monitor.invoke(regs).map_err(|e| match e.bus_kind() {
            hw::Kind::Gone => Error::Gone,
            k => Fault::Conduit(k).into(),
        })?;
        if CRC.width().word(reply[0]) != 0 {
            return Err(Fault::Monitor.into());
        }
        Ok(reply[1] as u32)
    }
}
impl<S: smccc::Monitor + ?Sized> Monitor for Protected<'_, S> {
    fn read(&mut self, offset: usize) -> Option<u32> {
        self.invoke(offset, None).map_err(|e| self.error = e).ok()
    }
    fn write(&mut self, offset: usize, value: u32) -> bool {
        self.invoke(offset, Some(value))
            .map_err(|e| self.error = e)
            .is_ok()
    }
    fn failure(&self) -> Error {
        self.error
    }
}
fn update<T>(s: &mut impl Monitor, reg: Reg<T>, mask: u32, v: u32) -> Result<()> {
    let old = s.read(reg.offset).ok_or_else(|| s.failure())?;
    if s.write(reg.offset, (old & !mask) | (v & mask)) {
        Ok(())
    } else {
        Err(s.failure())
    }
}
fn pair(m: &impl Mmio, reg: Reg<u32>) -> Result<[u8; 8]> {
    let mut bytes = [0; 8];
    bytes[..4].copy_from_slice(&data(m, reg)?.to_le_bytes());
    bytes[4..].copy_from_slice(&data(m, reg.at(1, 4))?.to_le_bytes());
    Ok(bytes)
}
impl<M: Mmio> Controller<M> {
    /// Enable or disable interface and secondary CRC comparison. Retry
    /// disable if either monitor request failed.
    pub fn enable_crc(&mut self, s: &mut impl Monitor, on: bool) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let v = u32::from(on);
        update(s, r::IF_CRC, 0x11, v * 0x11)?;
        update(s, r::SEC_CRC, 1, v)
    }
    /// Restart both CRC accumulators.
    pub fn reset_crc(&mut self, s: &mut impl Monitor) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        update(s, r::IF_CRC, 1 << 13, 1 << 13)?;
        update(s, r::SEC_CRC, 6, 6)
    }
    /// Read the three secondary CRC results in RGB order.
    pub fn crc(&self, s: &mut impl Monitor) -> Result<[u16; 3]> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let mut values = [0; 3];
        for (i, v) in values.iter_mut().enumerate() {
            let raw = s
                .read(r::SEC_CRC_RGB.at(i, 4).offset)
                .ok_or_else(|| s.failure())?;
            let [a, b, _, _] = raw.to_le_bytes();
            *v = u16::from_le_bytes([a, b]);
        }
        Ok(values)
    }
    /// Start cipher authentication with encryption disabled. Pair with
    /// [`Self::end_cipher`] even after partial setup failure.
    pub fn begin_cipher(&mut self, cipher: Cipher) -> Result<()> {
        if self.state != State::Running || self.cipher.is_some() {
            return Err(Invalid::State.into());
        }
        let m = &self.m;
        self.cipher = Some(cipher);
        match cipher {
            Cipher::Hdcp13 => {
                change(m, r::HPD, |v| {
                    v.with(r::Hotplug::FORCE_EN, 1)
                        .with(r::Hotplug::FORCE, 1)
                        .with(r::Hotplug::HOST, 1)
                })?;
                change(m, r::COMMON_FUNCTION, |v| v.with(r::Common::HDCP13, 1))?;
            }
            Cipher::Hdcp22 => {
                change(m, r::HDCP22_ENABLE, |v| v | 1)?;
                change(m, r::COMMON_FUNCTION, |v| v.with(r::Common::HDCP22, 1))?;
            }
        }
        self.encrypt(false)
    }
    /// Apply the authentication owner's encryption decision. Enable
    /// only after authentication and protected session setup complete.
    pub fn encrypt(&mut self, on: bool) -> Result<()> {
        let m = &self.m;
        let v = u32::from(on);
        match self.cipher.ok_or(Invalid::State)? {
            Cipher::Hdcp13 => change(m, r::HDCP13_CONTROL, |x| {
                x.with(r::Cipher::AUTH_OK, v).with(r::Cipher::ENCRYPT, v)
            }),
            Cipher::Hdcp22 => change(m, r::HDCP22_CONTROL, |x| x.with(r::Cipher2::ENCRYPT, v)),
        }
    }
    /// Disable encryption and release the active cipher.
    pub fn end_cipher(&mut self) -> Result<()> {
        self.encrypt(false)?;
        let m = &self.m;
        match self.cipher.ok_or(Invalid::State)? {
            Cipher::Hdcp13 => {
                change(m, r::COMMON_FUNCTION, |v| v.without(r::Common::HDCP13))?;
                change(m, r::HPD, |v| {
                    v.without(r::Hotplug::FORCE_EN)
                        .without(r::Hotplug::FORCE)
                        .without(r::Hotplug::HOST)
                })?;
            }
            Cipher::Hdcp22 => {
                change(m, r::COMMON_FUNCTION, |v| v.without(r::Common::HDCP22))?;
                change(m, r::HDCP22_ENABLE, |v| v & !1)?;
            }
        }
        self.cipher = None;
        Ok(())
    }
    fn legacy(&self) -> Result<&M> {
        if self.cipher == Some(Cipher::Hdcp13) {
            Ok(&self.m)
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Public transmitter key selection vector.
    pub fn aksv(&self) -> Result<[u8; 5]> {
        let m = self.legacy()?;
        let bytes = pair(m, r::AKSV)?;
        if read(m, r::KEY_VALID)? & 1 == 0
            || !read(m, r::HDCP13_STATUS)?.is_set(r::Auth::AKSV_VALID)
        {
            return Err(Fault::Key.into());
        }
        Ok([bytes[0], bytes[1], bytes[2], bytes[3], bytes[4]])
    }
    /// Capture and return a fresh transmitter authentication nonce.
    pub fn nonce(&mut self) -> Result<[u8; 8]> {
        let m = self.legacy()?;
        change(m, r::HDCP13_CONTROL, |v| v.with(r::Cipher::NONCE, 1))?;
        change(m, r::HDCP13_CONTROL, |v| v.without(r::Cipher::NONCE))?;
        pair(m, r::AN)
    }
    /// Program the caller-validated receiver selector and repeater bit.
    pub fn receiver(&mut self, selector: [u8; 5], repeater: bool) -> Result<()> {
        if selector.iter().map(|b| b.count_ones()).sum::<u32>() != 20 {
            return Err(Invalid::Selector.into());
        }
        let m = self.legacy()?;
        change(m, r::HDCP13_CONTROL, |v| {
            v.with(r::Cipher::REPEATER, u32::from(repeater))
        })?;
        let [b0, b1, b2, b3, upper] = selector;
        m.write(r::BKSV, u32::from_le_bytes([b0, b1, b2, b3]));
        m.write(r::BKSV.at(1, 4), u32::from(upper));
        Ok(())
    }
    /// Legacy response for comparison by the authentication owner.
    pub fn response(&self) -> Result<u16> {
        let [a, b, _, _] = read(self.legacy()?, r::R0)?.to_le_bytes();
        Ok(u16::from_le_bytes([a, b]))
    }
    /// Legacy repeater authentication value.
    pub fn repeater_value(&self) -> Result<[u8; 8]> {
        pair(self.legacy()?, r::AM0)
    }
}
