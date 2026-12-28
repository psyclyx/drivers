//! Hardware key manager (HWKM) slave inside ICE, with firmware as the
//! only party that reads a wrapped key.
//!
//! [`crate::Engine`] selects this mode at start when
//! [`crate::Config::wrapped_keys`] is set. [`Slots`] then implements
//! [`crate::keys::Manager`]: it disarms a crypto configuration, asks the
//! caller's [`Firmware`] to unwrap the key into the pair of HWKM
//! slots behind it, and arms the configuration again.
//!
//! linux: `drivers/soc/qcom/ice.c` of the 6.12 vendor kernel
//! (`qcom_ice_enable_standard_mode()`, `qcom_ice_hwkm_init()`,
//! `qcom_ice_program_wrapped_key()`, `qcom_ice_evict_key()`).

use crate::{Binding, Error, Fault, Profile, Result, Unsupported, Version, keys, read, regs as r};
use core::future::Future;
use hw::{Barrier, Fence, Hal, Kind, Mmio, error::BusError};

/// The key manager's register generation, chosen by the ICE version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Generation {
    /// ICE 3.2.0. Firmware translates slot numbers.
    V1,
    /// ICE 3.2.1 and later. Two HWKM slots back each ICE slot.
    V2,
}

impl Generation {
    /// linux: `qcom_ice_check_supported()`.
    #[must_use]
    pub const fn of(v: Version) -> Option<Self> {
        match (v.major, v.minor, v.step) {
            (4.., _, _) | (3, 2, 1..) => Some(Self::V2),
            (3, 2, 0) => Some(Self::V1),
            _ => None,
        }
    }

    /// `KM_STATUS` after a good self-test (`QCOM_ICE_HWKM_BIST_DONE_*`).
    #[must_use]
    pub const fn healthy(self) -> u32 {
        match self {
            Self::V1 => 0x1_4007,
            Self::V2 => 0x287,
        }
    }

    /// Bytes in a wrapped storage key (`QCOM_ICE_HWKM_WRAPPED_KEY_SIZE`).
    #[must_use]
    pub const fn wrapped_bytes(self) -> usize {
        match self {
            Self::V1 => 68,
            Self::V2 => 100,
        }
    }
}

/// linux: `qcom_ice_enable_standard_mode()`. Legacy mode, the reset
/// state, hides the slave and accepts only raw keys.
pub(crate) fn select<M: Mmio, B: Barrier + ?Sized>(m: &M, b: &B, g: Generation) -> Result<()> {
    match g {
        Generation::V1 => m.write(r::HWKM_TZ_KM_CTL, 7),
        Generation::V2 => {
            let v = read(m, r::ICE_REGS_CONTROL)?;
            m.write(r::ICE_REGS_CONTROL, v & !r::LEGACY_MODE);
        }
    }
    b.fence(Fence::Full);
    if matches!(g, Generation::V2) && read(m, r::ICE_REGS_CONTROL)? & r::LEGACY_MODE != 0 {
        return Err(Fault::Write(r::ICE_REGS_CONTROL.offset).into());
    }
    Ok(())
}

/// linux: `qcom_ice_wait_bist_status()` falls back to raw keys on a
/// failure here. A host that asked for wrapped keys has none, so this
/// is an error. Then `qcom_ice_hwkm_init()`.
pub(crate) fn open<M: Mmio, B: Barrier + ?Sized>(m: &M, b: &B, g: Generation) -> Result<()> {
    let status = read(m, r::HWKM_TZ_KM_STATUS)?;
    if status != g.healthy() {
        return Err(Fault::KeyManager(status).into());
    }
    // CRC checks off.
    m.write(r::HWKM_TZ_KM_CTL, 6);
    // Firmware programs the slots through bank 0. Grant it all of them.
    for i in 0..r::BBAC_WORDS {
        m.write(r::HWKM_BANK0_BBAC.at(i, 4), u32::MAX);
    }
    // Drop a stale response.
    m.write(r::HWKM_BANK0_BANKN_IRQ_STATUS, r::RSP_FIFO_CLEAR);
    b.fence(Fence::Full);
    Ok(())
}

/// First HWKM slot behind an ICE slot, `None` when firmware could not
/// name it in eight bits.
/// linux: `translate_hwkm_slot()`. Key manager 2.0 reserves ten slots.
#[must_use]
pub const fn translate(g: Generation, ipcat: u32, slot: u8) -> Option<u8> {
    let n = match g {
        Generation::V1 => slot as u16,
        Generation::V2 => {
            let base = if ipcat >= 0x0200_0000 && ipcat < 0x0201_0000 {
                10
            } else {
                0
            };
            slot as u16 * 2 + base
        }
    };
    if n > u8::MAX as u16 {
        None
    } else {
        Some(n as u8)
    }
}

/// `union crypto_cfg` with `CFGE` set: the size mask, the secure
/// monitor's AES-256-XTS identifier and the enable bit.
#[must_use]
pub const fn armed(size_mask: u8) -> u32 {
    u32::from_le_bytes([size_mask, CIPHER_AES_256_XTS, 0, 0x80])
}

/// `QCOM_SCM_ICE_CIPHER_AES_256_XTS`.
pub const CIPHER_AES_256_XTS: u8 = 3;

/// The secure monitor calls behind a slot change. The implementation owns
/// the shared memory that carries the key, and erases it after the call.
pub trait Firmware {
    /// Transport or firmware failure.
    type Error: BusError;
    /// The wrapped key, in whatever form the caller's keystore hands out.
    type Wrapped<'a>;
    /// `qcom_scm_config_set_ice_key(slot, key, len, 0, 0, 0)`. With the
    /// key manager, cipher and data-unit size stay in ICE's own table.
    fn program<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        slot: u8,
        key: Self::Wrapped<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// `qcom_scm_clear_ice_key(slot, 0)`.
    fn clear<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        slot: u8,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}

/// Slot programming for one engine. Obtain it from
/// [`crate::Engine::wrapped_slots`] once the engine is ready. It stays
/// valid across storage resets as long as the engine is started again
/// before the next change.
pub struct Slots<M, F> {
    mmio: M,
    firmware: F,
    generation: Generation,
    ipcat: u32,
}

impl<M: Mmio, F> Slots<M, F> {
    pub(crate) fn new(mmio: M, firmware: F, generation: Generation) -> Result<Self> {
        let ipcat = read(&mmio, r::HWKM_IPCAT_VERSION)?;
        Ok(Self {
            mmio,
            firmware,
            generation,
            ipcat,
        })
    }
    /// The key manager's generation, which fixes the wrapped key size.
    pub const fn generation(&self) -> Generation {
        self.generation
    }
    /// The first key manager slot that firmware is asked to fill.
    pub const fn firmware_slot(&self, slot: u8) -> Option<u8> {
        translate(self.generation, self.ipcat, slot)
    }
    /// Return the register window and the firmware handle.
    pub fn into_parts(self) -> (M, F) {
        (self.mmio, self.firmware)
    }

    fn configure<B: Barrier + ?Sized>(&self, b: &B, slot: u8, value: u32) -> Result<()> {
        let reg = r::LUT_KEYS_CRYPTOCFG_R16.at(usize::from(slot), r::CRYPTOCFG_STRIDE);
        self.mmio.write(reg, value);
        b.fence(Fence::Full);
        // Linux only writes this table, so whether it reads back is not
        // known. Reading the version flushes the write and shows removal.
        read(&self.mmio, r::ICE_REGS_VERSION)?;
        Ok(())
    }
}

fn firmware(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Manager(kind).into(),
    }
}

impl<M: Mmio, F: Firmware> keys::Manager for Slots<M, F> {
    type Error = Error;
    type Wrapped<'a> = F::Wrapped<'a>;

    fn available(&self, profile: &Profile, slot: u8) -> bool {
        // Both halves of the pair need a slot number, and the
        // configuration table holds as many entries as the window has.
        u16::from(slot) < profile.slots()
            && usize::from(slot) < r::CRYPTOCFG_SLOTS
            && self
                .firmware_slot(slot)
                .is_some_and(|n| matches!(self.generation, Generation::V1) || n < u8::MAX)
    }

    /// linux: `qcom_ice_program_wrapped_key()`.
    async fn install<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        binding: Binding,
        wrapped: Self::Wrapped<'_>,
    ) -> Result<()> {
        let slot = self
            .firmware_slot(binding.slot)
            .ok_or(crate::Invalid::Slot(binding.slot))?;
        self.configure(h, binding.slot, 0)?;
        self.firmware
            .program(h, slot, wrapped)
            .await
            .map_err(firmware)?;
        self.configure(h, binding.slot, armed(binding.size_mask))
    }

    /// linux: `qcom_ice_evict_key()`. Linux leaves `CFGE` set until the
    /// next install. It is cleared here first, so that no descriptor can
    /// use a half-erased pair.
    async fn remove<H: Hal + ?Sized>(&mut self, h: &H, slot: u8) -> Result<()> {
        let n = self.firmware_slot(slot).ok_or(crate::Invalid::Slot(slot))?;
        self.configure(h, slot, 0)?;
        self.firmware.clear(h, n).await.map_err(firmware)
    }
}

/// Resolve the generation or say which engine lacks the key manager.
pub(crate) fn require(v: Version) -> Result<Generation> {
    Generation::of(v).ok_or(Error::Unsupported(Unsupported::KeyManager {
        major: v.major,
        minor: v.minor,
    }))
}
