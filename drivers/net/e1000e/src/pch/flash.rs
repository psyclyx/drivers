//! The ICH/PCH flash NVM (Linux `ich8lan.c` flash access): software
//! sequencing through the flash register window (pre-SPT) or BAR0 (SPT+),
//! bank detection and word reads. Writes, erase and the shadow RAM are a
//! documented gap.

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Wait};
use crate::nvm::Nvm;
use crate::quirks::MacType;
use crate::regs::{EECD, Eecd, flash as fl, ich};
use crate::sem::Semaphore;
use hw::{Diag, Mmio, Sleep, log};

// Flash
// ----------------------------------------------------------------------

/// SPT and later: flash registers live in BAR0 at `FLASH_BASE_ADDR` and
/// only 32-bit access is allowed.
#[inline]
#[must_use]
pub const fn flash_in_bar0(mac: MacType) -> bool {
    mac as u8 >= MacType::PchSpt as u8
}

fn fl_off(mac: MacType, off: usize) -> usize {
    if flash_in_bar0(mac) {
        fl::BASE_ADDR_SPT + off
    } else {
        off
    }
}

fn fl_read16<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    off: usize,
) -> Result<u16, Error> {
    if flash_in_bar0(mac) {
        Ok(hw.regs.read16(fl_off(mac, off)))
    } else {
        Ok(hw
            .flash
            .ok_or(Error::Invalid(Invalid::FlashNotMapped))?
            .read16(off))
    }
}
fn fl_read32<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    off: usize,
) -> Result<u32, Error> {
    if flash_in_bar0(mac) {
        Ok(hw.regs.read32(fl_off(mac, off)))
    } else {
        Ok(hw
            .flash
            .ok_or(Error::Invalid(Invalid::FlashNotMapped))?
            .read32(off))
    }
}
fn fl_write16<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    off: usize,
    v: u16,
) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        hw.regs.write16(fl_off(mac, off), v);
    } else {
        hw.flash
            .ok_or(Error::Invalid(Invalid::FlashNotMapped))?
            .write16(off, v);
    }
    Ok(())
}
fn fl_write32<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    off: usize,
    v: u32,
) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        hw.regs.write32(fl_off(mac, off), v);
    } else {
        hw.flash
            .ok_or(Error::Invalid(Invalid::FlashNotMapped))?
            .write32(off, v);
    }
    Ok(())
}

/// Write `HSFSTS` the way the part allows (16-bit, or the low half of a
/// 32-bit write on SPT+).
fn write_hsfsts<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    v: fl::Hsfsts,
) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(v.0))
    } else {
        fl_write16(hw, mac, fl::HSFSTS.offset, v.0)
    }
}

/// `e1000_flash_cycle_init_ich8lan()`: check the descriptor is valid,
/// clear `FLCERR`/`DAEL`, and make sure no cycle is in progress (waiting
/// for one to end if it is), then set `FLCDONE`.
pub async fn flash_cycle_init<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
) -> Result<(), Error> {
    let mut hsfsts = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
    if !hsfsts.is_set(fl::Hsfsts::FLDESVALID) {
        // "Flash descriptor invalid. SW Sequencing must be used."
        return Err(Error::Device(Fault::FlashDescriptor));
    }
    // Clear FCERR and DAEL in hw status by writing 1
    hsfsts = hsfsts.with(fl::Hsfsts::FLCERR, 1).with(fl::Hsfsts::DAEL, 1);
    write_hsfsts(hw, mac, hsfsts)?;
    if !hsfsts.is_set(fl::Hsfsts::FLCINPROG) {
        write_hsfsts(hw, mac, hsfsts.with(fl::Hsfsts::FLCDONE, 1))?;
        return Ok(());
    }
    // Otherwise poll for sometime so the current cycle has a chance to end.
    let t = hw.t;
    let r = hw::wait::until(hw.hal, Wait::FlashIdle, t.flash_cycle, || {
        let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset).unwrap_or(0));
        (!s.is_set(fl::Hsfsts::FLCINPROG)).then_some(s)
    })
    .await;
    if let Ok(s) = r {
        write_hsfsts(hw, mac, s.with(fl::Hsfsts::FLCDONE, 1))
    } else {
        log!(hw.hal, Debug, "flash controller busy, cannot get access");
        Err(Error::Device(Fault::FlashCycle))
    }
}

/// `e1000_flash_cycle_ich8lan()`: set `FLCGO`, wait for `FLCDONE`.
pub async fn flash_cycle<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
) -> Result<(), Error> {
    if flash_in_bar0(mac) {
        let v = fl_read32(hw, mac, fl::HSFSTS_CTL32.offset)? >> 16;
        let ctl = fl::Hsfctl(v as u16).with(fl::Hsfctl::FLCGO, 1);
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(ctl.0) << 16)?;
    } else {
        let ctl = fl::Hsfctl(fl_read16(hw, mac, fl::HSFCTL.offset)?).with(fl::Hsfctl::FLCGO, 1);
        fl_write16(hw, mac, fl::HSFCTL.offset, ctl.0)?;
    }
    let t = hw.t;
    let s = hw::wait::until(hw.hal, Wait::FlashCycle, t.flash_cycle, || {
        let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset).unwrap_or(0));
        s.is_set(fl::Hsfsts::FLCDONE).then_some(s)
    })
    .await?;
    if s.is_set(fl::Hsfsts::FLCERR) {
        return Err(Error::Device(Fault::FlashCycle));
    }
    Ok(())
}

/// `e1000_read_flash_data_ich8lan()`: a byte (`size` 1) or word (2) at
/// byte `offset`, retried `CYCLE_REPEAT_COUNT` times on `FLCERR`. Pre-SPT.
pub async fn read_flash_data<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    offset: u32,
    size: u8,
) -> Result<u16, Error> {
    let mac = nvm.mac();
    if !(1..=2).contains(&size) || offset > fl::LINEAR_ADDR_MASK || flash_in_bar0(mac) {
        return Err(Error::Invalid(Invalid::NvmRange {
            offset: offset as u16,
            words: 1,
            word_size: nvm.word_size,
        }));
    }
    let linear = (fl::LINEAR_ADDR_MASK & offset) + nvm.flash_base_addr;
    for _ in 0..=hw.retries.flash_cycle {
        hw.sleep(hw.t.flash_cycle_gap).await;
        flash_cycle_init(hw, mac).await?;
        let ctl = fl::Hsfctl(fl_read16(hw, mac, fl::HSFCTL.offset)?)
            .with(fl::Hsfctl::FLDBCOUNT, u16::from(size - 1))
            .with(fl::Hsfctl::FLCYCLE, fl::CYCLE_READ);
        fl_write16(hw, mac, fl::HSFCTL.offset, ctl.0)?;
        fl_write32(hw, mac, fl::FADDR.offset, linear)?;
        match flash_cycle(hw, mac).await {
            Ok(()) => {
                let data = fl_read32(hw, mac, fl::FDATA0.offset)?;
                return Ok(if size == 1 {
                    data & 0xFF
                } else {
                    data & 0xFFFF
                } as u16);
            }
            Err(Error::Device(Fault::FlashCycle)) => {
                // FCERR: repeat for some time before giving up.
                let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
                if s.is_set(fl::Hsfsts::FLCERR) {
                    continue;
                }
                return Err(Error::Device(Fault::FlashCycle));
            }
            Err(e) => {
                log!(
                    hw.hal,
                    Debug,
                    "timeout error - flash cycle did not complete"
                );
                return Err(e);
            }
        }
    }
    Err(Error::Device(Fault::FlashCycle))
}

/// `e1000_read_flash_data32_ich8lan()`: a dword at byte `offset`. SPT+.
pub async fn read_flash_data32<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u32, Error> {
    let mac = nvm.mac();
    if offset > fl::LINEAR_ADDR_MASK || !flash_in_bar0(mac) {
        return Err(Error::Invalid(Invalid::NvmRange {
            offset: offset as u16,
            words: 2,
            word_size: nvm.word_size,
        }));
    }
    let linear = (fl::LINEAR_ADDR_MASK & offset) + nvm.flash_base_addr;
    for _ in 0..=hw.retries.flash_cycle {
        hw.sleep(hw.t.flash_cycle_gap).await;
        flash_cycle_init(hw, mac).await?;
        let v = fl_read32(hw, mac, fl::HSFSTS_CTL32.offset)? >> 16;
        let ctl = fl::Hsfctl(v as u16)
            .with(fl::Hsfctl::FLDBCOUNT, 3)
            .with(fl::Hsfctl::FLCYCLE, fl::CYCLE_READ);
        fl_write32(hw, mac, fl::HSFSTS_CTL32.offset, u32::from(ctl.0) << 16)?;
        fl_write32(hw, mac, fl::FADDR.offset, linear)?;
        match flash_cycle(hw, mac).await {
            Ok(()) => return fl_read32(hw, mac, fl::FDATA0.offset),
            Err(Error::Device(Fault::FlashCycle)) => {
                let s = fl::Hsfsts(fl_read16(hw, mac, fl::HSFSTS.offset)?);
                if s.is_set(fl::Hsfsts::FLCERR) {
                    continue;
                }
                return Err(Error::Device(Fault::FlashCycle));
            }
            Err(e) => return Err(e),
        }
    }
    Err(Error::Device(Fault::FlashCycle))
}

/// `e1000_read_flash_word_ich8lan()`: word at word `offset`.
pub async fn read_flash_word<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u16, Error> {
    read_flash_data(hw, nvm, offset << 1, 2).await
}
/// `e1000_read_flash_byte_ich8lan()`.
pub async fn read_flash_byte<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u8, Error> {
    read_flash_data(hw, nvm, offset, 1).await.map(|w| w as u8)
}
/// `e1000_read_flash_dword_ich8lan()`: dword at word `offset`.
pub async fn read_flash_dword<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    offset: u32,
) -> Result<u32, Error> {
    read_flash_data32(hw, nvm, offset << 1).await
}

/// `e1000_valid_nvm_bank_detect_ich8lan()`: which bank (0 or 1) carries a
/// valid signature (word 0x13 bits 15:14 == 10b).
pub async fn valid_nvm_bank_detect<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
) -> Result<u32, Error> {
    let mac = nvm.mac();
    let valid = |sig: u8| sig & ich::NVM_VALID_SIG_MASK == ich::NVM_SIG_VALUE;
    if flash_in_bar0(mac) {
        let act = ich::NVM_SIG_WORD;
        let bank1 = nvm.flash_bank_size;
        let d0 = read_flash_dword(hw, nvm, act).await?;
        if valid(((d0 & 0xFF00) >> 8) as u8) {
            return Ok(0);
        }
        let d1 = read_flash_dword(hw, nvm, act + bank1).await?;
        if valid(((d1 & 0xFF00) >> 8) as u8) {
            return Ok(1);
        }
        return Err(Error::Device(Fault::NoValidNvmBank));
    }
    if matches!(mac, MacType::Ich8lan | MacType::Ich9lan) {
        let eecd = hw.read(EECD);
        // E1000_EECD_SEC1VAL_VALID_MASK = AUTO_RD | PRES
        if eecd.is_set(Eecd::AUTO_RD) && eecd.is_set(Eecd::PRES) {
            return Ok(u32::from(eecd.is_set(Eecd::SEC1VAL)));
        }
        log!(
            hw.hal,
            Debug,
            "unable to determine valid NVM bank via EEC - reading flash signature"
        );
    }
    let act = ich::NVM_SIG_WORD * 2 + 1;
    let bank1 = nvm.flash_bank_size * 2;
    if valid(read_flash_byte(hw, nvm, act).await?) {
        return Ok(0);
    }
    if valid(read_flash_byte(hw, nvm, act + bank1).await?) {
        return Ok(1);
    }
    Err(Error::Device(Fault::NoValidNvmBank))
}

/// `e1000_read_nvm_ich8lan()` / `e1000_read_nvm_spt()`: `data.len()` words
/// at `offset` from the valid bank. Bounds are checked by the caller.
pub async fn read_nvm<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    nvm: &Nvm,
    _sem: &mut Semaphore,
    offset: u16,
    data: &mut [u16],
) -> Result<(), Error> {
    let bank = if let Ok(b) = valid_nvm_bank_detect(hw, nvm).await {
        b
    } else {
        log!(
            hw.hal,
            Debug,
            "could not detect valid bank, assuming bank 0"
        );
        0
    };
    let act = if bank != 0 { nvm.flash_bank_size } else { 0 } + u32::from(offset);
    if flash_in_bar0(nvm.mac()) {
        let mut i = 0;
        while i < data.len() {
            let a = act + i as u32;
            // Dwords are naturally aligned; a single word reads the dword
            // containing it.
            let aligned = a & !1;
            let d = read_flash_dword(hw, nvm, aligned).await?;
            data[i] = if a & 1 == 0 {
                d as u16
            } else {
                (d >> 16) as u16
            };
            if a & 1 == 0 && i + 1 < data.len() {
                data[i + 1] = (d >> 16) as u16;
                i += 2;
            } else {
                i += 1;
            }
        }
    } else {
        for (i, d) in data.iter_mut().enumerate() {
            *d = read_flash_word(hw, nvm, act + i as u32).await?;
        }
    }
    Ok(())
}

// ----------------------------------------------------------------------
