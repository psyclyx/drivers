//! NVRAM access: the software arbitration with the bootcode
//! (`tg3_nvram_lock()`/`unlock()`), the access enable, the command
//! interface (`tg3_nvram_exec_cmd()`, `tg3_nvram_read()`), the serial
//! EEPROM fallback (`tg3_nvram_read_using_eeprom()`), and
//! `tg3_nvram_init()` with its part decode and sizing.
//!
//! Linux's lock is a counter so `tg3_nvram_init()` can read while holding
//! it; here a read under the lock is [`read_locked`] and the lock is taken
//! once per operation.

use hw::bits::Field;
use hw::{Diag, Mmio, Sleep, wait};

use crate::chip::{Asic, Chip, Class, NvramFamily};
use crate::ctx::Hw;
use crate::error::{Error, Invalid, Result, Wait};
use crate::regs::{
    GRC_EEPROM_ADDR, GRC_EEPROM_DATA, GRC_LOCAL_CTRL, NVRAM_ACCESS, NVRAM_ADDR,
    NVRAM_AUTOSENSE_STATUS, NVRAM_CFG1, NVRAM_CMD, NVRAM_RDDATA, NVRAM_SWARB, NvramCmd, eeprom,
    grc_lcl, nvram as nv,
};
use crate::wire::nvram::{self as wn, NvramInfo};

/// The NVRAM as the driver found it at probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Nvram {
    /// `TG3_FLAG_NVRAM`: the NVRAM interface (not the bare EEPROM).
    pub interface: bool,
    /// The decoded part.
    pub info: NvramInfo,
    /// `tp->nvram_size`.
    pub size: u32,
    /// `TG3_FLAG_5750_PLUS`: the access enable exists.
    pub access_enable: bool,
}

impl Nvram {
    /// `TG3_FLAG_NO_NVRAM`.
    #[must_use]
    pub const fn absent(&self) -> bool {
        self.info.no_nvram
    }
    const fn toggles_access(&self) -> bool {
        self.access_enable && !self.info.protected
    }
}

/// `tg3_nvram_lock()`: request arbitration slot 1 and wait for the grant;
/// on a timeout clear the request.
pub async fn lock<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> Result<()> {
    hw.w(NVRAM_SWARB, nv::SWARB_REQ_SET1);
    match wait::field(
        hw.hal,
        Wait::NvramLock,
        hw.regs,
        NVRAM_SWARB,
        Field::bit(9),
        1,
        hw.t.nvram_lock,
    )
    .await
    {
        Ok(_) => Ok(()),
        Err(wait::Waited::Gone { .. }) => Err(Error::Gone),
        Err(e) => {
            hw.w(NVRAM_SWARB, nv::SWARB_REQ_CLR1);
            Err(e.into())
        }
    }
}

/// `tg3_nvram_unlock()`.
pub fn unlock<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    hw.wf(NVRAM_SWARB, nv::SWARB_REQ_CLR1);
}

fn set_access<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, n: &Nvram, on: bool) {
    if n.toggles_access() {
        let v = hw.r(NVRAM_ACCESS);
        let v = if on {
            v | nv::ACCESS_ENABLE
        } else {
            v & !nv::ACCESS_ENABLE
        };
        hw.w(NVRAM_ACCESS, v);
    }
}

/// `tg3_nvram_exec_cmd()`: start `cmd` and wait for `NVRAM_CMD_DONE`, then
/// the 10 µs Linux leaves after it.
async fn exec_cmd<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    cmd: NvramCmd,
) -> Result<()> {
    hw.regs.write(NVRAM_CMD, cmd);
    wait::bit(
        hw.hal,
        Wait::NvramCmd,
        hw.regs,
        NVRAM_CMD,
        NvramCmd::DONE,
        true,
        hw.t.nvram_cmd,
    )
    .await?;
    hw.delay(hw.t.nvram_cmd_settle).await;
    Ok(())
}

/// One dword at `offset` with the lock already held (`tg3_nvram_read()`
/// inside `tg3_nvram_init()`), in the byte order `NVRAM_RDDATA` returns.
pub async fn read_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    n: &Nvram,
    offset: u32,
) -> Result<u32> {
    if !n.interface {
        return read_eeprom(hw, offset).await;
    }
    let phys = n.info.phys_addr(offset);
    if phys > nv::ADDR_MSK || !offset.is_multiple_of(4) {
        return Err(Invalid::NvramOffset(offset).into());
    }
    hw.w(NVRAM_ADDR, phys);
    let cmd = NvramCmd(0)
        .with(NvramCmd::GO, 1)
        .with(NvramCmd::FIRST, 1)
        .with(NvramCmd::LAST, 1)
        .with(NvramCmd::DONE, 1);
    exec_cmd(hw, cmd).await?;
    let v = hw.r(NVRAM_RDDATA);
    if v == u32::MAX {
        hw.present()?;
    }
    Ok(v)
}

/// `tg3_nvram_read()`: lock, enable access, read, disable, unlock.
pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    n: &Nvram,
    offset: u32,
) -> Result<u32> {
    if !n.interface {
        return read_eeprom(hw, offset).await;
    }
    lock(hw).await?;
    set_access(hw, n, true);
    let r = read_locked(hw, n, offset).await;
    set_access(hw, n, false);
    unlock(hw);
    r
}

/// `tg3_nvram_read_using_eeprom()`: the serial EEPROM state machine of
/// the 5700/5701 ("The data will always be opposite the native endian
/// format. Perform a blind byteswap to compensate.").
pub async fn read_eeprom<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    offset: u32,
) -> Result<u32> {
    if offset > eeprom::ADDR_ADDR_MASK || !offset.is_multiple_of(4) {
        return Err(Invalid::NvramOffset(offset).into());
    }
    let tmp = hw.r(GRC_EEPROM_ADDR)
        & !(eeprom::ADDR_ADDR_MASK | eeprom::ADDR_DEVID_MASK | eeprom::ADDR_READ);
    hw.w(
        GRC_EEPROM_ADDR,
        tmp | (offset & eeprom::ADDR_ADDR_MASK) | eeprom::ADDR_READ | eeprom::ADDR_START,
    );
    wait::field(
        hw.hal,
        Wait::Eeprom,
        hw.regs,
        GRC_EEPROM_ADDR,
        Field::bit(30),
        1,
        hw.t.eeprom,
    )
    .await?;
    Ok(hw.r(GRC_EEPROM_DATA).swap_bytes())
}

/// `tg3_get_eeprom_size()`: size a self-boot or legacy image by reading
/// powers of two until the magic word repeats (the part's addressing
/// wrapped).
async fn eeprom_size<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    n: &Nvram,
) -> Result<u32> {
    let mut size = eeprom::CHIP_SIZE;
    let Ok(magic) = read_locked(hw, n, 0).await else {
        return Ok(size);
    };
    if !wn::is_image_magic(magic) {
        return Ok(size);
    }
    let mut cur = 0x10;
    while cur < size {
        match read_locked(hw, n, cur).await {
            Ok(v) if v == magic => break,
            Ok(_) => cur <<= 1,
            Err(Error::Gone) => return Err(Error::Gone),
            Err(_) => return Ok(size),
        }
    }
    size = cur;
    Ok(size)
}

/// `tg3_get_nvram_size()`.
async fn nvram_size<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    n: &Nvram,
) -> Result<u32> {
    if n.absent() {
        return Ok(0);
    }
    let Ok(v) = read_locked(hw, n, 0).await else {
        return Ok(0);
    };
    if v != wn::TG3_EEPROM_MAGIC {
        return eeprom_size(hw, n).await;
    }
    match read_locked(hw, n, 0xf0).await {
        Ok(w) => Ok(wn::legacy_size(w)),
        Err(Error::Gone) => Err(Error::Gone),
        Err(_) => Ok(512 * 1024),
    }
}

/// `tg3_nvram_init()`: reset the EEPROM state machine, enable SEEPROM
/// access, and on parts with the NVRAM interface take the lock, decode
/// the strapped part (`tg3_get_*_nvram_info()`), size it if the strap
/// does not, and release. A lock that is never granted leaves the part
/// undecoded, as Linux ("Cannot get nvram lock") does.
pub async fn init<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    chip: &Chip,
) -> Result<Nvram> {
    hw.wf(
        GRC_EEPROM_ADDR,
        eeprom::ADDR_FSM_RESET | (eeprom::DEFAULT_CLOCK_PERIOD << eeprom::ADDR_CLKPERD_SHIFT),
    );
    hw.delay(hw.t.eeprom_fsm_reset).await;
    let v = hw.r(GRC_LOCAL_CTRL) | grc_lcl::AUTO_SEEPROM;
    hw.wf(GRC_LOCAL_CTRL, v);
    hw.delay(hw.t.seeprom_enable).await;

    let mut n = Nvram {
        interface: chip.info.nvram != NvramFamily::Eeprom,
        info: NvramInfo::default(),
        size: 0,
        access_enable: chip.has(Class::PLUS_5750),
    };
    if !n.interface {
        n.size = eeprom_size(hw, &n).await?;
        return Ok(n);
    }
    match lock(hw).await {
        Ok(()) => {}
        Err(Error::Gone) => return Err(Error::Gone),
        Err(e) => {
            hw::ignore(hw.hal, Wait::NvramLock, Err::<(), _>(e));
            return Ok(n);
        }
    }
    let r = init_locked(hw, chip, &mut n).await;
    set_access(hw, &n, false);
    unlock(hw);
    r.map(|()| n)
}

async fn init_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    chip: &Chip,
    n: &mut Nvram,
) -> Result<()> {
    // The access enable is decided by the decoded protection bit; Linux
    // enables before decoding (the 5752/5755/5761 TPM bit is read from
    // the same register either way).
    let cfg1 = hw.r(NVRAM_CFG1);
    if cfg1 == u32::MAX {
        hw.present()?;
    }
    let legacy_strap = chip.is(Asic::A5750) || chip.has(Class::CLASS_5780);
    n.info = wn::decode(chip.info.nvram, cfg1, legacy_strap, chip.is(Asic::A5762));
    set_access(hw, n, true);
    if n.info.clear_compat_bypass {
        hw.w(NVRAM_CFG1, cfg1 & !nv::CFG1_COMPAT_BYPASS);
    }
    if n.info.autosense_size {
        let st = hw.r(NVRAM_AUTOSENSE_STATUS);
        // linux: (1 << (nv_status >> AUTOSENSE_DEVID & AUTOSENSE_DEVID_MASK)) << AUTOSENSE_SIZE_IN_MB
        n.size = (1u32 << ((st >> 0x10) & 0x7)) << 17;
        return Ok(());
    }
    if n.info.check_magic {
        match read_locked(hw, n, 0).await {
            Ok(v)
                if v != wn::TG3_EEPROM_MAGIC
                    && v & wn::TG3_EEPROM_MAGIC_FW_MSK != wn::TG3_EEPROM_MAGIC_FW =>
            {
                n.info.no_nvram = true;
            }
            Err(Error::Gone) => return Err(Error::Gone),
            _ => {}
        }
    }
    n.size = match n.info.size {
        Some(s) => s,
        None => nvram_size(hw, n).await?,
    };
    Ok(())
}
