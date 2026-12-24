//! The card protocol layer: what `drivers/mmc/core/{sd.c,mmc.c,sd_ops.c,
//! mmc_ops.c,core.c}` know about bringing an SD card or an eMMC device up
//! and talking to it, as an async state machine over a
//! [`Controller`](crate::ctrl::Controller) and plain data in a [`Card`].
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`ops`] | the command helpers: retries, APP_CMD, status and DAT0 polling with Linux's back-off, data timeouts, power up/off, clock/width/timing | `mmc_wait_for_cmd`, `mmc_app_cmd`, `__mmc_poll_for_busy`, `mmc_power_up`, `mmc_set_data_timeout` |
//! | [`sd`] | SD initialisation: CMD0/CMD8/ACMD41, CID, RCA, CSD, select, SCR, SSR, switch status, high speed, 4-bit bus | `mmc_attach_sd`, `mmc_sd_init_card`, `mmc_sd_setup_card`, `mmc_sd_switch_hs` |
//! | [`mmc`] | eMMC initialisation: CMD1, CID, RCA, CSD, select, EXT_CSD, partition config, power-off notification, HS, bus width with EXT_CSD compare, cache, HPI | `mmc_attach_mmc`, `mmc_init_card`, `mmc_select_hs`, `mmc_select_bus_width`, `__mmc_switch` |
//! | [`erase`] | SD and MMC discard, erase, trim and secure requests | `mmc_erase`, `mmc_do_erase` |
//! | [`partition`] | boot and GP areas, RPMB frame routing | `mmc_blk_part_switch`, `mmc_route_rpmb_frames` |
//! | [`pm`] | sleep, power-off notification, wake and re-identification | `_mmc_suspend`, `_mmc_resume`, `_mmc_sd_suspend` |
//! | [`io`] | block reads and writes (CMD17/18/24/25 with CMD23 or CMD12) and the post-write busy wait | `mmc_blk_rw_rq_prep`, `card_busy_detect` |
//!
//! The caller owns a scratch [`DmaBuffer`](hw::DmaBuffer) of at least
//! 512 bytes for the register reads that travel on the data lines (SCR,
//! SD Status, switch status, EXT_CSD); payload buffers never pass through.

pub mod erase;
pub mod io;
pub mod mmc;
pub mod ops;
pub mod partition;
pub mod pm;
pub(crate) mod retune;
pub mod sd;

use crate::ios::{BusWidth, Timing};
use crate::wire::{Cid, Csd, ExtCsd, Scr, SdStatus};

/// SD or MMC (`card->type`; SDIO is not implemented).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CardKind {
    /// `MMC_TYPE_SD`.
    Sd,
    /// `MMC_TYPE_MMC`.
    Mmc,
}

/// `struct sd_switch_caps`: what CMD6 told us about an SD card.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct SwitchCaps {
    /// `hs_max_dtr`: 50 MHz if high speed is supported, else 0.
    pub hs_max_dtr: u32,
    /// `uhs_max_dtr`: the clock of the selected UHS mode.
    pub uhs_max_dtr: u32,
    /// `sd3_bus_mode`: group 1 support byte (`SD_MODE_UHS_*`).
    pub sd3_bus_mode: u8,
    /// `sd3_drv_type`: group 3 support (`SD_DRIVER_TYPE_*`).
    pub sd3_drv_type: u8,
    /// `sd3_curr_limit`: group 4 support (`SD_MAX_CURRENT_*`).
    pub sd3_curr_limit: u16,
}

/// Everything the driver knows about the card in the slot (`struct
/// mmc_card` without the kernel's device model).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Card {
    /// SD or MMC.
    pub kind: CardKind,
    /// The OCR the card was initialised with (`card->ocr`).
    pub ocr: u32,
    /// The OCR the card answered with (`rocr`).
    pub rocr: u32,
    /// Relative card address (`card->rca`).
    pub rca: u16,
    /// Raw CID words (`raw_cid`).
    pub raw_cid: [u32; 4],
    /// Raw CSD words (`raw_csd`).
    pub raw_csd: [u32; 4],
    /// Decoded CID.
    pub cid: Cid,
    /// Decoded CSD.
    pub csd: Csd,
    /// SCR (SD).
    pub scr: Option<Scr>,
    /// SD Status (SD).
    pub ssr: Option<SdStatus>,
    /// EXT_CSD (MMC v4+).
    pub ext_csd: Option<ExtCsd>,
    /// Switch capabilities (SD).
    pub sw_caps: SwitchCaps,
    /// `card->sd_bus_speed`: the UHS bus speed selected (`UHS_*_BUS_SPEED`).
    pub sd_bus_speed: u8,
    /// `card->drive_strength`.
    pub drive_strength: u8,
    /// `card->mmc_avail_type` (MMC).
    pub mmc_avail_type: crate::wire::MmcCardType,
    /// `ext_csd.hs_max_dtr` / `hs200_max_dtr` (MMC).
    pub hs_max_dtr: u32,
    /// `ext_csd.hs200_max_dtr` (MMC).
    pub hs200_max_dtr: u32,
    /// `mmc_card_blockaddr`: arguments are sectors, not bytes.
    pub blockaddr: bool,
    /// Capacity in 512-byte sectors.
    pub sectors: u64,
    /// `card->erase_size` in sectors.
    pub erase_size: u32,
    /// `card->erase_shift` (0 if `erase_size` is not a power of two).
    pub erase_shift: u32,
    /// `card->pref_erase` in sectors.
    pub pref_erase: u32,
    /// `card->erase_arg`: the CMD38 argument to use (erase / trim / discard).
    pub erase_arg: u32,
    /// `card->erased_byte`.
    pub erased_byte: u8,
    /// `mmc_card_readonly`.
    pub readonly: bool,
    /// The bus width in force.
    pub bus_width: BusWidth,
    /// The timing in force.
    pub timing: Timing,
    /// eMMC enhanced data strobe is active.
    pub enhanced_strobe: bool,
    /// Power class acknowledged by eMMC.
    pub power_class: u8,
    /// The clock in force (Hz).
    pub clock: u32,
    /// `ext_csd.cache_ctrl`: the eMMC cache was turned on.
    pub cache_on: bool,
    /// `ext_csd.hpi_en`.
    pub hpi_en: bool,
    /// `ext_csd.erase_group_def` as switched on.
    pub erase_group_def: bool,
    /// `card->ext_csd.power_off_notification == EXT_CSD_POWER_ON`.
    pub poweroff_notify_on: bool,
    /// `mmc->retune_period` from the last tuning (seconds, 0 = none).
    pub retune_period: u32,
    /// Why an SD card does not run at 1.8 V. `None` for UHS-I and eMMC.
    pub no_uhs: Option<NoUhs>,
}

/// Why an SD card came up at 3.3 V signalling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoUhs {
    /// The host did not ask for it.
    NotAsked,
    /// The card did not accept S18R in ACMD41.
    Refused,
    /// The switch or a UHS-I mode failed. The card was power-cycled.
    Failed(crate::Error),
}

impl Card {
    /// A blank card record for `kind` with `ocr`.
    #[must_use]
    pub const fn blank(kind: CardKind, ocr: u32) -> Self {
        Self {
            kind,
            ocr,
            rocr: 0,
            rca: 0,
            raw_cid: [0; 4],
            raw_csd: [0; 4],
            cid: Cid {
                manfid: 0,
                oemid: 0,
                prod_name: [0; 8],
                prv: 0,
                hwrev: 0,
                fwrev: 0,
                serial: 0,
                year: 0,
                month: 0,
            },
            csd: Csd {
                structure: 0,
                mmca_vsn: 0,
                cmdclass: 0,
                taac_clks: 0,
                taac_ns: 0,
                c_size: 0,
                r2w_factor: 0,
                max_dtr: 0,
                erase_size: 0,
                wp_grp_size: 0,
                read_blkbits: 0,
                write_blkbits: 0,
                capacity: 0,
                read_partial: false,
                read_misalign: false,
                write_partial: false,
                write_misalign: false,
                dsr_imp: false,
                readonly: false,
                blockaddr: false,
                ext_capacity: false,
                ult_capacity: false,
            },
            scr: None,
            ssr: None,
            ext_csd: None,
            sw_caps: SwitchCaps {
                hs_max_dtr: 0,
                uhs_max_dtr: 0,
                sd3_bus_mode: 0,
                sd3_drv_type: 0,
                sd3_curr_limit: 0,
            },
            sd_bus_speed: 0,
            drive_strength: 0,
            mmc_avail_type: crate::wire::MmcCardType::NONE,
            hs_max_dtr: 0,
            hs200_max_dtr: 0,
            blockaddr: false,
            sectors: 0,
            erase_size: 0,
            erase_shift: 0,
            pref_erase: 0,
            erase_arg: 0,
            erased_byte: 0,
            readonly: false,
            bus_width: BusWidth::W1,
            timing: Timing::Legacy,
            enhanced_strobe: false,
            power_class: 0,
            clock: 0,
            cache_on: false,
            hpi_en: false,
            erase_group_def: false,
            poweroff_notify_on: false,
            retune_period: 0,
            no_uhs: None,
        }
    }
    /// The card kept 1.8 V signalling, although it was identified at 3.3 V.
    /// Its supply did not fall when it was turned off. CMD6 only reports
    /// SDR50, SDR104 and DDR50 after the voltage switch.
    /// linux: `mmc_sd_card_using_v18`.
    #[inline]
    #[must_use]
    pub const fn kept_low_signals(&self) -> bool {
        self.is_sd() && self.no_uhs.is_some() && self.sw_caps.sd3_bus_mode & 0x1c != 0
    }
    /// `mmc_card_sd`.
    #[inline]
    #[must_use]
    pub const fn is_sd(&self) -> bool {
        matches!(self.kind, CardKind::Sd)
    }
    /// `mmc_card_mmc`.
    #[inline]
    #[must_use]
    pub const fn is_mmc(&self) -> bool {
        matches!(self.kind, CardKind::Mmc)
    }
    /// The data address argument for sector `lba` (`mmc_card_blockaddr`:
    /// sectors on high-capacity cards, bytes on SDSC / small MMC).
    #[inline]
    #[must_use]
    pub const fn data_arg(&self, lba: u32) -> u32 {
        if self.blockaddr { lba } else { lba << 9 }
    }
    /// Capacity in bytes.
    #[inline]
    #[must_use]
    pub const fn bytes(&self) -> u64 {
        self.sectors * 512
    }
    /// `mmc_init_erase`: `erase_shift` and `pref_erase` from the erase size
    /// (and the SD allocation unit).
    pub fn init_erase(&mut self) {
        self.erase_arg = erase::Method::preferred(self).map_or(0, |m| m.arguments(self.is_sd()).0);
        self.erase_shift = if self.erase_size.is_power_of_two() {
            self.erase_size.trailing_zeros()
        } else {
            0
        };
        let au = self.ssr.map_or(0, |s| s.au);
        if self.is_sd() && au != 0 {
            self.pref_erase = au;
            self.erase_shift = au.trailing_zeros();
        } else if self.erase_size != 0 {
            let sz = (self.sectors >> 11) as u32; // MiB
            self.pref_erase = if sz < 128 {
                512 * 1024 / 512
            } else if sz < 512 {
                1024 * 1024 / 512
            } else if sz < 1024 {
                2 * 1024 * 1024 / 512
            } else {
                4 * 1024 * 1024 / 512
            };
            if self.pref_erase < self.erase_size {
                self.pref_erase = self.erase_size;
            } else {
                let rem = self.pref_erase % self.erase_size;
                if rem != 0 {
                    self.pref_erase += self.erase_size - rem;
                }
            }
        } else {
            self.pref_erase = 0;
        }
    }
    /// `mmc_host_can_cmd23 && (mmc_card_mmc || scr.cmds & CMD23)`: may
    /// multi-block transfers use CMD23? `host_cmd23` is `MMC_CAP_CMD23`.
    #[must_use]
    pub const fn can_cmd23(&self, host_cmd23: bool) -> bool {
        host_cmd23
            && (self.is_mmc()
                || match self.scr {
                    Some(s) => s.cmds & crate::wire::scr::SCR_CMD23 != 0,
                    None => false,
                })
    }
    /// `mmc_sd_get_max_clock` / `mmc_set_bus_speed`: the clock the current
    /// timing allows.
    #[must_use]
    pub const fn max_clock(&self) -> u32 {
        match self.kind {
            CardKind::Sd => {
                if self.timing.is_hs() {
                    self.sw_caps.hs_max_dtr
                } else if self.timing.is_uhs() {
                    self.sw_caps.uhs_max_dtr
                } else {
                    self.csd.max_dtr
                }
            }
            CardKind::Mmc => match self.timing {
                Timing::MmcHs200 | Timing::MmcHs400 => self.hs200_max_dtr,
                Timing::MmcHs | Timing::MmcDdr52 => self.hs_max_dtr,
                _ => self.csd.max_dtr,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn erase_init_and_args() {
        let mut c = Card::blank(CardKind::Sd, 0);
        c.sectors = 15_523_840; // 7.4 GiB
        c.erase_size = 1;
        c.init_erase();
        assert_eq!(c.erase_shift, 0);
        assert_eq!(c.pref_erase, 4 * 1024 * 1024 / 512);
        c.ssr = Some(SdStatus {
            au: 8192,
            ..SdStatus::default()
        });
        c.init_erase();
        assert_eq!((c.pref_erase, c.erase_shift), (8192, 13));
        let mut m = Card::blank(CardKind::Mmc, 0);
        m.sectors = 1 << 19; // 256 MiB
        m.erase_size = 1024;
        m.init_erase();
        assert_eq!((m.pref_erase, m.erase_shift), (2048, 10));
        m.erase_size = 768;
        m.init_erase();
        assert_eq!(m.pref_erase, 2304);
        assert_eq!(m.erase_shift, 0);
        m.erase_size = 0;
        m.init_erase();
        assert_eq!(m.pref_erase, 0);
        assert!(!c.blockaddr);
        assert_eq!(c.data_arg(3), 3 << 9);
        c.blockaddr = true;
        assert_eq!(c.data_arg(3), 3);
        assert!(m.can_cmd23(true) && !m.can_cmd23(false) && !c.can_cmd23(true));
    }
}
