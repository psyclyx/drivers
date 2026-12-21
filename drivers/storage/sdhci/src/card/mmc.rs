//! eMMC initialisation: `mmc_attach_mmc`, `mmc_init_card`,
//! `mmc_read_ext_csd`, `mmc_select_hs`, `mmc_select_bus_width`,
//! `mmc_compare_ext_csds`, `__mmc_switch`, `mmc_flush_cache`
//! (`drivers/mmc/core/mmc.c`, `mmc_ops.c`).
//!
//! The card starts in the user partition. An explicit slot speed policy
//! permits DDR52, HS200, HS400 and enhanced strobe after the EXT_CSD
//! bus-width comparison. [`set_mode`] also supports runtime transitions.

mod speed;
pub(crate) use speed::set_mode_limited;
pub use speed::{Mode, best_mode, power_class, set_mode};

use core::time::Duration;
use hw::Hal;

use hw::{ByteSource, DmaBuffer, DmaBytes, Mmio, log};

use crate::card::ops;
use crate::card::{Card, CardKind};
use crate::ctrl::Controller;
use crate::error::{BadRegister, Error, Fault, Invalid, Result, Unsupported};
use crate::ios::{BusWidth, Timing};
use crate::platform::Platform;
use crate::quirks::HostCaps;
use crate::wire::cmd::{CardStatus, Command, RespType, opcode};
use crate::wire::ext_csd::{
    self, CMD_SET_NORMAL, HostMmcCaps, MmcCardType, bus_width, field, part_config, switch_arg,
    timing,
};
use crate::wire::ocr::MMC_OCR_HCS;
use crate::wire::{Cid, Csd, ExtCsd};

/// The relative address the host assigns (`card->rca = 1`).
pub const MMC_RCA: u16 = 1;

/// `EXT_CSD_POWER_ON` for `POWER_OFF_NOTIFICATION`.
pub const EXT_CSD_POWER_ON: u8 = 1;

/// The EXT_CSD bytes `mmc_compare_ext_csds` checks after a bus width
/// switch (the "read-only" fields; `SEC_CNT` is four bytes).
pub const COMPARE_FIELDS: [usize; 17] = [
    field::PARTITION_SUPPORT,
    field::ERASED_MEM_CONT,
    field::REV,
    field::STRUCTURE,
    field::CARD_TYPE,
    field::S_A_TIMEOUT,
    field::HC_WP_GRP_SIZE,
    field::ERASE_TIMEOUT_MULT,
    field::HC_ERASE_GRP_SIZE,
    field::SEC_TRIM_MULT,
    field::SEC_ERASE_MULT,
    field::SEC_FEATURE_SUPPORT,
    field::TRIM_MULT,
    field::SEC_CNT,
    field::SEC_CNT + 1,
    field::SEC_CNT + 2,
    field::SEC_CNT + 3,
];

/// The compared bytes of an EXT_CSD image.
fn compare_bytes<B: ByteSource + ?Sized>(b: &B) -> [u8; COMPARE_FIELDS.len()] {
    let mut out = [0; COMPARE_FIELDS.len()];
    for (o, &i) in out.iter_mut().zip(COMPARE_FIELDS.iter()) {
        *o = b.u8_at(i);
    }
    out
}

/// The host's side of `mmc_select_card_type` from its capability set.
#[must_use]
pub const fn host_mmc_caps(hc: HostCaps) -> HostMmcCaps {
    HostMmcCaps {
        highspeed: hc.contains(HostCaps::MMC_HIGHSPEED),
        ddr_3_3v: hc.contains(HostCaps::DDR_3_3V),
        ddr_1_8v: hc.contains(HostCaps::DDR_1_8V),
        ddr_1_2v: hc.contains(HostCaps::DDR_1_2V),
        hs200_1_8v: hc.contains(HostCaps::HS200_1_8V_SDR),
        hs200_1_2v: hc.contains(HostCaps::HS200_1_2V_SDR),
        hs400_1_8v: hc.contains(HostCaps::HS400_1_8V),
        hs400_1_2v: hc.contains(HostCaps::HS400_1_2V),
        hs400_es: hc.contains(HostCaps::HS400_ES),
    }
}

/// The `mmc_rescan_try_freq` prologue and `mmc_attach_mmc`: power up,
/// CMD0, the CMD1 inquiry, voltage selection, [`init_card`].
pub async fn attach<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    scratch: &mut S,
) -> Result<Card> {
    if ctrl.info().host_caps.contains(HostCaps::NO_MMC) {
        return Err(Unsupported::NotThisCardType.into());
    }
    if !ctrl.card_present() {
        return Err(Error::Device(Fault::NoCard));
    }
    let avail = ctrl.info().ocr_avail;
    ops::power_up(ctrl, hal, avail).await?;
    ctrl.reset_card_for_init(hal).await?;
    ops::go_idle(ctrl, hal).await?;
    let ocr = ops::send_op_cond(ctrl, hal, 0).await?;
    let rocr = ops::select_voltage(ctrl, hal, ocr & !0x7f)?;
    init_card(ctrl, hal, rocr, scratch).await
}

/// `mmc_init_card(host, ocr, NULL)`.
#[allow(clippy::too_many_lines)]
pub async fn init_card<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    ocr: u32,
    scratch: &mut S,
) -> Result<Card> {
    ops::go_idle(ctrl, hal).await?;
    // "If we have a high capacity card, tell it so."
    let rocr = ops::send_op_cond(ctrl, hal, ocr | MMC_OCR_HCS).await?;
    let mut card = Card::blank(CardKind::Mmc, ocr);
    card.rocr = rocr;
    card.raw_cid = ops::all_send_cid(ctrl, hal).await?;
    ctrl.pm.check_cid(card.raw_cid)?;
    card.rca = MMC_RCA;
    ops::set_relative_addr(ctrl, hal, card.rca).await?;
    card.raw_csd = ops::send_csd(ctrl, hal, card.rca).await?;
    card.csd = Csd::decode_mmc(&card.raw_csd)
        .ok_or(Error::Device(Fault::BadRegister(BadRegister::Csd)))?;
    card.cid = Cid::decode_mmc(&card.raw_cid, card.csd.mmca_vsn)
        .ok_or(Error::Device(Fault::BadRegister(BadRegister::Cid)))?;
    card.sectors = card.csd.sectors();
    card.erase_size = card.csd.erase_size;
    ops::select_card(ctrl, hal, card.rca).await?;

    // mmc_read_ext_csd
    let hc = ctrl.info().host_caps;
    let mut cmp = None;
    if card.csd.can_ext_csd() {
        read_ext_csd(ctrl, hal, &card, scratch).await?;
        let e = ExtCsd::decode(
            &DmaBytes(&*scratch),
            card.csd.structure,
            !hc.contains(HostCaps::BOOTPART_NOACC),
            hc.contains(HostCaps::CMD23),
        )
        .ok_or(Error::Device(Fault::BadRegister(BadRegister::ExtCsd)))?;
        cmp = Some(compare_bytes(&DmaBytes(&*scratch)));
        card.erased_byte = e.erased_byte;
        let sel = e.select_card_type(host_mmc_caps(hc));
        card.mmc_avail_type = sel.avail;
        card.hs_max_dtr = sel.hs_max_dtr;
        card.hs200_max_dtr = sel.hs200_max_dtr;
        card.ext_csd = Some(e);
    } else if card.csd.capacity == 4096 * 512 {
        log!(
            hal,
            Error,
            "unable to read EXT_CSD on a possible high capacity card. Card will be ignored."
        );
        return Err(Error::Device(Fault::BadRegister(BadRegister::ExtCsd)));
    }
    // "Cards with density > 2GiB are sector addressed" (mmc_decode_ext_csd),
    // as are those answering CMD1 with HCS.
    let big = card
        .ext_csd
        .is_some_and(|e| u64::from(e.sectors) > (2u64 << 30) / 512);
    if rocr & MMC_OCR_HCS != 0 || big {
        card.blockaddr = true;
    }
    // mmc_blk_alloc: EXT_CSD capacity for sector-addressed devices.
    if let Some(e) = card.ext_csd.filter(|_| card.blockaddr) {
        card.sectors = u64::from(e.sectors);
    }
    // mmc_init_card switches the volatile ERASE_GROUP_DEF before
    // selecting the user partition. A card rejecting CMD6 retains
    // its original erase geometry.
    if let Some(e) = card.ext_csd.filter(|e| e.rev >= 3) {
        let result = switch(
            ctrl,
            hal,
            &card,
            field::ERASE_GROUP_DEF,
            1,
            e.generic_cmd6_time_ms,
            None,
        )
        .await;
        match result {
            Ok(()) => {
                if let Some(x) = &mut card.ext_csd {
                    x.erase_group_def = 1;
                }
            }
            Err(Error::Device(Fault::CardStatus(status)))
                if status.is_set(CardStatus::SWITCH_ERROR) && status.errors() == 0 => {}
            Err(err) => return Err(err),
        }
        card.erase_group_def = card
            .ext_csd
            .as_ref()
            .is_some_and(|x| x.erase_group_def & 1 != 0);
        if card.erase_group_def {
            card.erase_size = e.hc_erase_size;
        }
    }
    card.init_erase();

    if let Some(e) = card.ext_csd {
        let cmd6 = e.generic_cmd6_time_ms;
        // "Ensure eMMC user default partition is enabled"
        if e.part_config & part_config::ACC_MASK != 0 {
            ctrl.partition_pending = true;
            let v = e.part_config & !part_config::ACC_MASK;
            switch(
                ctrl,
                hal,
                &card,
                field::PART_CONFIG,
                v,
                e.part_time_ms,
                None,
            )
            .await?;
            if let Some(x) = &mut card.ext_csd {
                x.part_config = v;
            }
        }
        // "Enable power_off_notification byte in the ext_csd register"
        if e.rev >= 6 {
            match switch(
                ctrl,
                hal,
                &card,
                field::POWER_OFF_NOTIFICATION,
                EXT_CSD_POWER_ON,
                cmd6,
                None,
            )
            .await
            {
                Ok(()) => card.poweroff_notify_on = true,
                Err(Error::Device(Fault::CardStatus(_))) => {}
                Err(e) => return Err(e),
            }
        }

        // mmc_select_timing -> mmc_select_hs
        if card.mmc_avail_type.intersects(MmcCardType::HS) {
            match switch(
                ctrl,
                hal,
                &card,
                field::HS_TIMING,
                timing::HS,
                cmd6,
                Some(Timing::MmcHs),
            )
            .await
            {
                Ok(()) => card.timing = Timing::MmcHs,
                Err(Error::Device(Fault::CardStatus(_))) => {
                    log!(hal, Warn, "switch to high-speed failed");
                }
                Err(e) => return Err(e),
            }
        }
    }
    // mmc_set_bus_speed
    let hz = if card.timing == Timing::MmcHs {
        card.hs_max_dtr
    } else {
        card.csd.max_dtr
    };
    ops::set_clock(ctrl, hal, hz).await?;
    card.clock = ctrl.ios().clock;

    if let (Some(e), Some(cmp)) = (card.ext_csd, cmp) {
        card.bus_width = select_bus_width(ctrl, hal, &card, scratch, &cmp).await?;
        if ctrl.platform().fast_modes() && card.timing == Timing::MmcHs {
            let mode = best_mode(&card, ctrl.info().f_max);
            match set_mode(ctrl, hal, &mut card, scratch, mode).await {
                Err(Error::Device(Fault::TuningFailed)) => {
                    log!(hal, Warn, "eMMC tuning failed, returning to high speed");
                    set_mode(ctrl, hal, &mut card, scratch, Mode::HighSpeed).await?;
                }
                other => other?,
            }
        }
        // "Enable HPI feature (if supported)"
        if e.hpi {
            match switch(
                ctrl,
                hal,
                &card,
                field::HPI_MGMT,
                1,
                e.generic_cmd6_time_ms,
                None,
            )
            .await
            {
                Ok(()) => card.hpi_en = true,
                Err(Error::Device(Fault::CardStatus(_))) => {
                    log!(hal, Warn, "Enabling HPI failed");
                }
                Err(e) => return Err(e),
            }
        }
        // "If cache size is higher than 0, this indicates the existence of
        // cache and it can be turned on."
        if e.cache_size_kib > 0 {
            let t = e.generic_cmd6_time_ms.max(ext_csd::MIN_CACHE_EN_TIMEOUT_MS);
            match switch(ctrl, hal, &card, field::CACHE_CTRL, 1, t, None).await {
                Ok(()) => card.cache_on = true,
                Err(Error::Device(Fault::CardStatus(_))) => {
                    log!(hal, Warn, "Cache is supported, but failed to turn on");
                }
                Err(e) => return Err(e),
            }
        }
    }
    log!(
        hal,
        Info,
        "new {} MMC card at address {:04x}, {} sectors",
        match card.timing {
            Timing::MmcHs400 if card.enhanced_strobe => "HS400ES",
            Timing::MmcHs400 => "HS400",
            Timing::MmcHs200 => "HS200",
            Timing::MmcDdr52 => "DDR52",
            Timing::MmcHs => "high speed",
            _ => "legacy",
        },
        card.rca,
        card.sectors
    );
    ctrl.partition_pending = false;
    Ok(card)
}

/// `mmc_get_ext_csd`: CMD8 (ADTC), 512 bytes into `scratch`.
pub async fn read_ext_csd<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    scratch: &mut S,
) -> Result<()> {
    ops::read_reg(
        ctrl,
        hal,
        card,
        Command::new(opcode::SEND_EXT_CSD, 0, RespType::R1),
        None,
        scratch,
        512,
    )
    .await
}

/// `mmc_select_bus_width`: try 8 then 4 bits (as the host allows), each
/// `BUS_WIDTH` switch confirmed by re-reading EXT_CSD and comparing the
/// read-only fields (`mmc_compare_ext_csds`). Returns the width in force;
/// 1 bit if the host has neither.
pub async fn select_bus_width<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    scratch: &mut S,
    cmp: &[u8; COMPARE_FIELDS.len()],
) -> Result<BusWidth> {
    let info = *ctrl.info();
    if !(info.can_4bit() || info.can_8bit()) {
        return Ok(BusWidth::W1);
    }
    let cmd6 = card.ext_csd.map_or(0, |e| e.generic_cmd6_time_ms);
    let widths: &[(BusWidth, u8)] = if info.can_8bit() {
        &[(BusWidth::W8, bus_width::W8), (BusWidth::W4, bus_width::W4)]
    } else {
        &[(BusWidth::W4, bus_width::W4)]
    };
    for &(w, bits) in widths {
        match switch(ctrl, hal, card, field::BUS_WIDTH, bits, cmd6, None).await {
            Ok(()) => {}
            Err(Error::Device(Fault::CardStatus(_))) => continue,
            Err(e) => return Err(e),
        }
        ops::set_bus_width(ctrl, hal, w).await?;
        let ok = match read_ext_csd(ctrl, hal, card, scratch).await {
            Ok(()) => compare_bytes(&DmaBytes(&*scratch)) == *cmp,
            Err(Error::Device(Fault::Command(_) | Fault::Data(_))) => false,
            Err(e) => return Err(e),
        };
        if ok {
            return Ok(w);
        }
        log!(hal, Warn, "switch to bus width {} failed", w.lines());
    }
    // No candidate passed the read-only EXT_CSD comparison. Restore
    // both sides of the bus before exposing a one-bit fallback.
    if ctrl.ios().bus_width != BusWidth::W1 {
        switch(ctrl, hal, card, field::BUS_WIDTH, bus_width::W1, cmd6, None).await?;
        ops::set_bus_width(ctrl, hal, BusWidth::W1).await?;
        read_ext_csd(ctrl, hal, card, scratch).await?;
        if compare_bytes(&DmaBytes(&*scratch)) != *cmp {
            return Err(Fault::BadRegister(BadRegister::ExtCsd).into());
        }
    }
    Ok(BusWidth::W1)
}

/// `__mmc_switch(card, EXT_CSD_CMD_SET_NORMAL, index, value, timeout_ms,
/// timing, true, false)`: CMD6 (R1b when the host can time the busy
/// period, else R1 and a DAT0 poll), the host timing change if any, then
/// CMD13 with `R1_SWITCH_ERROR` checked (`Err(CardStatus)`, Linux's
/// `-EBADMSG`), restoring the old timing on failure.
pub async fn switch<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    index: usize,
    value: u8,
    timeout_ms: u32,
    new_timing: Option<Timing>,
) -> Result<()> {
    let next = new_timing.map(|timing| crate::Ios {
        timing,
        ..*ctrl.ios()
    });
    switch_transition(ctrl, hal, card, index, value, timeout_ms, next).await
}

// __mmc_switch can defer CMD13 until the host has applied a new
// clock, timing and strobe together (notably HS200 <-> HS400).
async fn switch_transition<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    index: usize,
    value: u8,
    timeout_ms: u32,
    next: Option<crate::Ios>,
) -> Result<()> {
    let index = u8::try_from(index).map_err(|_| Invalid::ExtCsdField(index))?;
    let timeout_ms = if timeout_ms == 0 {
        log!(hal, Warn, "unspecified timeout for CMD6 - use generic");
        ext_csd::DEFAULT_CMD6_TIMEOUT_MS
    } else {
        timeout_ms
    };
    let old = *ctrl.ios();
    let arg = switch_arg(CMD_SET_NORMAL, index, value);
    let c = ops::busy_command(ctrl.info(), opcode::SWITCH, arg, timeout_ms);
    let retries = ctrl.config().retries.cmd;
    ops::cmd(ctrl, hal, c, retries).await?;
    ops::poll_dat0(ctrl, hal, Duration::from_millis(u64::from(timeout_ms))).await?;
    if let Some(ios) = next {
        ctrl.set_ios(hal, ios).await?;
    }
    let st = ops::send_status(ctrl, hal, card.rca).await;
    let st = match st {
        Ok(s) if s.is_set(CardStatus::SWITCH_ERROR) || s.errors() != 0 => {
            Err(Error::Device(Fault::CardStatus(s)))
        }
        Ok(_) => Ok(()),
        Err(e) => Err(e),
    };
    if matches!(st, Err(Error::Device(Fault::CardStatus(_)))) && next.is_some() {
        ctrl.set_ios(hal, old).await?;
    }
    st
}

/// `_mmc_flush_cache`: write back the device cache (`FLUSH_CACHE`, 30 s).
/// A no-op unless the cache was turned on.
pub async fn flush_cache<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
) -> Result<()> {
    if !card.cache_on {
        return Ok(());
    }
    switch(
        ctrl,
        hal,
        card,
        field::FLUSH_CACHE,
        1,
        ext_csd::CACHE_FLUSH_TIMEOUT_MS,
        None,
    )
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_caps_map() {
        let c = host_mmc_caps(HostCaps::MMC_HIGHSPEED | HostCaps::HS200_1_8V_SDR);
        assert!(c.highspeed && c.hs200_1_8v && !c.ddr_1_8v && !c.hs400_es);
        assert_eq!(COMPARE_FIELDS[13], field::SEC_CNT);
    }
}
