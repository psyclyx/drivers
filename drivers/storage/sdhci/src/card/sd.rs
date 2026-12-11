//! SD memory card initialisation: `mmc_attach_sd`, `mmc_sd_get_cid`,
//! `mmc_sd_init_card`, `mmc_sd_setup_card`, `mmc_read_switch`,
//! `mmc_sd_switch_hs` (`drivers/mmc/core/sd.c`, `sd_ops.c`).
//!
//! The card comes up at default or high speed with a 4-bit bus where both
//! sides allow it. UHS-I (the 1.8 V switch with CMD11 and tuning) is not
//! driven from here: `S18R` is never requested, so a UHS card answers
//! without `S18A` and stays at 3.3 V, exactly as Linux treats a host
//! without UHS capabilities.

use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, log};

use crate::card::ops;
use crate::card::{Card, CardKind};
use crate::ctrl::Controller;
use crate::error::{BadRegister, Error, Fault, Result, Wait};
use crate::ios::{BusWidth, Timing};
use crate::quirks::HostCaps;
use crate::wire::cmd::{Command, RespType, opcode};
use crate::wire::csd::ccc;
use crate::wire::ocr::{self, SD_OCR_CCS, SD_OCR_XPC};
use crate::wire::scr::{self, switch};
use crate::wire::{Cid, Csd, Scr, SdStatus, SwitchStatus};

/// `HIGH_SPEED_MAX_DTR`: 50 MHz.
pub const HIGH_SPEED_MAX_DTR: u32 = 50_000_000;
/// `SD_MODE_HIGH_SPEED` in the group 1 support byte.
pub const SD_MODE_HIGH_SPEED: u8 = 1 << 1;
/// `SD_BUS_WIDTH_4`: ACMD6's argument for a 4-bit bus.
pub const SD_BUS_WIDTH_4: u32 = 2;

/// The `mmc_rescan_try_freq` prologue and `mmc_attach_sd`: power up at the
/// host's voltages, CMD0, CMD8 (ignored if unanswered), the ACMD41
/// inquiry, voltage selection, then [`init_card`]. `Err(Command(Timeout))`
/// from the inquiry means no SD card answers (try
/// [`mmc::attach`](crate::card::mmc::attach)).
pub async fn attach<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    scratch: &mut S,
) -> Result<Card> {
    if !ctrl.card_present() {
        return Err(Error::Device(Fault::NoCard));
    }
    let avail = ctrl.info().ocr_avail;
    ops::power_up(ctrl, hal, avail).await?;
    ops::go_idle(ctrl, hal).await?;
    // mmc_send_if_cond_pcie: a v2 card must see CMD8 before ACMD41.
    let r = ops::send_if_cond(ctrl, hal, avail).await;
    hw::ignore(hal, Wait::IfCond, r);
    let ocr = ops::send_app_op_cond(ctrl, hal, 0).await?;
    let ocr = ocr & !0x7f;
    let rocr = ops::select_voltage(ctrl, hal, ocr)?;
    init_card(ctrl, hal, rocr, scratch).await
}

/// `mmc_sd_get_cid`: CMD0, CMD8 (CCS if answered), ACMD41 with the
/// negotiated window until power-up, CMD2. Returns the raw CID and the
/// card's OCR.
pub async fn get_cid<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
) -> Result<([u32; 4], u32)> {
    ops::go_idle(ctrl, hal).await?;
    let mut ocr = ocr;
    // "If SD_SEND_IF_COND indicates an SD 2.0 compliant card and we
    // should ask it for HC support."
    if ops::send_if_cond(ctrl, hal, ocr).await.is_ok() {
        ocr |= SD_OCR_CCS;
    }
    // "If the host can supply more than 150mA at current voltage, XPC
    // should be set to 1."
    let vdd = ctrl.ios().vdd;
    if ocr::host_max_current(vdd, ctrl.info().max_current) > 150 {
        ocr |= SD_OCR_XPC;
    }
    let rocr = ops::send_app_op_cond(ctrl, hal, ocr).await?;
    let cid = ops::all_send_cid(ctrl, hal).await?;
    Ok((cid, rocr))
}

/// `mmc_sd_init_card(host, ocr, NULL)`: identify, address, read the CSD,
/// select, set up (SCR, SD Status, switch caps, read-only), then high
/// speed, the clock, and a 4-bit bus.
pub async fn init_card<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
    scratch: &mut S,
) -> Result<Card> {
    let (raw_cid, rocr) = get_cid(ctrl, hal, ocr).await?;
    let mut card = Card::blank(CardKind::Sd, ocr);
    card.rocr = rocr;
    card.raw_cid = raw_cid;
    card.rca = ops::send_relative_addr(ctrl, hal).await?;
    card.raw_csd = ops::send_csd(ctrl, hal, card.rca).await?;
    card.csd = Csd::decode_sd(&card.raw_csd, ocr::Ocr(rocr).is_sduc())
        .ok_or(Error::Device(Fault::BadRegister(BadRegister::Csd)))?;
    card.cid = Cid::decode_sd(&card.raw_cid);
    card.blockaddr = card.csd.blockaddr;
    card.sectors = card.csd.sectors();
    card.erase_size = card.csd.erase_size;
    ops::select_card(ctrl, hal, card.rca).await?;
    setup_card(ctrl, hal, &mut card, scratch).await?;

    if switch_hs(ctrl, hal, &mut card, scratch).await? {
        ops::set_timing(ctrl, hal, Timing::SdHs).await?;
        card.timing = Timing::SdHs;
    }
    ops::set_clock(ctrl, hal, card.max_clock()).await?;
    card.clock = ctrl.ios().clock;
    if ctrl.info().can_4bit() && card.scr.is_some_and(|s| s.wide_bus()) {
        ops::app(
            ctrl,
            hal,
            card.rca,
            Command::new(opcode::APP_SET_BUS_WIDTH, SD_BUS_WIDTH_4, RespType::R1),
        )
        .await?;
        ops::set_bus_width(ctrl, hal, BusWidth::W4).await?;
        card.bus_width = BusWidth::W4;
    }
    log!(
        hal,
        Info,
        "new {} SD card at address {:04x}, {} sectors",
        if card.timing == Timing::SdHs {
            "high speed"
        } else {
            "default speed"
        },
        card.rca,
        card.sectors
    );
    Ok(card)
}

/// `mmc_sd_setup_card`: SCR, SD Status, the erase geometry, the switch
/// capabilities, and the write-protect switch.
pub async fn setup_card<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    card: &mut Card,
    scratch: &mut S,
) -> Result<()> {
    // mmc_app_send_scr
    ops::read_reg(
        ctrl,
        hal,
        card,
        Command::new(opcode::APP_SEND_SCR, 0, RespType::R1),
        Some(card.rca),
        scratch,
        8,
    )
    .await?;
    let mut b = [0u8; 8];
    scratch.read_bytes(0, &mut b);
    let s = Scr::decode(&b).ok_or(Error::Device(Fault::BadRegister(BadRegister::Scr)))?;
    card.scr = Some(s);
    card.erased_byte = s.erased_byte;

    // mmc_read_ssr: "card lacks mandatory SD Status function" is a warning.
    if card.csd.cmdclass & ccc::APP_SPEC != 0 {
        ops::read_reg(
            ctrl,
            hal,
            card,
            Command::new(opcode::APP_SD_STATUS, 0, RespType::R1),
            Some(card.rca),
            scratch,
            64,
        )
        .await?;
        let mut b = [0u8; 64];
        scratch.read_bytes(0, &mut b);
        card.ssr = Some(SdStatus::decode(&b, s.sda_spec3));
    } else {
        log!(hal, Warn, "card lacks mandatory SD Status function");
    }
    card.init_erase();

    read_switch(ctrl, hal, card, scratch).await?;
    if ctrl.read_only() {
        card.readonly = true;
    }
    Ok(())
}

/// `mmc_read_switch`: CMD6 mode 0 for the function groups; fills
/// `sw_caps`. Cards before SCR v1.10 or without the switch class are
/// skipped; a failed read is a warning (`-EINVAL`-class), not an error.
pub async fn read_switch<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    card: &mut Card,
    scratch: &mut S,
) -> Result<()> {
    let Some(s) = card.scr else { return Ok(()) };
    if s.sda_vsn < scr::spec::V1 {
        return Ok(());
    }
    if card.csd.cmdclass & ccc::SWITCH == 0 {
        log!(
            hal,
            Warn,
            "card lacks mandatory switch function, performance might suffer"
        );
        return Ok(());
    }
    let c = Command::new(
        opcode::SWITCH,
        switch::arg(switch::CHECK, switch::GRP_ACCESS, switch::ACCESS_DEF),
        RespType::R1,
    );
    match ops::read_reg(ctrl, hal, card, c, None, scratch, 64).await {
        Ok(()) => {}
        Err(Error::Device(Fault::Command(_) | Fault::Data(_))) => {
            log!(hal, Warn, "problem reading Bus Speed modes");
            return Ok(());
        }
        Err(e) => return Err(e),
    }
    let mut b = [0u8; 64];
    scratch.read_bytes(0, &mut b);
    let st = SwitchStatus(&b);
    if st.bus_speed_support() & SD_MODE_HIGH_SPEED != 0 {
        card.sw_caps.hs_max_dtr = HIGH_SPEED_MAX_DTR;
    }
    if s.sda_spec3 {
        card.sw_caps.sd3_bus_mode = st.bus_speed_support();
        card.sw_caps.sd3_drv_type = st.driver_type_support();
        card.sw_caps.sd3_curr_limit = st.current_limit_support();
    }
    Ok(())
}

/// `mmc_sd_switch_hs`: CMD6 mode 1 to high speed when card and host both
/// can. `Ok(true)` if the card switched; `Ok(false)` if not attempted or
/// the card stayed at default speed ("Problem switching card into
/// high-speed mode!").
pub async fn switch_hs<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    card: &mut Card,
    scratch: &mut S,
) -> Result<bool> {
    let Some(s) = card.scr else { return Ok(false) };
    if s.sda_vsn < scr::spec::V1
        || card.csd.cmdclass & ccc::SWITCH == 0
        || !ctrl.info().host_caps.contains(HostCaps::SD_HIGHSPEED)
        || card.sw_caps.hs_max_dtr == 0
    {
        return Ok(false);
    }
    let c = Command::new(
        opcode::SWITCH,
        switch::arg(switch::SET, switch::GRP_ACCESS, switch::ACCESS_HS),
        RespType::R1,
    );
    ops::read_reg(ctrl, hal, card, c, None, scratch, 64).await?;
    let mut b = [0u8; 64];
    scratch.read_bytes(0, &mut b);
    if SwitchStatus(&b).selected(switch::GRP_ACCESS) != switch::ACCESS_HS {
        log!(hal, Warn, "Problem switching card into high-speed mode!");
        return Ok(false);
    }
    Ok(true)
}
