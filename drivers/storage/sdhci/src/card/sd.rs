//! SD memory card initialisation: `mmc_attach_sd`, `mmc_sd_get_cid`,
//! `mmc_sd_init_card`, `mmc_sd_setup_card`, `mmc_read_switch`,
//! `mmc_sd_switch_hs` (`drivers/mmc/core/sd.c`, `sd_ops.c`).
//!
//! Hosts with an explicit UHS policy negotiate S18R, perform CMD11, then
//! select a common drive strength, current limit and access mode. Voltage
//! and tuning failures retry once after a power cycle with S18R clear.

use hw::Hal;
use hw::{DmaBuffer, Mmio, log};

use crate::card::ops;
use crate::card::{Card, CardKind, NoUhs};
use crate::ctrl::Controller;
use crate::error::{BadRegister, Error, Fault, Result, Unsupported, Wait};
use crate::ios::{BusWidth, DriverType, SignalVoltage, Timing};
use crate::platform::Platform;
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
pub async fn attach<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    scratch: &mut S,
) -> Result<Card> {
    if ctrl.info().host_caps.contains(HostCaps::NO_SD) {
        return Err(Unsupported::NotThisCardType.into());
    }
    if !ctrl.card_present() {
        return Err(Error::Device(Fault::NoCard));
    }
    let avail = ctrl.info().ocr_avail;
    ops::power_up(ctrl, hal, avail).await?;
    ops::go_idle(ctrl, hal).await?;
    // mmc_send_if_cond_pcie: a v2 card must see CMD8 before ACMD41.
    let r = ops::send_if_cond(ctrl, hal, avail).await;
    if matches!(r, Err(Error::Gone)) {
        return Err(Error::Gone);
    }
    hw::ignore(hal, Wait::IfCond, r);
    let ocr = ops::send_app_op_cond(ctrl, hal, 0).await?;
    let ocr = ocr & !0x7f;
    let rocr = ops::select_voltage(ctrl, hal, ocr)?;
    init_card(ctrl, hal, rocr, scratch).await
}

/// `mmc_sd_get_cid`: CMD0, CMD8 (CCS if answered), ACMD41 with the
/// negotiated window until power-up, CMD2. Returns the raw CID and the
/// card's OCR.
pub async fn get_cid<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    ocr: u32,
) -> Result<([u32; 4], u32)> {
    identify(ctrl, hal, ocr, ctrl.platform().fast_modes())
        .await
        .map(|(cid, rocr, _)| (cid, rocr))
}

fn max_current<M: Mmio, D: DmaBuffer>(ctrl: &Controller<M, D, impl crate::platform::Host>) -> u32 {
    let ma = ocr::host_max_current(ctrl.ios().vdd, ctrl.info().max_current);
    ctrl.platform().sd_current(ma)
}

async fn identify<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    ocr: u32,
    allow_uhs: bool,
) -> Result<([u32; 4], u32, Option<NoUhs>)> {
    let mut request_low = allow_uhs
        && ctrl.info().can_uhs()
        && ctrl.info().can_4bit()
        && ctrl.info().signaling_180
        && ctrl.ios().signal_voltage == SignalVoltage::V330;
    let mut why = if request_low {
        NoUhs::Refused
    } else {
        NoUhs::NotAsked
    };
    loop {
        ops::go_idle(ctrl, hal).await?;
        let mut arg = ocr & !ocr::SD_OCR_S18R;
        match ops::send_if_cond(ctrl, hal, ocr).await {
            Ok(()) => {
                arg |= SD_OCR_CCS;
                if request_low {
                    arg |= ocr::SD_OCR_S18R;
                }
            }
            Err(Error::Device(Fault::Command(_) | Fault::IfCondMismatch)) => {}
            Err(e) => return Err(e),
        }
        if max_current(ctrl) > 150 {
            arg |= SD_OCR_XPC;
        }
        let mut rocr = ops::send_app_op_cond(ctrl, hal, arg).await?;
        if arg & ocr::SD_OCR_S18R != 0 && ocr::Ocr(rocr).ccs() && ocr::Ocr(rocr).s18a() {
            match switch_voltage(ctrl, hal).await {
                Ok(()) => {}
                Err(
                    e @ (Error::Device(
                        Fault::VoltageSwitchFailed
                        | Fault::Command(_)
                        | Fault::CardStatus(_)
                        | Fault::Supply {
                            index: 1,
                            kind: hw::Kind::Device | hw::Kind::Invalid | hw::Kind::Unsupported,
                        },
                    )
                    | Error::Unsupported(Unsupported::SignalVoltage)),
                ) if ctrl.platform().check_power(false).is_ok() => {
                    log!(
                        hal,
                        Warn,
                        "CMD11 failed, retrying SD identification at high voltage"
                    );
                    ops::power_off(ctrl, hal).await?;
                    ops::power_up(ctrl, hal, ocr).await?;
                    request_low = false;
                    why = NoUhs::Failed(e);
                    continue;
                }
                Err(e) => return Err(e),
            }
        } else {
            rocr &= !ocr::SD_OCR_S18R;
        }
        let why = (!ocr::Ocr(rocr).s18a()).then_some(why);
        return Ok((ops::all_send_cid(ctrl, hal).await?, rocr, why));
    }
}

// linux: mmc_set_uhs_voltage and mmc_host_set_uhs_voltage. The card
// drives the data lines low before VQMMC changes and high after restart.
async fn switch_voltage<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
) -> Result<()> {
    let resp = ops::cmd(
        ctrl,
        hal,
        Command::new(opcode::SWITCH_VOLTAGE, 0, RespType::R1),
        0,
    )
    .await?;
    let status = resp.card_status();
    if status.errors() != 0 {
        return Err(Fault::CardStatus(status).into());
    }
    for high in [false, true] {
        if high {
            let hz = ctrl.ios().clock;
            ops::set_clock(ctrl, hal, 0).await?;
            ctrl.start_signal_voltage_switch(hal, SignalVoltage::V180)
                .await?;
            hw::wait::delay(hal, ctrl.timeouts().uhs_clock_gate).await;
            ops::set_clock(ctrl, hal, hz).await?;
        }
        hw::wait::delay(hal, ctrl.timeouts().uhs_switch_delay).await;
        let ps = ctrl.present_state();
        if ps.is_all_ones() {
            return Err(Error::Gone);
        }
        if ps.get(crate::regs::PresentState::DATA_LVL) != if high { 15 } else { 0 } {
            return Err(Fault::VoltageSwitchFailed.into());
        }
    }
    Ok(())
}

/// `mmc_sd_init_card(host, ocr, NULL)`: identify, address, read the CSD,
/// select, set up (SCR, SD Status, switch caps, read-only), then high
/// speed, the clock, and a 4-bit bus.
pub async fn init_card<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    ocr: u32,
    scratch: &mut S,
) -> Result<Card> {
    let allow_uhs = ctrl.platform().fast_modes();
    match init_mode(ctrl, hal, ocr, scratch, allow_uhs).await {
        Err(e @ Error::Device(Fault::TuningFailed | Fault::SwitchRejected { .. })) if allow_uhs => {
            log!(
                hal,
                Warn,
                "SD UHS negotiation failed, falling back after power cycle"
            );
            ops::power_off(ctrl, hal).await?;
            ops::power_up(ctrl, hal, ocr).await?;
            let mut card = init_mode(ctrl, hal, ocr, scratch, false).await?;
            card.no_uhs = Some(NoUhs::Failed(e));
            Ok(card)
        }
        result => result,
    }
}

async fn init_mode<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    ocr: u32,
    scratch: &mut S,
    allow_uhs: bool,
) -> Result<Card> {
    let (raw_cid, rocr, no_uhs) = identify(ctrl, hal, ocr, allow_uhs).await?;
    let mut card = Card::blank(CardKind::Sd, ocr);
    card.rocr = rocr;
    card.no_uhs = no_uhs;
    card.raw_cid = raw_cid;
    ctrl.pm.check_cid(raw_cid)?;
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

    if ocr::Ocr(rocr).s18a() {
        wide_bus(ctrl, hal, &mut card).await?;
        uhs(ctrl, hal, &mut card, scratch).await?;
    } else {
        if switch_hs(ctrl, hal, &mut card, scratch).await? {
            ops::set_timing(ctrl, hal, Timing::SdHs).await?;
            card.timing = Timing::SdHs;
        }
        ops::set_clock(ctrl, hal, card.max_clock()).await?;
        card.clock = ctrl.ios().clock;
        wide_bus(ctrl, hal, &mut card).await?;
    }
    log!(
        hal,
        Info,
        "new {} SD card at address {:04x}, {} sectors",
        if card.timing.is_uhs() {
            "UHS-I"
        } else if card.timing == Timing::SdHs {
            "high speed"
        } else {
            "default speed"
        },
        card.rca,
        card.sectors
    );
    ctrl.partition_pending = false;
    Ok(card)
}

/// `mmc_sd_setup_card`: SCR, SD Status, the erase geometry, the switch
/// capabilities, and the write-protect switch.
pub async fn setup_card<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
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
    // The switch of the slot, or the card itself says so.
    if ctrl.read_only() || card.csd.readonly {
        card.readonly = true;
    }
    Ok(())
}

/// `mmc_read_switch`: CMD6 mode 0 for the function groups; fills
/// `sw_caps`. Cards before SCR v1.10 or without the switch class are
/// skipped; a failed read is a warning (`-EINVAL`-class), not an error.
pub async fn read_switch<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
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
pub async fn switch_hs<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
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

async fn wide_bus<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &mut Card,
) -> Result<()> {
    if ctrl.info().can_4bit() && card.scr.is_some_and(|s| s.wide_bus()) {
        let response = ops::app(
            ctrl,
            hal,
            card.rca,
            Command::new(opcode::APP_SET_BUS_WIDTH, SD_BUS_WIDTH_4, RespType::R1),
        )
        .await?;
        let status = response.card_status();
        if status.errors() != 0 {
            return Err(Fault::CardStatus(status).into());
        }
        ops::set_bus_width(ctrl, hal, BusWidth::W4).await?;
        card.bus_width = BusWidth::W4;
    }
    Ok(())
}

/// Highest mutually supported UHS-I speed, in Linux
/// `sd_update_bus_speed_mode` preference order. Returns timing, the CMD6
/// function number and the maximum card clock in Hz.
#[must_use]
pub fn choose_uhs(host: HostCaps, modes: u8) -> Option<(Timing, u8, u32)> {
    let sdr50 = HostCaps::UHS_SDR104 | HostCaps::UHS_SDR50;
    let sdr25 = sdr50 | HostCaps::UHS_SDR25;
    let sdr12 = sdr25 | HostCaps::UHS_SDR12;
    [
        (
            HostCaps::UHS_SDR104,
            Timing::UhsSdr104,
            switch::SDR104,
            208_000_000,
        ),
        (
            HostCaps::UHS_DDR50,
            Timing::UhsDdr50,
            switch::DDR50,
            50_000_000,
        ),
        (sdr50, Timing::UhsSdr50, switch::SDR50, 100_000_000),
        (sdr25, Timing::UhsSdr25, switch::SDR25, 50_000_000),
        (sdr12, Timing::UhsSdr12, switch::SDR12, 25_000_000),
    ]
    .into_iter()
    .find_map(|(caps, timing, mode, hz)| {
        (host.intersects(caps) && modes & (1 << mode) != 0).then_some((timing, mode, hz))
    })
}

async fn function<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    scratch: &mut S,
    group: u8,
    value: u8,
) -> Result<()> {
    let c = Command::new(
        opcode::SWITCH,
        switch::arg(switch::SET, group, value),
        RespType::R1,
    );
    ops::read_reg(ctrl, hal, card, c, None, scratch, 64).await?;
    let mut b = [0; 64];
    scratch.read_bytes(0, &mut b);
    if SwitchStatus(&b).selected(group) != value {
        return Err(Fault::SwitchRejected { group, value }.into());
    }
    Ok(())
}

// linux: mmc_sd_init_uhs_card. CMD6 groups 3 and 4 precede group 1.
async fn uhs<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &mut Card,
    scratch: &mut S,
) -> Result<()> {
    let host = ctrl.info().host_caps;
    let unsupported = Fault::SwitchRejected {
        group: switch::GRP_ACCESS,
        value: switch::SDR12,
    };
    if card.bus_width != BusWidth::W4 {
        return Err(unsupported.into());
    }
    let (timing, mode, hz) = choose_uhs(host, card.sw_caps.sd3_bus_mode).ok_or(unsupported)?;
    let drive = ctrl.platform().sd_driver();
    let has_driver = match drive {
        DriverType::A => host.contains(HostCaps::DRIVER_TYPE_A),
        DriverType::C => host.contains(HostCaps::DRIVER_TYPE_C),
        DriverType::D => host.contains(HostCaps::DRIVER_TYPE_D),
        DriverType::B => false,
    };
    if has_driver && card.sw_caps.sd3_drv_type & drive.mask() != 0 {
        let value = drive.hc2() as u8;
        function(ctrl, hal, card, scratch, switch::GRP_DRIVER, value).await?;
        card.drive_strength = value;
        let mut ios = *ctrl.ios();
        ios.drv_type = drive;
        ctrl.set_ios(hal, ios).await?;
    }
    if matches!(
        timing,
        Timing::UhsSdr50 | Timing::UhsSdr104 | Timing::UhsDdr50
    ) {
        let ma = max_current(ctrl);
        if let Some(value) = (switch::CURRENT_200..=switch::CURRENT_800)
            .rev()
            .find(|&i| {
                ma >= 200 * (1 + u32::from(i)) && card.sw_caps.sd3_curr_limit & (1 << i) != 0
            })
        {
            function(ctrl, hal, card, scratch, switch::GRP_CURRENT, value).await?;
        }
    }
    function(ctrl, hal, card, scratch, switch::GRP_ACCESS, mode).await?;
    card.sd_bus_speed = mode;
    card.sw_caps.uhs_max_dtr = hz;
    card.timing = timing;
    ops::set_timing(ctrl, hal, timing).await?;
    ops::set_clock(ctrl, hal, hz).await?;
    card.clock = ctrl.ios().clock;
    card.retune_period = ctrl.tune_card(hal, card, scratch).await?.unwrap_or(0);
    Ok(())
}
