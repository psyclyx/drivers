//! Linux's SDHCI PCI tables as data: the `SDHCI_QUIRK*` flag sets
//! (`sdhci.h`), the `sdhci_pci_fixes` rows and the `pci_ids[]` table of
//! `drivers/mmc/host/sdhci-pci-core.c`, the O2 Micro and Genesys Logic rows
//! (`sdhci-pci-o2micro.c`, `sdhci-pci-gli.c`), and the probe-time
//! adjustments those drivers make from the subsystem id and revision.
//!
//! What Linux does in `probe`/`probe_slot` callbacks is kept where it is
//! data (quirks, capabilities, forced flags). Vendor register pokes
//! (O2's PLL setup, GLI's PHY tuning, Intel's DSM and LTR) are the
//! caller's, listed in the README's gaps.

use pure_hw::{PciId, flags};

flags! {
    /// `SDHCI_QUIRK_*` (`sdhci.h`): deviations from the spec, bit-compatible
    /// with `host->quirks`.
    pub struct Quirks(u32) {
        /// Controller doesn't honor resets unless we touch the clock register.
        CLOCK_BEFORE_RESET = 0, "SDHCI_QUIRK_CLOCK_BEFORE_RESET";
        /// Controller has bad caps bits, but really supports DMA.
        FORCE_DMA = 1, "SDHCI_QUIRK_FORCE_DMA";
        /// Controller doesn't like to be reset when there is no card inserted.
        NO_CARD_NO_RESET = 2, "SDHCI_QUIRK_NO_CARD_NO_RESET";
        /// Controller doesn't like clearing the power reg before a change.
        SINGLE_POWER_WRITE = 3, "SDHCI_QUIRK_SINGLE_POWER_WRITE";
        /// Controller has an unusable DMA engine.
        BROKEN_DMA = 5, "SDHCI_QUIRK_BROKEN_DMA";
        /// Controller has an unusable ADMA engine.
        BROKEN_ADMA = 6, "SDHCI_QUIRK_BROKEN_ADMA";
        /// Controller can only DMA from 32-bit aligned addresses.
        DMA_ADDR_32BIT = 7, "SDHCI_QUIRK_32BIT_DMA_ADDR";
        /// Controller can only DMA chunk sizes that are a multiple of 32 bits.
        DMA_SIZE_32BIT = 8, "SDHCI_QUIRK_32BIT_DMA_SIZE";
        /// Controller can only ADMA chunks that are a multiple of 32 bits.
        ADMA_SIZE_32BIT = 9, "SDHCI_QUIRK_32BIT_ADMA_SIZE";
        /// Controller needs to be reset after each request to stay stable.
        RESET_AFTER_REQUEST = 10, "SDHCI_QUIRK_RESET_AFTER_REQUEST";
        /// Controller needs voltage and power writes to happen separately.
        NO_SIMULT_VDD_AND_POWER = 11, "SDHCI_QUIRK_NO_SIMULT_VDD_AND_POWER";
        /// Controller provides an incorrect timeout value for transfers.
        BROKEN_TIMEOUT_VAL = 12, "SDHCI_QUIRK_BROKEN_TIMEOUT_VAL";
        /// Controller has an issue with buffer bits for small transfers.
        BROKEN_SMALL_PIO = 13, "SDHCI_QUIRK_BROKEN_SMALL_PIO";
        /// Controller does not provide transfer-complete interrupt when not busy.
        NO_BUSY_IRQ = 14, "SDHCI_QUIRK_NO_BUSY_IRQ";
        /// Controller has unreliable card detection.
        BROKEN_CARD_DETECTION = 15, "SDHCI_QUIRK_BROKEN_CARD_DETECTION";
        /// Controller reports inverted write-protect state.
        INVERTED_WRITE_PROTECT = 16, "SDHCI_QUIRK_INVERTED_WRITE_PROTECT";
        /// Controller has unusable command queue engine.
        BROKEN_CQE = 17, "SDHCI_QUIRK_BROKEN_CQE";
        /// Controller does not like fast PIO transfers.
        PIO_NEEDS_DELAY = 18, "SDHCI_QUIRK_PIO_NEEDS_DELAY";
        /// Controller does not have a LED.
        NO_LED = 19, "SDHCI_QUIRK_NO_LED";
        /// Controller has to be forced to use block size of 2048 bytes.
        FORCE_BLK_SZ_2048 = 20, "SDHCI_QUIRK_FORCE_BLK_SZ_2048";
        /// Controller cannot do multi-block transfers.
        NO_MULTIBLOCK = 21, "SDHCI_QUIRK_NO_MULTIBLOCK";
        /// Controller can only handle 1-bit data transfers.
        FORCE_1_BIT_DATA = 22, "SDHCI_QUIRK_FORCE_1_BIT_DATA";
        /// Controller needs 10ms delay between applying power and clock.
        DELAY_AFTER_POWER = 23, "SDHCI_QUIRK_DELAY_AFTER_POWER";
        /// Controller uses SDCLK instead of TMCLK for data timeouts.
        DATA_TIMEOUT_USES_SDCLK = 24, "SDHCI_QUIRK_DATA_TIMEOUT_USES_SDCLK";
        /// Controller reports wrong base clock capability.
        CAP_CLOCK_BASE_BROKEN = 25, "SDHCI_QUIRK_CAP_CLOCK_BASE_BROKEN";
        /// Controller cannot support End Attribute in NOP ADMA descriptor.
        NO_ENDATTR_IN_NOPDESC = 26, "SDHCI_QUIRK_NO_ENDATTR_IN_NOPDESC";
        /// Controller uses Auto CMD12 command to stop the transfer.
        MULTIBLOCK_READ_ACMD12 = 28, "SDHCI_QUIRK_MULTIBLOCK_READ_ACMD12";
        /// Controller doesn't have HISPD bit field in HI-SPEED SD card.
        NO_HISPD_BIT = 29, "SDHCI_QUIRK_NO_HISPD_BIT";
        /// Controller treats ADMA descriptors with length 0000h incorrectly.
        BROKEN_ADMA_ZEROLEN_DESC = 30, "SDHCI_QUIRK_BROKEN_ADMA_ZEROLEN_DESC";
    }
}

flags! {
    /// `SDHCI_QUIRK2_*` (`sdhci.h`), bit-compatible with `host->quirks2`.
    pub struct Quirks2(u32) {
        /// Card keeps power while the host controller does not.
        HOST_OFF_CARD_ON = 0, "SDHCI_QUIRK2_HOST_OFF_CARD_ON";
        /// Host does not support CMD23.
        HOST_NO_CMD23 = 1, "SDHCI_QUIRK2_HOST_NO_CMD23";
        /// The system physically doesn't support 1.8v, even if the host does.
        NO_1_8_V = 2, "SDHCI_QUIRK2_NO_1_8_V";
        /// Preset value registers are broken.
        PRESET_VALUE_BROKEN = 3, "SDHCI_QUIRK2_PRESET_VALUE_BROKEN";
        /// Card power needs bus power (runtime PM).
        CARD_ON_NEEDS_BUS_ON = 4, "SDHCI_QUIRK2_CARD_ON_NEEDS_BUS_ON";
        /// Controller has a non-standard host control register.
        BROKEN_HOST_CONTROL = 5, "SDHCI_QUIRK2_BROKEN_HOST_CONTROL";
        /// Controller does not support HS200.
        BROKEN_HS200 = 6, "SDHCI_QUIRK2_BROKEN_HS200";
        /// Controller does not support DDR50.
        BROKEN_DDR50 = 7, "SDHCI_QUIRK2_BROKEN_DDR50";
        /// Stop command (CMD12) can set Transfer Complete when not using MMC_RSP_BUSY.
        STOP_WITH_TC = 8, "SDHCI_QUIRK2_STOP_WITH_TC";
        /// Controller does not support 64-bit DMA.
        BROKEN_64_BIT_DMA = 9, "SDHCI_QUIRK2_BROKEN_64_BIT_DMA";
        /// Need clear transfer mode register before send cmd.
        CLEAR_TRANSFERMODE_REG_BEFORE_CMD = 10, "SDHCI_QUIRK2_CLEAR_TRANSFERMODE_REG_BEFORE_CMD";
        /// Capability register bit-63 indicates HS400 support.
        CAPS_BIT63_FOR_HS400 = 11, "SDHCI_QUIRK2_CAPS_BIT63_FOR_HS400";
        /// Forced tuned clock.
        TUNING_WORK_AROUND = 12, "SDHCI_QUIRK2_TUNING_WORK_AROUND";
        /// Disable the block count for single block transactions.
        SUPPORT_SINGLE = 13, "SDHCI_QUIRK2_SUPPORT_SINGLE";
        /// Controller broken with using ACMD23.
        ACMD23_BROKEN = 14, "SDHCI_QUIRK2_ACMD23_BROKEN";
        /// Broken Clock divider zero in controller.
        CLOCK_DIV_ZERO_BROKEN = 15, "SDHCI_QUIRK2_CLOCK_DIV_ZERO_BROKEN";
        /// Controller has CRC in 136 bit Command Response.
        RSP_136_HAS_CRC = 16, "SDHCI_QUIRK2_RSP_136_HAS_CRC";
        /// Disable HW timeout if the requested timeout is more than the maximum obtainable timeout.
        DISABLE_HW_TIMEOUT = 17, "SDHCI_QUIRK2_DISABLE_HW_TIMEOUT";
        /// Use the 32-bit block count register.
        USE_32BIT_BLK_CNT = 18, "SDHCI_QUIRK2_USE_32BIT_BLK_CNT";
        /// Issue CMD and DATA reset together.
        ISSUE_CMD_DAT_RESET_TOGETHER = 19, "SDHCI_QUIRK2_ISSUE_CMD_DAT_RESET_TOGETHER";
    }
}

flags! {
    /// The `MMC_CAP_*` / `MMC_CAP2_*` host capabilities a board row forces
    /// in its `probe_slot` (bits 0..31 are `MMC_CAP_*` with Linux's
    /// numbers where one exists; the `MMC_CAP2_*` members are given the
    /// free bits 32.. of a `u64`).
    pub struct HostCaps(u64) {
        /// `MMC_CAP_4_BIT_DATA`.
        BIT_DATA_4 = 0, "MMC_CAP_4_BIT_DATA";
        /// `MMC_CAP_MMC_HIGHSPEED`.
        MMC_HIGHSPEED = 1, "MMC_CAP_MMC_HIGHSPEED";
        /// `MMC_CAP_SD_HIGHSPEED`.
        SD_HIGHSPEED = 2, "MMC_CAP_SD_HIGHSPEED";
        /// `MMC_CAP_NEEDS_POLL`.
        NEEDS_POLL = 5, "MMC_CAP_NEEDS_POLL";
        /// `MMC_CAP_8_BIT_DATA`: the board brings the 8 data pins out.
        BIT_DATA_8 = 6, "MMC_CAP_8_BIT_DATA";
        /// `MMC_CAP_NONREMOVABLE`: eMMC.
        NONREMOVABLE = 8, "MMC_CAP_NONREMOVABLE";
        /// `MMC_CAP_WAIT_WHILE_BUSY`: hardware busy detection on R1b.
        WAIT_WHILE_BUSY = 9, "MMC_CAP_WAIT_WHILE_BUSY";
        /// `MMC_CAP_3_3V_DDR`.
        DDR_3_3V = 11, "MMC_CAP_3_3V_DDR";
        /// `MMC_CAP_1_8V_DDR`.
        DDR_1_8V = 12, "MMC_CAP_1_8V_DDR";
        /// `MMC_CAP_1_2V_DDR`.
        DDR_1_2V = 13, "MMC_CAP_1_2V_DDR";
        /// `MMC_CAP_POWER_OFF_CARD`.
        POWER_OFF_CARD = 14, "MMC_CAP_POWER_OFF_CARD";
        /// `MMC_CAP_BUS_WIDTH_TEST`: use CMD14/CMD19 to confirm the bus width.
        BUS_WIDTH_TEST = 15, "MMC_CAP_BUS_WIDTH_TEST";
        /// `MMC_CAP_UHS_SDR12`.
        UHS_SDR12 = 16, "MMC_CAP_UHS_SDR12";
        /// `MMC_CAP_UHS_SDR25`.
        UHS_SDR25 = 17, "MMC_CAP_UHS_SDR25";
        /// `MMC_CAP_UHS_SDR50`.
        UHS_SDR50 = 18, "MMC_CAP_UHS_SDR50";
        /// `MMC_CAP_UHS_SDR104`.
        UHS_SDR104 = 19, "MMC_CAP_UHS_SDR104";
        /// `MMC_CAP_UHS_DDR50`.
        UHS_DDR50 = 20, "MMC_CAP_UHS_DDR50";
        /// `MMC_CAP_NEED_RSP_BUSY`.
        NEED_RSP_BUSY = 22, "MMC_CAP_NEED_RSP_BUSY";
        /// `MMC_CAP_DRIVER_TYPE_A`.
        DRIVER_TYPE_A = 23, "MMC_CAP_DRIVER_TYPE_A";
        /// `MMC_CAP_DRIVER_TYPE_C`.
        DRIVER_TYPE_C = 24, "MMC_CAP_DRIVER_TYPE_C";
        /// `MMC_CAP_DRIVER_TYPE_D`.
        DRIVER_TYPE_D = 25, "MMC_CAP_DRIVER_TYPE_D";
        /// `MMC_CAP_CD_WAKE`.
        CD_WAKE = 28, "MMC_CAP_CD_WAKE";
        /// `MMC_CAP_CMD_DURING_TFR`.
        CMD_DURING_TFR = 29, "MMC_CAP_CMD_DURING_TFR";
        /// `MMC_CAP_CMD23`.
        CMD23 = 30, "MMC_CAP_CMD23";
        /// `MMC_CAP_HW_RESET`.
        HW_RESET = 31, "MMC_CAP_HW_RESET";
        /// `MMC_CAP2_BOOTPART_NOACC`.
        BOOTPART_NOACC = 32, "MMC_CAP2_BOOTPART_NOACC";
        /// `MMC_CAP2_HS200_1_8V_SDR`.
        HS200_1_8V_SDR = 37, "MMC_CAP2_HS200_1_8V_SDR";
        /// `MMC_CAP2_HS200_1_2V_SDR`.
        HS200_1_2V_SDR = 38, "MMC_CAP2_HS200_1_2V_SDR";
        /// `MMC_CAP2_SD_EXP`.
        SD_EXP = 39, "MMC_CAP2_SD_EXP";
        /// `MMC_CAP2_SD_EXP_1_2V`.
        SD_EXP_1_2V = 40, "MMC_CAP2_SD_EXP_1_2V";
        /// `MMC_CAP2_HS400_1_8V`.
        HS400_1_8V = 47, "MMC_CAP2_HS400_1_8V";
        /// `MMC_CAP2_HS400_1_2V`.
        HS400_1_2V = 48, "MMC_CAP2_HS400_1_2V";
        /// `MMC_CAP2_NO_WRITE_PROTECT`.
        NO_WRITE_PROTECT = 50, "MMC_CAP2_NO_WRITE_PROTECT";
        /// `MMC_CAP2_NO_SDIO`.
        NO_SDIO = 51, "MMC_CAP2_NO_SDIO";
        /// `MMC_CAP2_HS400_ES`.
        HS400_ES = 52, "MMC_CAP2_HS400_ES";
        /// `MMC_CAP2_NO_SD`.
        NO_SD = 53, "MMC_CAP2_NO_SD";
        /// `MMC_CAP2_NO_MMC`.
        NO_MMC = 54, "MMC_CAP2_NO_MMC";
        /// `MMC_CAP2_CQE`.
        CQE = 55, "MMC_CAP2_CQE";
        /// `MMC_CAP2_AVOID_3_3V`.
        AVOID_3_3V = 57, "MMC_CAP2_AVOID_3_3V";
    }
}

impl HostCaps {
    /// `MMC_CAP_UHS`.
    pub const UHS: Self = Self(
        Self::UHS_SDR12.0
            | Self::UHS_SDR25.0
            | Self::UHS_SDR50.0
            | Self::UHS_SDR104.0
            | Self::UHS_DDR50.0,
    );
    /// `MMC_CAP_DDR`.
    pub const DDR: Self = Self(Self::DDR_3_3V.0 | Self::DDR_1_8V.0 | Self::DDR_1_2V.0);
    /// `MMC_CAP2_HS200`.
    pub const HS200: Self = Self(Self::HS200_1_8V_SDR.0 | Self::HS200_1_2V_SDR.0);
    /// `MMC_CAP2_HS400`.
    pub const HS400: Self = Self(Self::HS400_1_8V.0 | Self::HS400_1_2V.0);
    /// `MMC_CAP2_HSX00_1_8V`.
    pub const HSX00_1_8V: Self = Self(Self::HS200_1_8V_SDR.0 | Self::HS400_1_8V.0);
    /// `MMC_CAP2_HSX00_1_2V`.
    pub const HSX00_1_2V: Self = Self(Self::HS200_1_2V_SDR.0 | Self::HS400_1_2V.0);
}

/// Which `sdhci_pci_fixes` row a function matched (`sdhci_<name>`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Chip {
    /// `sdhci_ricoh`.
    Ricoh,
    /// `sdhci_ricoh_mmc` (the capabilities are forced, `ricoh_mmc_probe_slot`).
    RicohMmc,
    /// `sdhci_ene_712`.
    Ene712,
    /// `sdhci_ene_714` (resets CMD/DAT after every `set_ios`).
    Ene714,
    /// `sdhci_cafe` (Marvell 88ALP01).
    Cafe,
    /// `sdhci_intel_qrk`.
    IntelQrk,
    /// `sdhci_intel_mrst_hc0`.
    IntelMrstHc0,
    /// `sdhci_intel_mrst_hc1_hc2` (one slot).
    IntelMrstHc1Hc2,
    /// `sdhci_intel_mfd_sd`.
    IntelMfdSd,
    /// `sdhci_intel_mfd_sdio`.
    IntelMfdSdio,
    /// `sdhci_intel_mfd_emmc`.
    IntelMfdEmmc,
    /// `sdhci_intel_pch_sdio`.
    IntelPchSdio,
    /// `sdhci_intel_byt_emmc`.
    IntelBytEmmc,
    /// `sdhci_intel_glk_emmc` (CQE capable).
    IntelGlkEmmc,
    /// `sdhci_ni_byt_sdio`.
    NiBytSdio,
    /// `sdhci_intel_byt_sdio`.
    IntelBytSdio,
    /// `sdhci_intel_byt_sd`.
    IntelBytSd,
    /// `sdhci_intel_mrfld_mmc` (per-function slot types).
    IntelMrfldMmc,
    /// `sdhci_jmicron`.
    Jmicron,
    /// `sdhci_syskt`.
    Syskt,
    /// `sdhci_via`.
    Via,
    /// `sdhci_rtsx`.
    Rtsx,
    /// `sdhci_amd` (class match on AMD).
    Amd,
    /// `sdhci_o2` (`sdhci-pci-o2micro.c`).
    O2,
    /// `sdhci_arasan` (`sdhci-pci-arasan.c`).
    Arasan,
    /// `sdhci_snps` (`sdhci-pci-dwc-mshc.c`).
    Snps,
    /// `sdhci_gl9750` (`sdhci-pci-gli.c`).
    Gl9750,
    /// `sdhci_gl9755`.
    Gl9755,
    /// `sdhci_gl9763e`.
    Gl9763e,
    /// `sdhci_gl9767`.
    Gl9767,
    /// The generic class match: no fixes at all.
    Generic,
}

/// One `sdhci_pci_fixes` row plus what its `probe_slot` forces, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Board {
    /// Which row.
    pub chip: Chip,
    /// `fixes->quirks`.
    pub quirks: Quirks,
    /// `fixes->quirks2`.
    pub quirks2: Quirks2,
    /// Host capabilities the row's `probe_slot` adds (`mmc->caps |= ..`).
    pub caps: HostCaps,
    /// `__sdhci_read_caps(host, NULL, &caps, &caps1)`: capabilities forced
    /// instead of read (`ricoh_mmc_probe_slot`).
    pub caps_override: Option<(u32, u32)>,
    /// `host->timeout_clk` forced, in kHz (`byt_emmc_probe_slot` on BSW).
    pub timeout_clk_khz: Option<u32>,
    /// `sdhci_enable_v4_mode` called by `probe_slot` (GLI).
    pub v4_mode: bool,
    /// `fixes->allow_runtime_pm` (informational).
    pub allow_runtime_pm: bool,
}

impl Board {
    /// A row with these quirks and nothing else.
    const fn new(chip: Chip, quirks: Quirks, quirks2: Quirks2) -> Self {
        Self {
            chip,
            quirks,
            quirks2,
            caps: HostCaps::NONE,
            caps_override: None,
            timeout_clk_khz: None,
            v4_mode: false,
            allow_runtime_pm: false,
        }
    }
    const fn caps(mut self, caps: HostCaps) -> Self {
        self.caps = caps;
        self
    }
    const fn rpm(mut self) -> Self {
        self.allow_runtime_pm = true;
        self
    }
    /// The generic controller: no quirks.
    pub const GENERIC: Self = Self::new(Chip::Generic, Quirks::NONE, Quirks2::NONE);
    /// `sdhci_ricoh`.
    pub const RICOH: Self = Self::new(
        Chip::Ricoh,
        Quirks(Quirks::DMA_ADDR_32BIT.0 | Quirks::FORCE_DMA.0 | Quirks::CLOCK_BEFORE_RESET.0),
        Quirks2::NONE,
    );
    /// `sdhci_ricoh_mmc`: capabilities forced to SDMA, 3.3 V, high speed,
    /// 33 MHz timeout/base clocks.
    pub const RICOH_MMC: Self = Self {
        caps_override: Some((
            0x21 | (0x21 << 8) | (1 << 7) | (1 << 24) | (1 << 21) | (1 << 22),
            0,
        )),
        ..Self::new(
            Chip::RicohMmc,
            Quirks(
                Quirks::DMA_ADDR_32BIT.0
                    | Quirks::CLOCK_BEFORE_RESET.0
                    | Quirks::NO_CARD_NO_RESET.0,
            ),
            Quirks2::NONE,
        )
    };
    /// `sdhci_ene_712`.
    pub const ENE_712: Self = Self::new(
        Chip::Ene712,
        Quirks(Quirks::SINGLE_POWER_WRITE.0 | Quirks::BROKEN_DMA.0),
        Quirks2::NONE,
    );
    /// `sdhci_ene_714`.
    pub const ENE_714: Self = Self::new(
        Chip::Ene714,
        Quirks(Quirks::SINGLE_POWER_WRITE.0 | Quirks::BROKEN_DMA.0),
        Quirks2::NONE,
    );
    /// `sdhci_cafe`.
    pub const CAFE: Self = Self::new(
        Chip::Cafe,
        Quirks(
            Quirks::NO_SIMULT_VDD_AND_POWER.0
                | Quirks::NO_BUSY_IRQ.0
                | Quirks::BROKEN_CARD_DETECTION.0
                | Quirks::BROKEN_TIMEOUT_VAL.0,
        ),
        Quirks2::NONE,
    );
    /// `sdhci_intel_qrk`.
    pub const INTEL_QRK: Self = Self::new(Chip::IntelQrk, Quirks::NO_HISPD_BIT, Quirks2::NONE);
    /// `sdhci_intel_mrst_hc0`.
    pub const INTEL_MRST_HC0: Self = Self::new(
        Chip::IntelMrstHc0,
        Quirks(Quirks::BROKEN_ADMA.0 | Quirks::NO_HISPD_BIT.0),
        Quirks2::NONE,
    )
    .caps(HostCaps::BIT_DATA_8);
    /// `sdhci_intel_mrst_hc1_hc2`.
    pub const INTEL_MRST_HC1_HC2: Self = Self::new(
        Chip::IntelMrstHc1Hc2,
        Quirks(Quirks::BROKEN_ADMA.0 | Quirks::NO_HISPD_BIT.0),
        Quirks2::NONE,
    );
    /// `sdhci_intel_mfd_sd`.
    pub const INTEL_MFD_SD: Self = Self::new(
        Chip::IntelMfdSd,
        Quirks::NO_ENDATTR_IN_NOPDESC,
        Quirks2::NONE,
    )
    .rpm();
    /// `sdhci_intel_mfd_sdio`.
    pub const INTEL_MFD_SDIO: Self = Self::new(
        Chip::IntelMfdSdio,
        Quirks::NO_ENDATTR_IN_NOPDESC,
        Quirks2::HOST_OFF_CARD_ON,
    )
    .caps(HostCaps(
        HostCaps::POWER_OFF_CARD.0 | HostCaps::NONREMOVABLE.0,
    ))
    .rpm();
    /// `sdhci_intel_mfd_emmc`.
    pub const INTEL_MFD_EMMC: Self = Self::new(
        Chip::IntelMfdEmmc,
        Quirks::NO_ENDATTR_IN_NOPDESC,
        Quirks2::NONE,
    )
    .caps(HostCaps(
        HostCaps::BIT_DATA_8.0 | HostCaps::NONREMOVABLE.0 | HostCaps::BOOTPART_NOACC.0,
    ))
    .rpm();
    /// `sdhci_intel_pch_sdio`.
    pub const INTEL_PCH_SDIO: Self =
        Self::new(Chip::IntelPchSdio, Quirks::BROKEN_ADMA, Quirks2::NONE)
            .caps(HostCaps::BIT_DATA_8);
    const BYT_QUIRKS: Quirks = Quirks(Quirks::NO_ENDATTR_IN_NOPDESC.0 | Quirks::NO_LED.0);
    const BYT_EMMC_CAPS: HostCaps = HostCaps(
        HostCaps::BIT_DATA_8.0
            | HostCaps::NONREMOVABLE.0
            | HostCaps::HW_RESET.0
            | HostCaps::DDR_1_8V.0
            | HostCaps::CMD_DURING_TFR.0
            | HostCaps::WAIT_WHILE_BUSY.0,
    );
    /// `sdhci_intel_byt_emmc`.
    pub const INTEL_BYT_EMMC: Self = Self::new(
        Chip::IntelBytEmmc,
        Self::BYT_QUIRKS,
        Quirks2(
            Quirks2::PRESET_VALUE_BROKEN.0
                | Quirks2::CAPS_BIT63_FOR_HS400.0
                | Quirks2::STOP_WITH_TC.0,
        ),
    )
    .caps(Self::BYT_EMMC_CAPS)
    .rpm();
    /// `sdhci_intel_glk_emmc` (`glk_emmc_probe_slot` adds CQE and, except
    /// on GLK itself, HS400ES; the DMI-keyed exceptions are the caller's).
    pub const INTEL_GLK_EMMC: Self = Self::new(
        Chip::IntelGlkEmmc,
        Self::BYT_QUIRKS,
        Quirks2(
            Quirks2::PRESET_VALUE_BROKEN.0
                | Quirks2::CAPS_BIT63_FOR_HS400.0
                | Quirks2::STOP_WITH_TC.0,
        ),
    )
    .caps(HostCaps(Self::BYT_EMMC_CAPS.0 | HostCaps::CQE.0))
    .rpm();
    /// `sdhci_ni_byt_sdio`.
    pub const NI_BYT_SDIO: Self = Self::new(
        Chip::NiBytSdio,
        Self::BYT_QUIRKS,
        Quirks2(Quirks2::HOST_OFF_CARD_ON.0 | Quirks2::PRESET_VALUE_BROKEN.0),
    )
    .caps(HostCaps(
        HostCaps::POWER_OFF_CARD.0 | HostCaps::NONREMOVABLE.0 | HostCaps::WAIT_WHILE_BUSY.0,
    ))
    .rpm();
    /// `sdhci_intel_byt_sdio`.
    pub const INTEL_BYT_SDIO: Self = Self::new(
        Chip::IntelBytSdio,
        Self::BYT_QUIRKS,
        Quirks2(Quirks2::HOST_OFF_CARD_ON.0 | Quirks2::PRESET_VALUE_BROKEN.0),
    )
    .caps(HostCaps(
        HostCaps::POWER_OFF_CARD.0 | HostCaps::NONREMOVABLE.0 | HostCaps::WAIT_WHILE_BUSY.0,
    ))
    .rpm();
    /// `sdhci_intel_byt_sd`.
    pub const INTEL_BYT_SD: Self = Self::new(
        Chip::IntelBytSd,
        Self::BYT_QUIRKS,
        Quirks2(
            Quirks2::CARD_ON_NEEDS_BUS_ON.0
                | Quirks2::PRESET_VALUE_BROKEN.0
                | Quirks2::STOP_WITH_TC.0,
        ),
    )
    .caps(HostCaps(HostCaps::WAIT_WHILE_BUSY.0 | HostCaps::CD_WAKE.0))
    .rpm();
    /// `sdhci_intel_mrfld_mmc` (the per-function caps are in
    /// [`mrfld_function_caps`]).
    pub const INTEL_MRFLD_MMC: Self = Self::new(
        Chip::IntelMrfldMmc,
        Quirks::NO_ENDATTR_IN_NOPDESC,
        Quirks2(Quirks2::BROKEN_HS200.0 | Quirks2::PRESET_VALUE_BROKEN.0),
    )
    .rpm();
    /// `sdhci_jmicron` (`jmicron_probe_slot` adds `MMC_CAP_BUS_WIDTH_TEST`;
    /// the revision-0 quirks are in [`board_for_identity`]).
    pub const JMICRON: Self =
        Self::new(Chip::Jmicron, Quirks::NONE, Quirks2::NONE).caps(HostCaps::BUS_WIDTH_TEST);
    /// `sdhci_syskt`.
    pub const SYSKT: Self = Self::new(Chip::Syskt, Quirks::NO_SIMULT_VDD_AND_POWER, Quirks2::NONE);
    /// `sdhci_via` (revision 0x10 adds `DELAY_AFTER_POWER`, see [`board_for_identity`]).
    pub const VIA: Self = Self::new(Chip::Via, Quirks::NONE, Quirks2::NONE);
    /// `sdhci_rtsx`.
    pub const RTSX: Self = Self::new(
        Chip::Rtsx,
        Quirks::NONE,
        Quirks2(
            Quirks2::PRESET_VALUE_BROKEN.0 | Quirks2::BROKEN_64_BIT_DMA.0 | Quirks2::BROKEN_DDR50.0,
        ),
    )
    .caps(HostCaps::HS200);
    /// `sdhci_amd` (`amd_probe` adds `CLEAR_TRANSFERMODE_REG_BEFORE_CMD`
    /// on chipsets before Carrizo's NL revision, which needs the SMBus
    /// device's revision: the caller's).
    pub const AMD: Self = Self::new(Chip::Amd, Quirks::NONE, Quirks2::NONE);
    /// `sdhci_o2` (`sdhci_pci_o2_probe_slot` adds `BROKEN_DDR50` to every
    /// slot and per-device extras, see [`board_for_identity`]).
    pub const O2: Self = Self::new(
        Chip::O2,
        Quirks::NO_ENDATTR_IN_NOPDESC,
        Quirks2(Quirks2::CLEAR_TRANSFERMODE_REG_BEFORE_CMD.0 | Quirks2::BROKEN_DDR50.0),
    );
    /// `sdhci_arasan`.
    pub const ARASAN: Self = Self::new(Chip::Arasan, Quirks::NONE, Quirks2::NONE);
    /// `sdhci_snps`.
    pub const SNPS: Self = Self::new(Chip::Snps, Quirks::NONE, Quirks2::NONE);
    /// `sdhci_gl9750`.
    pub const GL9750: Self = Self {
        v4_mode: true,
        ..Self::new(
            Chip::Gl9750,
            Quirks::NO_ENDATTR_IN_NOPDESC,
            Quirks2::BROKEN_DDR50,
        )
        .caps(HostCaps::NO_SDIO)
    };
    /// `sdhci_gl9755`.
    pub const GL9755: Self = Self {
        v4_mode: true,
        ..Self::new(
            Chip::Gl9755,
            Quirks::NO_ENDATTR_IN_NOPDESC,
            Quirks2::BROKEN_DDR50,
        )
        .caps(HostCaps::NO_SDIO)
    };
    /// `sdhci_gl9763e` (eMMC; the CQE bit depends on a PCI config register,
    /// `PCIE_GLI_9763E_MB`).
    pub const GL9763E: Self = Self {
        v4_mode: true,
        allow_runtime_pm: true,
        ..Self::new(Chip::Gl9763e, Quirks::NO_ENDATTR_IN_NOPDESC, Quirks2::NONE).caps(HostCaps(
            HostCaps::BIT_DATA_8.0
                | HostCaps::DDR_1_8V.0
                | HostCaps::NONREMOVABLE.0
                | HostCaps::HS200_1_8V_SDR.0
                | HostCaps::HS400_1_8V.0
                | HostCaps::HS400_ES.0
                | HostCaps::NO_SDIO.0
                | HostCaps::NO_SD.0,
        ))
    };
    /// `sdhci_gl9767`.
    pub const GL9767: Self = Self {
        v4_mode: true,
        ..Self::new(
            Chip::Gl9767,
            Quirks::NO_ENDATTR_IN_NOPDESC,
            Quirks2::BROKEN_DDR50,
        )
        .caps(HostCaps(HostCaps::NO_SDIO.0 | HostCaps::SD_EXP.0))
    };
}

/// PCI vendor ids (`include/linux/pci_ids.h`).
pub mod vendor {
    /// `PCI_VENDOR_ID_RICOH`.
    pub const RICOH: u16 = 0x1180;
    /// `PCI_VENDOR_ID_ENE`.
    pub const ENE: u16 = 0x1524;
    /// `PCI_VENDOR_ID_MARVELL`.
    pub const MARVELL: u16 = 0x11ab;
    /// `PCI_VENDOR_ID_JMICRON`.
    pub const JMICRON: u16 = 0x197b;
    /// `PCI_VENDOR_ID_SYSKONNECT`.
    pub const SYSKONNECT: u16 = 0x1148;
    /// `PCI_VENDOR_ID_VIA`.
    pub const VIA: u16 = 0x1106;
    /// `PCI_VENDOR_ID_REALTEK`.
    pub const REALTEK: u16 = 0x10ec;
    /// `PCI_VENDOR_ID_INTEL`.
    pub const INTEL: u16 = 0x8086;
    /// `PCI_VENDOR_ID_O2`.
    pub const O2: u16 = 0x1217;
    /// `PCI_VENDOR_ID_ARASAN`.
    pub const ARASAN: u16 = 0x16e6;
    /// `PCI_VENDOR_ID_SYNOPSYS`.
    pub const SYNOPSYS: u16 = 0x16c3;
    /// `PCI_VENDOR_ID_GLI`.
    pub const GLI: u16 = 0x17a0;
    /// `PCI_VENDOR_ID_AMD`.
    pub const AMD: u16 = 0x1022;
    /// `PCI_VENDOR_ID_NI`.
    pub const NI: u16 = 0x1093;
    /// `PCI_VENDOR_ID_SAMSUNG`.
    pub const SAMSUNG: u16 = 0x144d;
    /// `PCI_VENDOR_ID_SONY`.
    pub const SONY: u16 = 0x104d;
    /// `PCI_VENDOR_ID_REDHAT_QUMRANET`: QEMU's `sdhci-pci`.
    pub const REDHAT_QEMU: u16 = 0x1b36;
}

/// QEMU's `-device sdhci-pci` (`PCI_DEVICE_ID_REDHAT_SDHCI`): class
/// 0x080501, no table row, bound by the generic class match.
pub const QEMU_SDHCI: PciId = PciId::new(vendor::REDHAT_QEMU, 0x0007);

const fn id(vendor: u16, device: u16) -> PciId {
    PciId::new(vendor, device)
}

/// `pci_ids[]` of `sdhci-pci-core.c`, in order, without the subdevice and
/// class rows (which [`board_for_identity`] applies).
pub const PCI_IDS: &[(PciId, Board)] = &[
    (id(vendor::RICOH, 0x0822), Board::RICOH),
    (id(vendor::RICOH, 0x0843), Board::RICOH_MMC),
    (id(vendor::RICOH, 0xe822), Board::RICOH_MMC),
    (id(vendor::RICOH, 0xe823), Board::RICOH_MMC),
    (id(vendor::ENE, 0x0550), Board::ENE_712),
    (id(vendor::ENE, 0x0551), Board::ENE_712),
    (id(vendor::ENE, 0x0750), Board::ENE_714),
    (id(vendor::ENE, 0x0751), Board::ENE_714),
    (id(vendor::MARVELL, 0x4101), Board::CAFE),
    (id(vendor::JMICRON, 0x2381), Board::JMICRON),
    (id(vendor::JMICRON, 0x2382), Board::JMICRON),
    (id(vendor::JMICRON, 0x2391), Board::JMICRON),
    (id(vendor::JMICRON, 0x2392), Board::JMICRON),
    (id(vendor::SYSKONNECT, 0x8000), Board::SYSKT),
    (id(vendor::VIA, 0x95d0), Board::VIA),
    (id(vendor::REALTEK, 0x5250), Board::RTSX),
    (id(vendor::INTEL, 0x08a7), Board::INTEL_QRK),
    (id(vendor::INTEL, 0x0807), Board::INTEL_MRST_HC0),
    (id(vendor::INTEL, 0x0808), Board::INTEL_MRST_HC1_HC2),
    (id(vendor::INTEL, 0x084f), Board::INTEL_MRST_HC1_HC2),
    (id(vendor::INTEL, 0x0820), Board::INTEL_MFD_SD),
    (id(vendor::INTEL, 0x0821), Board::INTEL_MFD_SDIO),
    (id(vendor::INTEL, 0x0822), Board::INTEL_MFD_SDIO),
    (id(vendor::INTEL, 0x0823), Board::INTEL_MFD_EMMC),
    (id(vendor::INTEL, 0x0824), Board::INTEL_MFD_EMMC),
    (id(vendor::INTEL, 0x8809), Board::INTEL_PCH_SDIO),
    (id(vendor::INTEL, 0x880a), Board::INTEL_PCH_SDIO),
    (id(vendor::INTEL, 0x0f14), Board::INTEL_BYT_EMMC),
    // SDHCI_PCI_SUBDEVICE(INTEL, BYT_SDIO, NI, 7884, ni_byt_sdio) precedes this row.
    (id(vendor::INTEL, 0x0f15), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x0f16), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x0f50), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x2294), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x2295), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x2296), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x08f9), Board::INTEL_MFD_SD),
    (id(vendor::INTEL, 0x08fa), Board::INTEL_MFD_SDIO),
    (id(vendor::INTEL, 0x08fb), Board::INTEL_MFD_SDIO),
    (id(vendor::INTEL, 0x08e5), Board::INTEL_MFD_EMMC),
    (id(vendor::INTEL, 0x08e6), Board::INTEL_MFD_EMMC),
    (id(vendor::INTEL, 0x1190), Board::INTEL_MRFLD_MMC),
    (id(vendor::INTEL, 0x9d2b), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x9d2c), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x9d2d), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x19db), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x18db), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x0acc), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x0ad0), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x0aca), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x1acc), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x1ad0), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x1aca), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x5acc), Board::INTEL_BYT_EMMC),
    (id(vendor::INTEL, 0x5ad0), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x5aca), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x31cc), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x31d0), Board::INTEL_BYT_SDIO),
    (id(vendor::INTEL, 0x31ca), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x9dc4), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x9df5), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0xa375), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x34c4), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x34f8), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x4b47), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x4b48), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x02c4), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x02f5), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x06f5), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x4dc4), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x4df8), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x98c4), Board::INTEL_GLK_EMMC),
    (id(vendor::INTEL, 0x98f8), Board::INTEL_BYT_SD),
    (id(vendor::INTEL, 0x54c4), Board::INTEL_GLK_EMMC),
    (id(vendor::O2, 0x8120), Board::O2),
    (id(vendor::O2, 0x8220), Board::O2),
    (id(vendor::O2, 0x8221), Board::O2),
    (id(vendor::O2, 0x8320), Board::O2),
    (id(vendor::O2, 0x8321), Board::O2),
    (id(vendor::O2, 0x8520), Board::O2),
    (id(vendor::O2, 0x8420), Board::O2),
    (id(vendor::O2, 0x8421), Board::O2),
    (id(vendor::O2, 0x8620), Board::O2),
    (id(vendor::O2, 0x8621), Board::O2),
    (id(vendor::O2, 0x9860), Board::O2),
    (id(vendor::O2, 0x9861), Board::O2),
    (id(vendor::O2, 0x9862), Board::O2),
    (id(vendor::O2, 0x9863), Board::O2),
    (id(vendor::ARASAN, 0x0670), Board::ARASAN),
    (id(vendor::SYNOPSYS, 0xc202), Board::SNPS),
    (id(vendor::GLI, 0x9750), Board::GL9750),
    (id(vendor::GLI, 0x9755), Board::GL9755),
    (id(vendor::GLI, 0xe763), Board::GL9763E),
    (id(vendor::GLI, 0x9767), Board::GL9767),
];

/// The one `SDHCI_PCI_SUBDEVICE` row: `(id, subsystem, board)`.
pub const PCI_SUBDEVICE_IDS: &[(PciId, PciId, Board)] = &[(
    id(vendor::INTEL, 0x0f15),
    id(vendor::NI, 0x7884),
    Board::NI_BYT_SDIO,
)];

/// `pci_match_id(pci_ids, ..)` on vendor/device alone: the row for `id`,
/// `None` when only a class match could bind it (use [`board_for_identity`]).
#[must_use]
pub fn board_for(id: PciId) -> Option<Board> {
    PCI_IDS.iter().find(|(i, _)| *i == id).map(|(_, b)| *b)
}

/// Everything configuration space tells `sdhci_pci_probe` about a function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PciIdentity {
    /// Vendor/device.
    pub id: PciId,
    /// Subsystem vendor/device.
    pub subsystem: PciId,
    /// `PCI_REVISION_ID`.
    pub revision: u8,
    /// The 24-bit class code (`pci_dev.class`).
    pub class: u32,
}

impl PciIdentity {
    /// An identity with an SDHCI class, zero subsystem and revision (for
    /// a table lookup by id alone).
    #[must_use]
    pub const fn from_id(id: PciId) -> Self {
        Self {
            id,
            subsystem: PciId::new(0, 0),
            revision: 0,
            class: crate::regs::pci::CLASS_SYSTEM_SDHCI | 0x01,
        }
    }
    /// `(class & 0xFF)`: the programming interface (`PCI_SDHCI_IF*`).
    #[inline]
    #[must_use]
    pub const fn interface(&self) -> u8 {
        (self.class & 0xff) as u8
    }
    /// Does the class match `SYSTEM_SDHCI` under `PCI_CLASS_MASK`?
    #[inline]
    #[must_use]
    pub const fn is_sdhci_class(&self) -> bool {
        self.class & crate::regs::pci::CLASS_MASK == crate::regs::pci::CLASS_SYSTEM_SDHCI
    }
}

/// The whole of `pci_ids[]` plus the `probe`/`probe_slot` adjustments that
/// depend on configuration-space identity:
///
/// * the NI subdevice row before the plain Baytrail SDIO row;
/// * the AMD class row and the generic class row (`PCI_CLASS_SYSTEM_SDHCI`);
/// * `ricoh_probe`: Samsung/Sony subsystems get `NO_CARD_NO_RESET`;
/// * `jmicron_probe`: revision 0 gets the 32-bit DMA, reset-after-request
///   and small-PIO quirks (the ADMA engine check needs the vendor version
///   register, see [`crate::ctrl::Controller::jmicron_vendor_quirks`]);
/// * `via_probe`: revision 0x10 gets `DELAY_AFTER_POWER`;
/// * `sdhci_pci_o2_probe_slot`: Seabird1 and GG8 get `PRESET_VALUE_BROKEN`.
///
/// `None` when `sdhci-pci` would not bind: not in the table and not the
/// SDHCI class.
#[must_use]
pub fn board_for_identity(pci: &PciIdentity) -> Option<Board> {
    let mut board = PCI_SUBDEVICE_IDS
        .iter()
        .find(|(i, s, _)| *i == pci.id && *s == pci.subsystem)
        .map(|(_, _, b)| *b)
        .or_else(|| board_for(pci.id))
        .or_else(|| {
            if pci.is_sdhci_class() {
                Some(if pci.id.vendor == vendor::AMD {
                    Board::AMD
                } else {
                    Board::GENERIC
                })
            } else {
                None
            }
        })?;
    match board.chip {
        Chip::Ricoh
            if pci.subsystem.vendor == vendor::SAMSUNG || pci.subsystem.vendor == vendor::SONY =>
        {
            board.quirks |= Quirks::NO_CARD_NO_RESET;
        }
        Chip::Jmicron if pci.revision == 0 => {
            board.quirks |= Quirks::DMA_ADDR_32BIT
                | Quirks::DMA_SIZE_32BIT
                | Quirks::ADMA_SIZE_32BIT
                | Quirks::RESET_AFTER_REQUEST
                | Quirks::BROKEN_SMALL_PIO;
        }
        Chip::Via if pci.revision == 0x10 => {
            board.quirks |= Quirks::DELAY_AFTER_POWER;
        }
        Chip::O2 if matches!(pci.id.device, 0x8621 | 0x9860..=0x9863) => {
            board.quirks2 |= Quirks2::PRESET_VALUE_BROKEN;
            board.caps |= HostCaps::NO_SDIO;
            if pci.id.device != 0x8621 {
                board.caps |= HostCaps::HW_RESET | HostCaps::SD_EXP | HostCaps::SD_EXP_1_2V;
            }
        }
        Chip::O2 if matches!(pci.id.device, 0x8620) => {
            board.caps |= HostCaps::NO_SDIO;
        }
        Chip::IntelBytEmmc if pci.id.device == 0x2294 => {
            // byt_emmc_probe_slot: BSW_EMMC timeout_clk = 1000 kHz
            board.timeout_clk_khz = Some(1000);
        }
        _ => {}
    }
    Some(board)
}

/// `intel_mrfld_mmc_probe_slot`: the Merrifield controller's four PCI
/// functions are an eMMC, an eMMC, an SD slot and an SDIO slot. Returns
/// the caps and extra quirks for `function` (`PCI_FUNC(devfn)`), `None`
/// for other functions (`-ENODEV`).
#[must_use]
pub const fn mrfld_function_caps(function: u8) -> Option<(HostCaps, Quirks2)> {
    match function {
        0 | 1 => Some((
            HostCaps(HostCaps::NONREMOVABLE.0 | HostCaps::BIT_DATA_8.0 | HostCaps::DDR_1_8V.0),
            Quirks2::NONE,
        )),
        2 => Some((HostCaps::NONE, Quirks2::NO_1_8_V)),
        3 => Some((
            HostCaps(HostCaps::NONREMOVABLE.0 | HostCaps::POWER_OFF_CARD.0),
            Quirks2::NONE,
        )),
        _ => None,
    }
}

/// `jmicron_probe_slot`: on revision 0 chips a vendor version below 0xAC
/// has "lots of nasty glitches in the ADMA engine" (`BROKEN_ADMA`).
#[must_use]
pub const fn jmicron_adma_broken(revision: u8, vendor_version: u8) -> bool {
    revision == 0 && vendor_version < 0xac
}

/// `sdhci_pci_o2_probe_slot`: `O2_SD_VENDOR_SETTING` bit 0 means
/// `MULTIBLOCK_READ_ACMD12` on the SDS/Seabird/Fujin2 generation.
#[must_use]
pub const fn o2_vendor_setting_quirks(device: u16, vendor_setting: u32) -> Quirks {
    if matches!(device, 0x8420 | 0x8421 | 0x8520 | 0x8620 | 0x8621) && vendor_setting & 1 != 0 {
        Quirks::MULTIBLOCK_READ_ACMD12
    } else {
        Quirks::NONE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_shape() {
        assert_eq!(
            PCI_IDS.len(),
            92,
            "pci_ids[] rows minus subdevice and class rows"
        );
        assert_eq!(board_for(id(vendor::RICOH, 0x0822)), Some(Board::RICOH));
        assert_eq!(board_for(QEMU_SDHCI), None);
        let b = board_for_identity(&PciIdentity {
            id: QEMU_SDHCI,
            subsystem: id(0x1af4, 0x1100),
            revision: 0,
            class: 0x08_0501,
        })
        .unwrap();
        assert_eq!(b.chip, Chip::Generic);
        assert!(b.quirks.is_empty() && b.quirks2.is_empty());
        // Not SDHCI class, not in the table: no bind.
        assert!(
            board_for_identity(&PciIdentity {
                id: id(0x1234, 0x5678),
                subsystem: id(0, 0),
                revision: 0,
                class: 0x01_0601,
            })
            .is_none()
        );
        // AMD class row.
        let amd = board_for_identity(&PciIdentity {
            id: id(vendor::AMD, 0x7906),
            subsystem: id(0, 0),
            revision: 0,
            class: 0x08_0501,
        })
        .unwrap();
        assert_eq!(amd.chip, Chip::Amd);
        // NI subdevice row beats the plain Baytrail SDIO row.
        let ni = board_for_identity(&PciIdentity {
            id: id(vendor::INTEL, 0x0f15),
            subsystem: id(vendor::NI, 0x7884),
            revision: 0,
            class: 0x08_0501,
        })
        .unwrap();
        assert_eq!(ni.chip, Chip::NiBytSdio);
        let byt = board_for_identity(&PciIdentity::from_id(id(vendor::INTEL, 0x0f15))).unwrap();
        assert_eq!(byt.chip, Chip::IntelBytSdio);
        assert!(byt.quirks2.contains(Quirks2::PRESET_VALUE_BROKEN));
    }

    #[test]
    fn probe_adjustments() {
        let ricoh = board_for_identity(&PciIdentity {
            id: id(vendor::RICOH, 0x0822),
            subsystem: id(vendor::SONY, 1),
            revision: 0,
            class: 0x08_0501,
        })
        .unwrap();
        assert!(ricoh.quirks.contains(Quirks::NO_CARD_NO_RESET));
        assert!(!Board::RICOH.quirks.contains(Quirks::NO_CARD_NO_RESET));
        let jm0 = board_for_identity(&PciIdentity::from_id(id(vendor::JMICRON, 0x2381))).unwrap();
        assert!(
            jm0.quirks
                .contains(Quirks::RESET_AFTER_REQUEST | Quirks::BROKEN_SMALL_PIO)
        );
        let mut jm1 = PciIdentity::from_id(id(vendor::JMICRON, 0x2381));
        jm1.revision = 1;
        assert_eq!(board_for_identity(&jm1).unwrap().quirks, Quirks::NONE);
        assert!(
            jmicron_adma_broken(0, 0xab)
                && !jmicron_adma_broken(0, 0xac)
                && !jmicron_adma_broken(1, 0)
        );
        let mut via = PciIdentity::from_id(id(vendor::VIA, 0x95d0));
        via.revision = 0x10;
        assert!(
            board_for_identity(&via)
                .unwrap()
                .quirks
                .contains(Quirks::DELAY_AFTER_POWER)
        );
        let o2 = board_for_identity(&PciIdentity::from_id(id(vendor::O2, 0x8621))).unwrap();
        assert!(
            o2.quirks2
                .contains(Quirks2::PRESET_VALUE_BROKEN | Quirks2::BROKEN_DDR50)
        );
        assert!(o2.caps.contains(HostCaps::NO_SDIO));
        let gg8 = board_for_identity(&PciIdentity::from_id(id(vendor::O2, 0x9860))).unwrap();
        assert!(gg8.caps.contains(HostCaps::SD_EXP | HostCaps::HW_RESET));
        assert_eq!(
            o2_vendor_setting_quirks(0x8520, 1),
            Quirks::MULTIBLOCK_READ_ACMD12
        );
        assert_eq!(o2_vendor_setting_quirks(0x8320, 1), Quirks::NONE);
        assert_eq!(
            board_for(id(vendor::INTEL, 0x2294))
                .unwrap()
                .timeout_clk_khz,
            None
        );
        assert_eq!(
            board_for_identity(&PciIdentity::from_id(id(vendor::INTEL, 0x2294)))
                .unwrap()
                .timeout_clk_khz,
            Some(1000)
        );
        assert!(
            mrfld_function_caps(2)
                .unwrap()
                .1
                .contains(Quirks2::NO_1_8_V)
        );
        assert!(mrfld_function_caps(4).is_none());
        assert_eq!(Board::RICOH_MMC.caps_override, Some((0x0160_21a1, 0)));
        const { assert!(Board::GL9755.v4_mode) };
        assert!(
            Board::INTEL_GLK_EMMC
                .caps
                .contains(HostCaps::CQE | HostCaps::BIT_DATA_8)
        );
        assert_eq!(
            std::format!("{:?}", Quirks::NO_LED | Quirks::BROKEN_ADMA),
            "{BROKEN_ADMA, NO_LED}"
        );
    }
}
