//! Linux's tables as data: the `struct intel_lpss_platform_info` rows of
//! `drivers/mfd/intel-lpss-pci.c` and `intel-lpss-acpi.c` (input clock,
//! clock name, the software-node properties the host controller driver
//! reads), `intel_lpss_pci_ids[]`, `intel_lpss_acpi_ids[]`, and the
//! `QUIRK_*` flags with the machines Linux applies them to.

use hw::pci::vendor::INTEL;
use hw::{PciId, PciKey, flags};

use crate::wire::Function;

flags! {
    /// `QUIRK_*` (`drivers/mfd/intel-lpss.h`), bit-compatible with Linux.
    pub struct Quirks(u32) {
        /// `QUIRK_IGNORE_RESOURCE_CONFLICTS`: an unused ACPI GEXP device
        /// overlaps the I2C4 window; the caller should not refuse the
        /// region for it.
        IGNORE_RESOURCE_CONFLICTS = 0, "QUIRK_IGNORE_RESOURCE_CONFLICTS";
        /// `QUIRK_CLOCK_DIVIDER_UNITY`: the firmware left the divider
        /// misconfigured; force it to 1:1 at probe.
        CLOCK_DIVIDER_UNITY = 1, "QUIRK_CLOCK_DIVIDER_UNITY";
    }
}

/// `enum pxa_ssp_type`'s LPSS members (`include/linux/pxa2xx_ssp.h`), the
/// `intel,spi-pxa2xx-type` property.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u32)]
pub enum SspType {
    /// `LPSS_LPT_SSP`.
    Lpt = 11,
    /// `LPSS_BYT_SSP`.
    Byt = 12,
    /// `LPSS_BSW_SSP`.
    Bsw = 13,
    /// `LPSS_SPT_SSP`.
    Spt = 14,
    /// `LPSS_BXT_SSP`.
    Bxt = 15,
    /// `LPSS_CNL_SSP`.
    Cnl = 16,
}

/// The software-node properties a row hands the host controller driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Props {
    /// I2C (`i2c-designware-platdrv`): SDA hold, SDA and SCL fall times
    /// in ns (0: not given, Linux's 300 ns default).
    I2c {
        /// `i2c-sda-hold-time-ns`.
        sda_hold_ns: u32,
        /// `i2c-sda-falling-time-ns`.
        sda_fall_ns: u32,
        /// `i2c-scl-falling-time-ns`.
        scl_fall_ns: u32,
    },
    /// UART (`8250_dw`): `reg-io-width` 4, `reg-shift` 2,
    /// `snps,uart-16550-compatible`.
    Uart {
        /// `reg-io-width`.
        reg_io_width: u32,
        /// `reg-shift`.
        reg_shift: u32,
        /// `snps,uart-16550-compatible`.
        dw_16550_compatible: bool,
    },
    /// SPI (`spi-pxa2xx`): `intel,spi-pxa2xx-type`.
    Spi {
        /// The SSP flavour.
        ssp: SspType,
    },
}

/// `struct intel_lpss_platform_info` without the resources: what Linux
/// knows about a function before reading it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// `clk_rate`: the function's input clock in Hz.
    pub clk_rate: u64,
    /// `clk_con_id`: the clock's connection name (`"baudclk"` for UARTs).
    pub clk_con_id: Option<&'static str>,
    /// The software-node properties.
    pub props: Props,
}

impl Info {
    /// The function the row is for (the hardware's `LPSS_PRIV_CAPS` is
    /// what Linux trusts; a row disagreeing with it changes nothing but
    /// which properties apply).
    #[must_use]
    pub const fn function(&self) -> Function {
        match self.props {
            Props::I2c { .. } => Function::I2c,
            Props::Uart { .. } => Function::Uart,
            Props::Spi { .. } => Function::Spi,
        }
    }
}

const fn i2c(clk_rate: u64, sda_hold_ns: u32, sda_fall_ns: u32, scl_fall_ns: u32) -> Info {
    Info {
        clk_rate,
        clk_con_id: None,
        props: Props::I2c {
            sda_hold_ns,
            sda_fall_ns,
            scl_fall_ns,
        },
    }
}

const fn uart(clk_rate: u64) -> Info {
    Info {
        clk_rate,
        clk_con_id: Some("baudclk"),
        props: Props::Uart {
            reg_io_width: 4,
            reg_shift: 2,
            dw_16550_compatible: true,
        },
    }
}

const fn spi(clk_rate: u64, ssp: SspType) -> Info {
    Info {
        clk_rate,
        clk_con_id: None,
        props: Props::Spi { ssp },
    }
}

/// The `*_info` rows of `intel-lpss-pci.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Board {
    /// `spt_spi_info`.
    SptSpi,
    /// `spt_i2c_info`.
    SptI2c,
    /// `spt_uart_info`.
    SptUart,
    /// `bxt_spi_info`.
    BxtSpi,
    /// `bxt_uart_info`.
    BxtUart,
    /// `bxt_i2c_info`.
    BxtI2c,
    /// `apl_i2c_info`.
    AplI2c,
    /// `glk_i2c_info`.
    GlkI2c,
    /// `cnl_spi_info`.
    CnlSpi,
    /// `cnl_i2c_info`.
    CnlI2c,
    /// `ehl_i2c_info`.
    EhlI2c,
    /// `tgl_spi_info`.
    TglSpi,
}

impl Board {
    /// The row's contents.
    #[must_use]
    pub const fn info(self) -> Info {
        match self {
            Self::SptSpi => spi(120_000_000, SspType::Spt),
            Self::SptI2c => i2c(120_000_000, 230, 0, 0),
            Self::SptUart => uart(120_000_000),
            Self::BxtSpi => spi(100_000_000, SspType::Bxt),
            Self::BxtUart => uart(100_000_000),
            Self::BxtI2c => i2c(133_000_000, 42, 171, 208),
            Self::AplI2c => i2c(133_000_000, 207, 171, 208),
            Self::GlkI2c => i2c(133_000_000, 313, 171, 290),
            Self::CnlSpi => spi(120_000_000, SspType::Cnl),
            Self::CnlI2c => i2c(216_000_000, 230, 0, 0),
            Self::EhlI2c => i2c(100_000_000, 42, 171, 208),
            Self::TglSpi => spi(100_000_000, SspType::Cnl),
        }
    }
}

/// `intel_lpss_pci_ids[]` (Intel device ids), generated from
/// `drivers/mfd/intel-lpss-pci.c` in Linux's order; the comment is its
/// platform heading.
pub const PCI_IDS: &[(u16, Board)] = &[
    (0x02a8, Board::SptUart), // CML-LP
    (0x02a9, Board::SptUart), // CML-LP
    (0x02aa, Board::CnlSpi),  // CML-LP
    (0x02ab, Board::CnlSpi),  // CML-LP
    (0x02c5, Board::CnlI2c),  // CML-LP
    (0x02c6, Board::CnlI2c),  // CML-LP
    (0x02c7, Board::SptUart), // CML-LP
    (0x02e8, Board::CnlI2c),  // CML-LP
    (0x02e9, Board::CnlI2c),  // CML-LP
    (0x02ea, Board::CnlI2c),  // CML-LP
    (0x02eb, Board::CnlI2c),  // CML-LP
    (0x02fb, Board::CnlSpi),  // CML-LP
    (0x06a8, Board::SptUart), // CML-H
    (0x06a9, Board::SptUart), // CML-H
    (0x06aa, Board::CnlSpi),  // CML-H
    (0x06ab, Board::CnlSpi),  // CML-H
    (0x06c7, Board::SptUart), // CML-H
    (0x06e8, Board::CnlI2c),  // CML-H
    (0x06e9, Board::CnlI2c),  // CML-H
    (0x06ea, Board::CnlI2c),  // CML-H
    (0x06eb, Board::CnlI2c),  // CML-H
    (0x06fb, Board::CnlSpi),  // CML-H
    (0x0aac, Board::BxtI2c),  // BXT A-Step
    (0x0aae, Board::BxtI2c),  // BXT A-Step
    (0x0ab0, Board::BxtI2c),  // BXT A-Step
    (0x0ab2, Board::BxtI2c),  // BXT A-Step
    (0x0ab4, Board::BxtI2c),  // BXT A-Step
    (0x0ab6, Board::BxtI2c),  // BXT A-Step
    (0x0ab8, Board::BxtI2c),  // BXT A-Step
    (0x0aba, Board::BxtI2c),  // BXT A-Step
    (0x0abc, Board::BxtUart), // BXT A-Step
    (0x0abe, Board::BxtUart), // BXT A-Step
    (0x0ac0, Board::BxtUart), // BXT A-Step
    (0x0ac2, Board::BxtSpi),  // BXT A-Step
    (0x0ac4, Board::BxtSpi),  // BXT A-Step
    (0x0ac6, Board::BxtSpi),  // BXT A-Step
    (0x0aee, Board::BxtUart), // BXT A-Step
    (0x1aac, Board::BxtI2c),  // BXT B-Step
    (0x1aae, Board::BxtI2c),  // BXT B-Step
    (0x1ab0, Board::BxtI2c),  // BXT B-Step
    (0x1ab2, Board::BxtI2c),  // BXT B-Step
    (0x1ab4, Board::BxtI2c),  // BXT B-Step
    (0x1ab6, Board::BxtI2c),  // BXT B-Step
    (0x1ab8, Board::BxtI2c),  // BXT B-Step
    (0x1aba, Board::BxtI2c),  // BXT B-Step
    (0x1abc, Board::BxtUart), // BXT B-Step
    (0x1abe, Board::BxtUart), // BXT B-Step
    (0x1ac0, Board::BxtUart), // BXT B-Step
    (0x1ac2, Board::BxtSpi),  // BXT B-Step
    (0x1ac4, Board::BxtSpi),  // BXT B-Step
    (0x1ac6, Board::BxtSpi),  // BXT B-Step
    (0x1aee, Board::BxtUart), // BXT B-Step
    (0x1bad, Board::BxtUart), // EBG
    (0x1bae, Board::BxtUart), // EBG
    (0x31ac, Board::GlkI2c),  // GLK
    (0x31ae, Board::GlkI2c),  // GLK
    (0x31b0, Board::GlkI2c),  // GLK
    (0x31b2, Board::GlkI2c),  // GLK
    (0x31b4, Board::GlkI2c),  // GLK
    (0x31b6, Board::GlkI2c),  // GLK
    (0x31b8, Board::GlkI2c),  // GLK
    (0x31ba, Board::GlkI2c),  // GLK
    (0x31bc, Board::BxtUart), // GLK
    (0x31be, Board::BxtUart), // GLK
    (0x31c0, Board::BxtUart), // GLK
    (0x31c2, Board::BxtSpi),  // GLK
    (0x31c4, Board::BxtSpi),  // GLK
    (0x31c6, Board::BxtSpi),  // GLK
    (0x31ee, Board::BxtUart), // GLK
    (0x34a8, Board::SptUart), // ICL-LP
    (0x34a9, Board::SptUart), // ICL-LP
    (0x34aa, Board::CnlSpi),  // ICL-LP
    (0x34ab, Board::CnlSpi),  // ICL-LP
    (0x34c5, Board::BxtI2c),  // ICL-LP
    (0x34c6, Board::BxtI2c),  // ICL-LP
    (0x34c7, Board::SptUart), // ICL-LP
    (0x34e8, Board::BxtI2c),  // ICL-LP
    (0x34e9, Board::BxtI2c),  // ICL-LP
    (0x34ea, Board::BxtI2c),  // ICL-LP
    (0x34eb, Board::BxtI2c),  // ICL-LP
    (0x34fb, Board::CnlSpi),  // ICL-LP
    (0x38a8, Board::SptUart), // ICL-N
    (0x43a7, Board::BxtUart), // TGL-H
    (0x43a8, Board::BxtUart), // TGL-H
    (0x43a9, Board::BxtUart), // TGL-H
    (0x43aa, Board::TglSpi),  // TGL-H
    (0x43ab, Board::TglSpi),  // TGL-H
    (0x43ad, Board::BxtI2c),  // TGL-H
    (0x43ae, Board::BxtI2c),  // TGL-H
    (0x43d8, Board::BxtI2c),  // TGL-H
    (0x43da, Board::BxtUart), // TGL-H
    (0x43e8, Board::BxtI2c),  // TGL-H
    (0x43e9, Board::BxtI2c),  // TGL-H
    (0x43ea, Board::BxtI2c),  // TGL-H
    (0x43eb, Board::BxtI2c),  // TGL-H
    (0x43fb, Board::TglSpi),  // TGL-H
    (0x43fd, Board::TglSpi),  // TGL-H
    (0x4b28, Board::BxtUart), // EHL
    (0x4b29, Board::BxtUart), // EHL
    (0x4b2a, Board::BxtSpi),  // EHL
    (0x4b2b, Board::BxtSpi),  // EHL
    (0x4b37, Board::BxtSpi),  // EHL
    (0x4b44, Board::EhlI2c),  // EHL
    (0x4b45, Board::EhlI2c),  // EHL
    (0x4b4b, Board::EhlI2c),  // EHL
    (0x4b4c, Board::EhlI2c),  // EHL
    (0x4b4d, Board::BxtUart), // EHL
    (0x4b78, Board::EhlI2c),  // EHL
    (0x4b79, Board::EhlI2c),  // EHL
    (0x4b7a, Board::EhlI2c),  // EHL
    (0x4b7b, Board::EhlI2c),  // EHL
    (0x4d25, Board::BxtUart), // WCL
    (0x4d26, Board::BxtUart), // WCL
    (0x4d27, Board::TglSpi),  // WCL
    (0x4d30, Board::TglSpi),  // WCL
    (0x4d46, Board::TglSpi),  // WCL
    (0x4d50, Board::EhlI2c),  // WCL
    (0x4d51, Board::EhlI2c),  // WCL
    (0x4d52, Board::BxtUart), // WCL
    (0x4d78, Board::EhlI2c),  // WCL
    (0x4d79, Board::EhlI2c),  // WCL
    (0x4d7a, Board::EhlI2c),  // WCL
    (0x4d7b, Board::EhlI2c),  // WCL
    (0x4da8, Board::SptUart), // JSL
    (0x4da9, Board::SptUart), // JSL
    (0x4daa, Board::CnlSpi),  // JSL
    (0x4dab, Board::CnlSpi),  // JSL
    (0x4dc5, Board::BxtI2c),  // JSL
    (0x4dc6, Board::BxtI2c),  // JSL
    (0x4dc7, Board::SptUart), // JSL
    (0x4de8, Board::BxtI2c),  // JSL
    (0x4de9, Board::BxtI2c),  // JSL
    (0x4dea, Board::BxtI2c),  // JSL
    (0x4deb, Board::BxtI2c),  // JSL
    (0x4dfb, Board::CnlSpi),  // JSL
    (0x51a8, Board::BxtUart), // ADL-P
    (0x51a9, Board::BxtUart), // ADL-P
    (0x51aa, Board::TglSpi),  // ADL-P
    (0x51ab, Board::TglSpi),  // ADL-P
    (0x51c5, Board::BxtI2c),  // ADL-P
    (0x51c6, Board::BxtI2c),  // ADL-P
    (0x51c7, Board::BxtUart), // ADL-P
    (0x51d8, Board::BxtI2c),  // ADL-P
    (0x51d9, Board::BxtI2c),  // ADL-P
    (0x51e8, Board::BxtI2c),  // ADL-P
    (0x51e9, Board::BxtI2c),  // ADL-P
    (0x51ea, Board::BxtI2c),  // ADL-P
    (0x51eb, Board::BxtI2c),  // ADL-P
    (0x51fb, Board::TglSpi),  // ADL-P
    (0x54a8, Board::BxtUart), // ADL-M
    (0x54a9, Board::BxtUart), // ADL-M
    (0x54aa, Board::TglSpi),  // ADL-M
    (0x54ab, Board::TglSpi),  // ADL-M
    (0x54c5, Board::BxtI2c),  // ADL-M
    (0x54c6, Board::BxtI2c),  // ADL-M
    (0x54c7, Board::BxtUart), // ADL-M
    (0x54e8, Board::BxtI2c),  // ADL-M
    (0x54e9, Board::BxtI2c),  // ADL-M
    (0x54ea, Board::BxtI2c),  // ADL-M
    (0x54eb, Board::BxtI2c),  // ADL-M
    (0x54fb, Board::TglSpi),  // ADL-M
    (0x5aac, Board::AplI2c),  // APL
    (0x5aae, Board::AplI2c),  // APL
    (0x5ab0, Board::AplI2c),  // APL
    (0x5ab2, Board::AplI2c),  // APL
    (0x5ab4, Board::AplI2c),  // APL
    (0x5ab6, Board::AplI2c),  // APL
    (0x5ab8, Board::AplI2c),  // APL
    (0x5aba, Board::AplI2c),  // APL
    (0x5abc, Board::BxtUart), // APL
    (0x5abe, Board::BxtUart), // APL
    (0x5ac0, Board::BxtUart), // APL
    (0x5ac2, Board::BxtSpi),  // APL
    (0x5ac4, Board::BxtSpi),  // APL
    (0x5ac6, Board::BxtSpi),  // APL
    (0x5aee, Board::BxtUart), // APL
    (0x6e28, Board::BxtUart), // NVL-S
    (0x6e29, Board::BxtUart), // NVL-S
    (0x6e2a, Board::TglSpi),  // NVL-S
    (0x6e2b, Board::TglSpi),  // NVL-S
    (0x6e4c, Board::EhlI2c),  // NVL-S
    (0x6e4d, Board::EhlI2c),  // NVL-S
    (0x6e4e, Board::EhlI2c),  // NVL-S
    (0x6e4f, Board::EhlI2c),  // NVL-S
    (0x6e5c, Board::BxtUart), // NVL-S
    (0x6e5e, Board::TglSpi),  // NVL-S
    (0x6e7a, Board::EhlI2c),  // NVL-S
    (0x6e7b, Board::EhlI2c),  // NVL-S
    (0x7725, Board::BxtUart), // ARL-H
    (0x7726, Board::BxtUart), // ARL-H
    (0x7727, Board::TglSpi),  // ARL-H
    (0x7730, Board::TglSpi),  // ARL-H
    (0x7746, Board::TglSpi),  // ARL-H
    (0x7750, Board::BxtI2c),  // ARL-H
    (0x7751, Board::BxtI2c),  // ARL-H
    (0x7752, Board::BxtUart), // ARL-H
    (0x7778, Board::BxtI2c),  // ARL-H
    (0x7779, Board::BxtI2c),  // ARL-H
    (0x777a, Board::BxtI2c),  // ARL-H
    (0x777b, Board::BxtI2c),  // ARL-H
    (0x7a28, Board::BxtUart), // RPL-S
    (0x7a29, Board::BxtUart), // RPL-S
    (0x7a2a, Board::TglSpi),  // RPL-S
    (0x7a2b, Board::TglSpi),  // RPL-S
    (0x7a4c, Board::BxtI2c),  // RPL-S
    (0x7a4d, Board::BxtI2c),  // RPL-S
    (0x7a4e, Board::BxtI2c),  // RPL-S
    (0x7a4f, Board::BxtI2c),  // RPL-S
    (0x7a5c, Board::BxtUart), // RPL-S
    (0x7a79, Board::TglSpi),  // RPL-S
    (0x7a7b, Board::TglSpi),  // RPL-S
    (0x7a7c, Board::BxtI2c),  // RPL-S
    (0x7a7d, Board::BxtI2c),  // RPL-S
    (0x7a7e, Board::BxtUart), // RPL-S
    (0x7aa8, Board::BxtUart), // ADL-S
    (0x7aa9, Board::BxtUart), // ADL-S
    (0x7aaa, Board::TglSpi),  // ADL-S
    (0x7aab, Board::TglSpi),  // ADL-S
    (0x7acc, Board::BxtI2c),  // ADL-S
    (0x7acd, Board::BxtI2c),  // ADL-S
    (0x7ace, Board::BxtI2c),  // ADL-S
    (0x7acf, Board::BxtI2c),  // ADL-S
    (0x7adc, Board::BxtUart), // ADL-S
    (0x7af9, Board::TglSpi),  // ADL-S
    (0x7afb, Board::TglSpi),  // ADL-S
    (0x7afc, Board::BxtI2c),  // ADL-S
    (0x7afd, Board::BxtI2c),  // ADL-S
    (0x7afe, Board::BxtUart), // ADL-S
    (0x7e25, Board::BxtUart), // MTL-P
    (0x7e26, Board::BxtUart), // MTL-P
    (0x7e27, Board::TglSpi),  // MTL-P
    (0x7e30, Board::TglSpi),  // MTL-P
    (0x7e46, Board::TglSpi),  // MTL-P
    (0x7e50, Board::BxtI2c),  // MTL-P
    (0x7e51, Board::BxtI2c),  // MTL-P
    (0x7e52, Board::BxtUart), // MTL-P
    (0x7e78, Board::BxtI2c),  // MTL-P
    (0x7e79, Board::BxtI2c),  // MTL-P
    (0x7e7a, Board::BxtI2c),  // MTL-P
    (0x7e7b, Board::BxtI2c),  // MTL-P
    (0x7f28, Board::BxtUart), // MTP-S
    (0x7f29, Board::BxtUart), // MTP-S
    (0x7f2a, Board::TglSpi),  // MTP-S
    (0x7f2b, Board::TglSpi),  // MTP-S
    (0x7f4c, Board::BxtI2c),  // MTP-S
    (0x7f4d, Board::BxtI2c),  // MTP-S
    (0x7f4e, Board::BxtI2c),  // MTP-S
    (0x7f4f, Board::BxtI2c),  // MTP-S
    (0x7f5c, Board::BxtUart), // MTP-S
    (0x7f5d, Board::BxtUart), // MTP-S
    (0x7f5e, Board::TglSpi),  // MTP-S
    (0x7f5f, Board::TglSpi),  // MTP-S
    (0x7f7a, Board::BxtI2c),  // MTP-S
    (0x7f7b, Board::BxtI2c),  // MTP-S
    (0x98a8, Board::BxtUart), // LKF
    (0x98a9, Board::BxtUart), // LKF
    (0x98aa, Board::BxtSpi),  // LKF
    (0x98c5, Board::BxtI2c),  // LKF
    (0x98c6, Board::BxtI2c),  // LKF
    (0x98c7, Board::BxtUart), // LKF
    (0x98e8, Board::BxtI2c),  // LKF
    (0x98e9, Board::BxtI2c),  // LKF
    (0x98ea, Board::BxtI2c),  // LKF
    (0x98eb, Board::BxtI2c),  // LKF
    (0x9d27, Board::SptUart), // SPT-LP
    (0x9d28, Board::SptUart), // SPT-LP
    (0x9d29, Board::SptSpi),  // SPT-LP
    (0x9d2a, Board::SptSpi),  // SPT-LP
    (0x9d60, Board::SptI2c),  // SPT-LP
    (0x9d61, Board::SptI2c),  // SPT-LP
    (0x9d62, Board::SptI2c),  // SPT-LP
    (0x9d63, Board::SptI2c),  // SPT-LP
    (0x9d64, Board::SptI2c),  // SPT-LP
    (0x9d65, Board::SptI2c),  // SPT-LP
    (0x9d66, Board::SptUart), // SPT-LP
    (0x9da8, Board::SptUart), // CNL-LP
    (0x9da9, Board::SptUart), // CNL-LP
    (0x9daa, Board::CnlSpi),  // CNL-LP
    (0x9dab, Board::CnlSpi),  // CNL-LP
    (0x9dc5, Board::CnlI2c),  // CNL-LP
    (0x9dc6, Board::CnlI2c),  // CNL-LP
    (0x9dc7, Board::SptUart), // CNL-LP
    (0x9de8, Board::CnlI2c),  // CNL-LP
    (0x9de9, Board::CnlI2c),  // CNL-LP
    (0x9dea, Board::CnlI2c),  // CNL-LP
    (0x9deb, Board::CnlI2c),  // CNL-LP
    (0x9dfb, Board::CnlSpi),  // CNL-LP
    (0xa0a8, Board::BxtUart), // TGL-LP
    (0xa0a9, Board::BxtUart), // TGL-LP
    (0xa0aa, Board::CnlSpi),  // TGL-LP
    (0xa0ab, Board::CnlSpi),  // TGL-LP
    (0xa0c5, Board::SptI2c),  // TGL-LP
    (0xa0c6, Board::SptI2c),  // TGL-LP
    (0xa0c7, Board::BxtUart), // TGL-LP
    (0xa0d8, Board::SptI2c),  // TGL-LP
    (0xa0d9, Board::SptI2c),  // TGL-LP
    (0xa0da, Board::BxtUart), // TGL-LP
    (0xa0db, Board::BxtUart), // TGL-LP
    (0xa0dc, Board::BxtUart), // TGL-LP
    (0xa0dd, Board::BxtUart), // TGL-LP
    (0xa0de, Board::CnlSpi),  // TGL-LP
    (0xa0df, Board::CnlSpi),  // TGL-LP
    (0xa0e8, Board::SptI2c),  // TGL-LP
    (0xa0e9, Board::SptI2c),  // TGL-LP
    (0xa0ea, Board::SptI2c),  // TGL-LP
    (0xa0eb, Board::SptI2c),  // TGL-LP
    (0xa0fb, Board::CnlSpi),  // TGL-LP
    (0xa0fd, Board::CnlSpi),  // TGL-LP
    (0xa0fe, Board::CnlSpi),  // TGL-LP
    (0xa127, Board::SptUart), // SPT-H
    (0xa128, Board::SptUart), // SPT-H
    (0xa129, Board::SptSpi),  // SPT-H
    (0xa12a, Board::SptSpi),  // SPT-H
    (0xa160, Board::SptI2c),  // SPT-H
    (0xa161, Board::SptI2c),  // SPT-H
    (0xa162, Board::SptI2c),  // SPT-H
    (0xa166, Board::SptUart), // SPT-H
    (0xa2a7, Board::SptUart), // KBL-H
    (0xa2a8, Board::SptUart), // KBL-H
    (0xa2a9, Board::SptSpi),  // KBL-H
    (0xa2aa, Board::SptSpi),  // KBL-H
    (0xa2e0, Board::SptI2c),  // KBL-H
    (0xa2e1, Board::SptI2c),  // KBL-H
    (0xa2e2, Board::SptI2c),  // KBL-H
    (0xa2e3, Board::SptI2c),  // KBL-H
    (0xa2e6, Board::SptUart), // KBL-H
    (0xa328, Board::SptUart), // CNL-H
    (0xa329, Board::SptUart), // CNL-H
    (0xa32a, Board::CnlSpi),  // CNL-H
    (0xa32b, Board::CnlSpi),  // CNL-H
    (0xa347, Board::SptUart), // CNL-H
    (0xa368, Board::CnlI2c),  // CNL-H
    (0xa369, Board::CnlI2c),  // CNL-H
    (0xa36a, Board::CnlI2c),  // CNL-H
    (0xa36b, Board::CnlI2c),  // CNL-H
    (0xa37b, Board::CnlSpi),  // CNL-H
    (0xa3a7, Board::SptUart), // CML-V
    (0xa3a8, Board::SptUart), // CML-V
    (0xa3a9, Board::SptSpi),  // CML-V
    (0xa3aa, Board::SptSpi),  // CML-V
    (0xa3e0, Board::SptI2c),  // CML-V
    (0xa3e1, Board::SptI2c),  // CML-V
    (0xa3e2, Board::SptI2c),  // CML-V
    (0xa3e3, Board::SptI2c),  // CML-V
    (0xa3e6, Board::SptUart), // CML-V
    (0xa825, Board::BxtUart), // LNL-M
    (0xa826, Board::BxtUart), // LNL-M
    (0xa827, Board::TglSpi),  // LNL-M
    (0xa830, Board::TglSpi),  // LNL-M
    (0xa846, Board::TglSpi),  // LNL-M
    (0xa850, Board::EhlI2c),  // LNL-M
    (0xa851, Board::EhlI2c),  // LNL-M
    (0xa852, Board::BxtUart), // LNL-M
    (0xa878, Board::EhlI2c),  // LNL-M
    (0xa879, Board::EhlI2c),  // LNL-M
    (0xa87a, Board::EhlI2c),  // LNL-M
    (0xa87b, Board::EhlI2c),  // LNL-M
    (0xd325, Board::BxtUart), // NVL-H
    (0xd326, Board::BxtUart), // NVL-H
    (0xd327, Board::TglSpi),  // NVL-H
    (0xd330, Board::TglSpi),  // NVL-H
    (0xd347, Board::TglSpi),  // NVL-H
    (0xd350, Board::EhlI2c),  // NVL-H
    (0xd351, Board::EhlI2c),  // NVL-H
    (0xd352, Board::BxtUart), // NVL-H
    (0xd378, Board::EhlI2c),  // NVL-H
    (0xd379, Board::EhlI2c),  // NVL-H
    (0xd37a, Board::EhlI2c),  // NVL-H
    (0xd37b, Board::EhlI2c),  // NVL-H
    (0xe325, Board::BxtUart), // PTL-H
    (0xe326, Board::BxtUart), // PTL-H
    (0xe327, Board::TglSpi),  // PTL-H
    (0xe330, Board::TglSpi),  // PTL-H
    (0xe346, Board::TglSpi),  // PTL-H
    (0xe350, Board::EhlI2c),  // PTL-H
    (0xe351, Board::EhlI2c),  // PTL-H
    (0xe352, Board::BxtUart), // PTL-H
    (0xe378, Board::EhlI2c),  // PTL-H
    (0xe379, Board::EhlI2c),  // PTL-H
    (0xe37a, Board::EhlI2c),  // PTL-H
    (0xe37b, Board::EhlI2c),  // PTL-H
    (0xe425, Board::BxtUart), // PTL-P
    (0xe426, Board::BxtUart), // PTL-P
    (0xe427, Board::TglSpi),  // PTL-P
    (0xe430, Board::TglSpi),  // PTL-P
    (0xe446, Board::TglSpi),  // PTL-P
    (0xe450, Board::EhlI2c),  // PTL-P
    (0xe451, Board::EhlI2c),  // PTL-P
    (0xe452, Board::BxtUart), // PTL-P
    (0xe478, Board::EhlI2c),  // PTL-P
    (0xe479, Board::EhlI2c),  // PTL-P
    (0xe47a, Board::EhlI2c),  // PTL-P
    (0xe47b, Board::EhlI2c),  // PTL-P
];

/// `quirk_ids[]` (`intel-lpss-pci.c`): (device, subsystem) → quirks.
pub const PCI_QUIRKS: &[(u16, PciId, Quirks)] = &[
    // Microsoft Surface Go (version 1) I2C4.
    (
        0x9d64,
        PciId::new(0x152d, 0x1182),
        Quirks::IGNORE_RESOURCE_CONFLICTS,
    ),
    // Microsoft Surface Go 2 I2C4.
    (
        0x9d64,
        PciId::new(0x152d, 0x1237),
        Quirks::IGNORE_RESOURCE_CONFLICTS,
    ),
    // Dell XPS 9530 (2023).
    (
        0x51fb,
        PciId::new(0x1028, 0x0beb),
        Quirks::CLOCK_DIVIDER_UNITY,
    ),
];

/// `intel_lpss_acpi_ids[]` (`intel-lpss-acpi.c`): ACPI `_HID` → row
/// contents. Broxton/Apollo Lake ACPI functions use `bxt_info`, which is
/// the SPI row, for their UARTs too, as Linux does.
pub const ACPI_IDS: &[(&str, Info)] = &[
    // SPT
    ("INT3440", spi(120_000_000, SspType::Spt)),
    ("INT3441", spi(120_000_000, SspType::Spt)),
    ("INT3442", i2c(120_000_000, 230, 0, 0)),
    ("INT3443", i2c(120_000_000, 230, 0, 0)),
    ("INT3444", i2c(120_000_000, 230, 0, 0)),
    ("INT3445", i2c(120_000_000, 230, 0, 0)),
    ("INT3446", i2c(120_000_000, 230, 0, 0)),
    ("INT3447", i2c(120_000_000, 230, 0, 0)),
    ("INT3448", uart(120_000_000)),
    ("INT3449", uart(120_000_000)),
    ("INT344A", uart(120_000_000)),
    // CNL
    ("INT34B0", spi(120_000_000, SspType::Cnl)),
    ("INT34B1", spi(120_000_000, SspType::Cnl)),
    ("INT34B2", i2c(216_000_000, 230, 0, 0)),
    ("INT34B3", i2c(216_000_000, 230, 0, 0)),
    ("INT34B4", i2c(216_000_000, 230, 0, 0)),
    ("INT34B5", i2c(216_000_000, 230, 0, 0)),
    ("INT34B6", i2c(216_000_000, 230, 0, 0)),
    ("INT34B7", i2c(216_000_000, 230, 0, 0)),
    ("INT34B8", uart(120_000_000)),
    ("INT34B9", uart(120_000_000)),
    ("INT34BA", uart(120_000_000)),
    ("INT34BC", spi(120_000_000, SspType::Cnl)),
    // BXT
    ("80860AAC", i2c(133_000_000, 42, 171, 208)),
    ("80860ABC", spi(100_000_000, SspType::Bxt)),
    ("80860AC2", spi(100_000_000, SspType::Bxt)),
    // APL
    ("80865AAC", i2c(133_000_000, 207, 171, 208)),
    ("80865ABC", spi(100_000_000, SspType::Bxt)),
    ("80865AC2", spi(100_000_000, SspType::Bxt)),
];

/// The row Linux binds the PCI function `key` with; `None` if
/// `intel-lpss-pci` does not bind it.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != INTEL {
        return None;
    }
    PCI_IDS
        .iter()
        .find(|(d, _)| *d == key.id.device)
        .map(|&(_, b)| b)
}

/// `pci_match_id(quirk_ids, pdev)`: the quirks for `key` (by device and
/// subsystem), resolved once at attach.
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    if key.id.vendor != INTEL {
        return Quirks::NONE;
    }
    PCI_QUIRKS
        .iter()
        .find(|(d, sub, _)| *d == key.id.device && *sub == key.subsystem)
        .map_or(Quirks::NONE, |&(_, _, q)| q)
}

/// The row for an ACPI `_HID` (`intel_lpss_acpi_ids[]`). Linux's one ACPI
/// quirk (`INT3446` on the Dell Latitude 5285/7275, matched by DMI) is the
/// caller's: it knows the machine.
#[must_use]
pub fn acpi_info(hid: &str) -> Option<Info> {
    ACPI_IDS.iter().find(|(h, _)| *h == hid).map(|&(_, i)| i)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows() {
        assert_eq!(PCI_IDS.len(), 393);
        let k = |d| PciKey::new(PciId::new(INTEL, d));
        assert_eq!(board_for(k(0x9d60)), Some(Board::SptI2c));
        assert_eq!(board_for(k(0x51e8)), Some(Board::BxtI2c));
        assert_eq!(board_for(k(0x51a8)), Some(Board::BxtUart));
        assert_eq!(board_for(k(0x51aa)), Some(Board::TglSpi));
        assert_eq!(board_for(k(0x1234)), None);
        assert_eq!(board_for(PciKey::new(PciId::new(0x1022, 0x9d60))), None);
        assert_eq!(Board::BxtUart.info().clk_con_id, Some("baudclk"));
        assert_eq!(Board::CnlI2c.info().clk_rate, 216_000_000);
        assert_eq!(Board::TglSpi.info().function(), Function::Spi);
        for (i, (a, _)) in PCI_IDS.iter().enumerate() {
            assert!(PCI_IDS[i + 1..].iter().all(|(b, _)| b != a), "{a:#x} twice");
        }
        let surface = k(0x9d64).with_subsystem(PciId::new(0x152d, 0x1237));
        assert_eq!(quirks_for(surface), Quirks::IGNORE_RESOURCE_CONFLICTS);
        assert_eq!(quirks_for(k(0x9d64)), Quirks::NONE);
        let xps = k(0x51fb).with_subsystem(PciId::new(0x1028, 0x0beb));
        assert_eq!(quirks_for(xps), Quirks::CLOCK_DIVIDER_UNITY);
        assert_eq!(acpi_info("INT34B8").unwrap().function(), Function::Uart);
        assert_eq!(acpi_info("80865AAC").unwrap(), Board::AplI2c.info());
        assert_eq!(acpi_info("PNP0501"), None);
    }
}
