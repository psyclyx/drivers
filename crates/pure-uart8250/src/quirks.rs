//! What Linux knows about each chip: `uart_config[]` (`8250_port.c`) as
//! data, the `UART_CAP_*` and `UART_BUG_*` bits (`8250.h`) and the
//! `UPF_*` port flags (`serial_core.h`) the driver acts on.
//!
//! Bit numbers are identical to Linux's so a logged value reads against
//! either tree. [`PortType`] carries Linux's `PORT_*` number
//! (`include/uapi/linux/serial_core.h`); [`PortType::config`] is the
//! `uart_config[]` row.

use pure_hw::flags;

flags! {
    /// `UART_CAP_*` (`up->capabilities`), bit-compatible with `8250.h`.
    pub struct Caps(u32) {
        /// `UART_CAP_FIFO`: the chip has a FIFO.
        FIFO = 8, "UART_CAP_FIFO";
        /// `UART_CAP_EFR`: the chip has an EFR (`LCR = 0xbf` bank).
        EFR = 9, "UART_CAP_EFR";
        /// `UART_CAP_SLEEP`: `IER` sleep bit.
        SLEEP = 10, "UART_CAP_SLEEP";
        /// `UART_CAP_AFE`: `MCR.AFE` hardware flow control.
        AFE = 11, "UART_CAP_AFE";
        /// `UART_CAP_UUE`: `IER` bit 6 must stay set (XScale).
        UUE = 12, "UART_CAP_UUE";
        /// `UART_CAP_RTOIE`: `IER` bit 4 must be set (XScale, Tegra).
        RTOIE = 13, "UART_CAP_RTOIE";
        /// `UART_CAP_HFIFO`: a "hidden" FIFO; `LSR` says when it is full.
        HFIFO = 14, "UART_CAP_HFIFO";
        /// `UART_CAP_RPM`: runtime PM while idle (the caller's).
        RPM = 15, "UART_CAP_RPM";
        /// `UART_CAP_IRDA`.
        IRDA = 16, "UART_CAP_IRDA";
        /// `UART_CAP_MINI`: the BCM283x mini UART (`THRE` is "not full").
        MINI = 17, "UART_CAP_MINI";
        /// `UART_CAP_NOTEMT`: no `TEMT` interrupt.
        NOTEMT = 18, "UART_CAP_NOTEMT";
        /// `UART_NATSEMI` (`include/uapi/linux/serial.h`, `0x08`): a National
        /// Semiconductor SuperIO with the `LCR = 0xe0` register bank.
        NATSEMI = 3, "UART_NATSEMI";
    }
}

flags! {
    /// `UART_BUG_*` (`up->bugs`), bit-compatible with `8250.h`.
    pub struct Bugs(u32) {
        /// `UART_BUG_QUOT`: Oxford 952 rev B miscalculates with `DLL == 0`.
        QUOT = 0, "UART_BUG_QUOT";
        /// `UART_BUG_TXEN`: `IIR` does not report `THRI` when enabled with
        /// an empty transmitter; the caller must kick transmission itself.
        TXEN = 1, "UART_BUG_TXEN";
        /// `UART_BUG_NOMSR`: `MSR` is not trustworthy (Au1x00).
        NOMSR = 2, "UART_BUG_NOMSR";
        /// `UART_BUG_THRE`: `THRE` is not re-asserted when re-enabled; the
        /// caller needs a timer (`serial8250_backup_timeout`).
        THRE = 3, "UART_BUG_THRE";
        /// `UART_BUG_TXRACE`: back-to-back `TX` writes need a read between
        /// them (Aspeed VUART).
        TXRACE = 5, "UART_BUG_TXRACE";
    }
}

flags! {
    /// The `UPF_*` port flags (`include/linux/serial_core.h`) this driver
    /// reads, plus `UPQ_NO_TXEN_TEST` folded in at bit 40 (Linux keeps it
    /// in `port->quirks`). Bit numbers are Linux's.
    pub struct PortFlags(u64) {
        /// `UPF_SKIP_TEST`: skip the loopback test in `autoconfig` (the
        /// PC's COM1-4; Rockwell modems fail it).
        SKIP_TEST = 6, "UPF_SKIP_TEST";
        /// `UPF_BUGGY_UART`: skip the `IER` existence test and the `LSR`
        /// safety check.
        BUGGY_UART = 14, "UPF_BUGGY_UART";
        /// `UPF_MAGIC_MULTIPLIER`: SMSC divisors `0x8001`/`0x8002`.
        MAGIC_MULTIPLIER = 16, "UPF_MAGIC_MULTIPLIER";
        /// `UPF_NO_THRE_TEST`: skip `serial8250_THRE_test()`.
        NO_THRE_TEST = 19, "UPF_NO_THRE_TEST";
        /// `UPF_EXAR_EFR`: the EFR lives at `UART_XR_EFR` (9).
        EXAR_EFR = 25, "UPF_EXAR_EFR";
        /// `UPF_BUG_THRE`: assume `UART_BUG_THRE`.
        BUG_THRE = 26, "UPF_BUG_THRE";
        /// `UPF_FIXED_TYPE`: the type is given, do not probe.
        FIXED_TYPE = 27, "UPF_FIXED_TYPE";
        /// `UPF_BOOT_AUTOCONF`: probe at boot.
        BOOT_AUTOCONF = 28, "UPF_BOOT_AUTOCONF";
        /// `UPF_FULL_PROBE`: run the 16550A variant tests
        /// (`CONFIG_SERIAL_8250_16550A_VARIANTS`).
        FULL_PROBE = 32, "UPF_FULL_PROBE";
        /// `UPQ_NO_TXEN_TEST` (`port->quirks` bit 0): skip the TXEN test
        /// (Intel 8257x Serial-over-LAN).
        NO_TXEN_TEST = 40, "UPQ_NO_TXEN_TEST";
    }
}

/// One `uart_config[]` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortConfig {
    /// `.name`.
    pub name: &'static str,
    /// `.fifo_size` (`port->fifosize`).
    pub fifo_size: u16,
    /// `.tx_loadsz`: bytes to write per `THRE`.
    pub tx_loadsz: u16,
    /// `.fcr`: the FIFO control value for normal operation.
    pub fcr: u8,
    /// `.rxtrig_bytes`: receive trigger levels for `FCR.R_TRIG` 0..3
    /// (zeros where Linux leaves them unset).
    pub rxtrig_bytes: [u8; 4],
    /// `.flags`: `UART_CAP_*`.
    pub caps: Caps,
}

impl PortConfig {
    const fn plain(name: &'static str) -> Self {
        Self {
            name,
            fifo_size: 1,
            tx_loadsz: 1,
            fcr: 0,
            rxtrig_bytes: [0; 4],
            caps: Caps::NONE,
        }
    }
    const fn fifo(
        name: &'static str,
        fifo_size: u16,
        tx_loadsz: u16,
        fcr: u8,
        rxtrig_bytes: [u8; 4],
        caps: Caps,
    ) -> Self {
        Self {
            name,
            fifo_size,
            tx_loadsz,
            fcr,
            rxtrig_bytes,
            caps,
        }
    }

    /// `fcr_get_rxtrig_bytes()`: the trigger level in bytes the row's
    /// `FCR` selects, or 0 when the table has no levels.
    #[must_use]
    pub const fn rxtrig_bytes_for(&self, fcr: u8) -> u8 {
        self.rxtrig_bytes[crate::regs::Fcr::r_trig_bits(fcr) as usize]
    }

    /// `bytes_to_fcr_rxtrig()`: the `FCR` trigger bits for `bytes`, or
    /// `None` if the row has no such level.
    #[must_use]
    pub const fn fcr_rxtrig_for(&self, bytes: u8) -> Option<u8> {
        let mut i = 0;
        while i < 4 {
            if self.rxtrig_bytes[i] == bytes && bytes != 0 {
                return Some((i as u8) << crate::regs::Fcr::R_TRIG_SHIFT);
            }
            i += 1;
        }
        None
    }
}

const ENABLE: u8 = 0x01;
const R_TRIG_00: u8 = 0x00;
const R_TRIG_01: u8 = 0x40;
const R_TRIG_10: u8 = 0x80;
const R_TRIG_11: u8 = 0xc0;
const T_TRIG_00: u8 = 0x00;
const T_TRIG_01: u8 = 0x10;
const T_TRIG_10: u8 = 0x20;
const T_TRIG_11: u8 = 0x30;
const FCR7_64BYTE: u8 = 0x20;
const DMA_SELECT: u8 = 0x08;
const CLEAR_RCVR: u8 = 0x02;
const CLEAR_XMIT: u8 = 0x04;

/// The port types `uart_config[]` describes, with their Linux `PORT_*`
/// numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum PortType {
    Unknown = 0,
    Port8250 = 1,
    Port16450 = 2,
    Port16550 = 3,
    Port16550A = 4,
    Cirrus = 5,
    Port16650 = 6,
    Port16650V2 = 7,
    Port16750 = 8,
    Startech = 9,
    Port16C950 = 10,
    Port16654 = 11,
    Port16850 = 12,
    Rsa = 13,
    PortNs16550A = 14,
    PortXscale = 15,
    Rm9000 = 16,
    Octeon = 17,
    Ar7 = 18,
    PortU616550A = 19,
    Tegra = 20,
    Xr17d15x = 21,
    Lpc3220 = 22,
    Cir = 23,
    Xr17v35x = 24,
    BrcmTrumanage = 25,
    Altr16550F32 = 26,
    Altr16550F64 = 27,
    Altr16550F128 = 28,
    Rt2880 = 29,
    Port16550aFsl64 = 30,
    Npcm = 40,
    AspeedVuart = 42,
    Muex50 = 65,
    Bcm7271 = 76,
    Da830 = 95,
    Mchp16550A = 100,
    MtkBtif = 117,
    Sunix = 121,
    Airoha = 124,
    AirohaHs = 125,
}

impl PortType {
    /// Every type, in `uart_config[]` order.
    pub const ALL: &'static [PortType] = &[
        PortType::Unknown,
        PortType::Port8250,
        PortType::Port16450,
        PortType::Port16550,
        PortType::Port16550A,
        PortType::Cirrus,
        PortType::Port16650,
        PortType::Port16650V2,
        PortType::Port16750,
        PortType::Startech,
        PortType::Port16C950,
        PortType::Port16654,
        PortType::Port16850,
        PortType::Rsa,
        PortType::PortNs16550A,
        PortType::PortXscale,
        PortType::Rm9000,
        PortType::Octeon,
        PortType::Ar7,
        PortType::PortU616550A,
        PortType::Tegra,
        PortType::Xr17d15x,
        PortType::Lpc3220,
        PortType::Cir,
        PortType::Xr17v35x,
        PortType::BrcmTrumanage,
        PortType::Altr16550F32,
        PortType::Altr16550F64,
        PortType::Altr16550F128,
        PortType::Rt2880,
        PortType::Port16550aFsl64,
        PortType::Npcm,
        PortType::AspeedVuart,
        PortType::Muex50,
        PortType::Bcm7271,
        PortType::Da830,
        PortType::Mchp16550A,
        PortType::MtkBtif,
        PortType::Sunix,
        PortType::Airoha,
        PortType::AirohaHs,
    ];

    /// The `PORT_*` number.
    #[inline]
    #[must_use]
    pub const fn linux_number(self) -> u8 {
        self as u8
    }

    /// From a `PORT_*` number.
    #[must_use]
    pub const fn from_linux(n: u8) -> Option<Self> {
        let mut i = 0;
        while i < Self::ALL.len() {
            if Self::ALL[i] as u8 == n {
                return Some(Self::ALL[i]);
            }
            i += 1;
        }
        None
    }

    /// `uart_config[type].name`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        self.config().name
    }

    /// The `uart_config[]` row.
    #[must_use]
    pub const fn config(self) -> PortConfig {
        use PortType as P;
        let f = Caps::FIFO;
        match self {
            P::Unknown => PortConfig::plain("unknown"),
            P::Port8250 => PortConfig::plain("8250"),
            P::Port16450 => PortConfig::plain("16450"),
            P::Port16550 => PortConfig::plain("16550"),
            P::Port16550A => {
                PortConfig::fifo("16550A", 16, 16, ENABLE | R_TRIG_10, [1, 4, 8, 14], f)
            }
            P::Cirrus => PortConfig::plain("Cirrus"),
            P::Port16650 => PortConfig {
                caps: f.with(Caps::EFR).with(Caps::SLEEP),
                ..PortConfig::plain("ST16650")
            },
            P::Port16650V2 => PortConfig::fifo(
                "ST16650V2",
                32,
                16,
                ENABLE | R_TRIG_01 | T_TRIG_00,
                [8, 16, 24, 28],
                f.with(Caps::EFR).with(Caps::SLEEP),
            ),
            P::Port16750 => PortConfig::fifo(
                "TI16750",
                64,
                64,
                ENABLE | R_TRIG_10 | FCR7_64BYTE,
                [1, 16, 32, 56],
                f.with(Caps::SLEEP).with(Caps::AFE),
            ),
            P::Startech => PortConfig::plain("Startech"),
            P::Port16C950 => PortConfig::fifo(
                "16C950/954",
                128,
                128,
                ENABLE | R_TRIG_01,
                [16, 32, 112, 120],
                f.with(Caps::SLEEP),
            ),
            P::Port16654 => PortConfig::fifo(
                "ST16654",
                64,
                32,
                ENABLE | R_TRIG_01 | T_TRIG_10,
                [8, 16, 56, 60],
                f.with(Caps::EFR).with(Caps::SLEEP),
            ),
            P::Port16850 => PortConfig::fifo(
                "XR16850",
                128,
                128,
                ENABLE | R_TRIG_10,
                [0; 4],
                f.with(Caps::EFR).with(Caps::SLEEP),
            ),
            P::Rsa => PortConfig::fifo("RSA", 2048, 2048, ENABLE | R_TRIG_11, [0; 4], f),
            P::PortNs16550A => PortConfig::fifo(
                "NS16550A",
                16,
                16,
                ENABLE | R_TRIG_10,
                [0; 4],
                f.with(Caps::NATSEMI),
            ),
            P::PortXscale => PortConfig::fifo(
                "XScale",
                32,
                32,
                ENABLE | R_TRIG_10,
                [0; 4],
                f.with(Caps::UUE).with(Caps::RTOIE),
            ),
            P::Rm9000 => PortConfig::plain("RM9000"),
            P::Octeon => PortConfig::fifo("OCTEON", 64, 64, ENABLE | R_TRIG_10, [0; 4], f),
            P::Ar7 => PortConfig::plain("AR7"),
            P::PortU616550A => PortConfig::fifo(
                "U6_16550A",
                64,
                64,
                ENABLE | R_TRIG_10,
                [0; 4],
                f.with(Caps::AFE),
            ),
            P::Tegra => PortConfig::fifo(
                "Tegra",
                32,
                8,
                ENABLE | R_TRIG_01 | T_TRIG_01,
                [1, 4, 8, 14],
                f.with(Caps::RTOIE),
            ),
            P::Xr17d15x => PortConfig::fifo(
                "XR17D15X",
                64,
                64,
                ENABLE | R_TRIG_10,
                [0; 4],
                f.with(Caps::AFE).with(Caps::EFR).with(Caps::SLEEP),
            ),
            P::Lpc3220 => PortConfig::fifo(
                "LPC3220",
                64,
                32,
                DMA_SELECT | ENABLE | R_TRIG_00 | T_TRIG_00,
                [0; 4],
                f,
            ),
            P::Cir => PortConfig {
                fifo_size: 0,
                tx_loadsz: 0,
                ..PortConfig::plain("CIR port")
            },
            P::Xr17v35x => PortConfig::fifo(
                "XR17V35X",
                256,
                256,
                ENABLE | R_TRIG_11 | T_TRIG_11,
                [0; 4],
                f.with(Caps::AFE).with(Caps::EFR).with(Caps::SLEEP),
            ),
            P::BrcmTrumanage => PortConfig {
                fifo_size: 1,
                tx_loadsz: 1024,
                caps: Caps::HFIFO,
                ..PortConfig::plain("TruManage")
            },
            P::Altr16550F32 => PortConfig::fifo(
                "Altera 16550 FIFO32",
                32,
                32,
                ENABLE | R_TRIG_10,
                [1, 8, 16, 30],
                f.with(Caps::AFE),
            ),
            P::Altr16550F64 => PortConfig::fifo(
                "Altera 16550 FIFO64",
                64,
                64,
                ENABLE | R_TRIG_10,
                [1, 16, 32, 62],
                f.with(Caps::AFE),
            ),
            P::Altr16550F128 => PortConfig::fifo(
                "Altera 16550 FIFO128",
                128,
                128,
                ENABLE | R_TRIG_10,
                [1, 32, 64, 126],
                f.with(Caps::AFE),
            ),
            P::Rt2880 => PortConfig::fifo(
                "Palmchip BK-3103",
                16,
                16,
                ENABLE | R_TRIG_10,
                [1, 4, 8, 14],
                f,
            ),
            // tx_loadsz 63 for errata A-008006.
            P::Port16550aFsl64 => PortConfig::fifo(
                "16550A_FSL64",
                64,
                63,
                ENABLE | R_TRIG_10 | FCR7_64BYTE,
                [0; 4],
                f.with(Caps::NOTEMT),
            ),
            P::Npcm => PortConfig::fifo(
                "Nuvoton 16550",
                16,
                16,
                ENABLE | R_TRIG_10 | CLEAR_RCVR | CLEAR_XMIT,
                [1, 4, 8, 14],
                f,
            ),
            P::AspeedVuart => {
                PortConfig::fifo("ASPEED VUART", 16, 16, ENABLE | R_TRIG_00, [1, 4, 8, 14], f)
            }
            P::Muex50 => PortConfig::fifo(
                "Moxa MUEx50 UART",
                128,
                128,
                ENABLE | R_TRIG_10,
                [15, 31, 63, 111],
                f,
            ),
            P::Bcm7271 => PortConfig::fifo(
                "Broadcom BCM7271 UART",
                32,
                32,
                ENABLE | R_TRIG_01,
                [1, 8, 16, 30],
                f.with(Caps::AFE),
            ),
            P::Da830 => PortConfig::fifo(
                "TI DA8xx/66AK2x",
                16,
                16,
                DMA_SELECT | ENABLE | R_TRIG_10,
                [1, 4, 8, 14],
                f.with(Caps::AFE),
            ),
            P::Mchp16550A => PortConfig::fifo(
                "MCHP16550A",
                256,
                256,
                ENABLE | R_TRIG_01,
                [2, 66, 130, 194],
                f,
            ),
            P::MtkBtif => PortConfig::fifo(
                "MediaTek BTIF",
                16,
                16,
                ENABLE | CLEAR_RCVR | CLEAR_XMIT,
                [0; 4],
                f,
            ),
            P::Sunix => PortConfig::fifo(
                "Sunix",
                128,
                128,
                ENABLE | R_TRIG_10,
                [1, 32, 64, 112],
                f.with(Caps::SLEEP),
            ),
            P::Airoha => PortConfig::fifo(
                "Airoha UART",
                8,
                1,
                ENABLE | R_TRIG_01 | CLEAR_RCVR,
                [1, 4, 4, 4],
                f,
            ),
            P::AirohaHs => PortConfig::fifo(
                "Airoha HSUART",
                128,
                128,
                ENABLE | R_TRIG_01 | CLEAR_RCVR,
                [1, 4, 0, 0],
                f,
            ),
        }
    }

    /// Does the chip have a usable FIFO (`UART_CAP_FIFO`)?
    #[inline]
    #[must_use]
    pub const fn has_fifo(self) -> bool {
        self.config().caps.contains(Caps::FIFO)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_spot_checks() {
        let a = PortType::Port16550A.config();
        assert_eq!(a.fifo_size, 16);
        assert_eq!(a.tx_loadsz, 16);
        assert_eq!(a.fcr, 0x81);
        assert_eq!(a.rxtrig_bytes, [1, 4, 8, 14]);
        assert_eq!(a.caps, Caps::FIFO);
        assert_eq!(a.rxtrig_bytes_for(0x81), 8);
        assert_eq!(a.fcr_rxtrig_for(14), Some(0xc0));
        assert_eq!(a.fcr_rxtrig_for(5), None);
        let t = PortType::Port16750.config();
        assert_eq!(t.fcr, 0xa1);
        assert!(t.caps.contains(Caps::AFE | Caps::SLEEP | Caps::FIFO));
        assert_eq!(PortType::Port8250.config().fifo_size, 1);
        assert!(!PortType::Port16450.has_fifo());
        assert!(PortType::Port16550A.has_fifo());
        assert_eq!(PortType::Port16550A.name(), "16550A");
        assert_eq!(PortType::Port16C950.name(), "16C950/954");
        assert_eq!(PortType::Rsa.config().fifo_size, 2048);
        assert_eq!(PortType::Port16550aFsl64.config().tx_loadsz, 63);
        assert_eq!(PortType::BrcmTrumanage.config().tx_loadsz, 1024);
    }

    #[test]
    fn linux_numbers_roundtrip() {
        for &t in PortType::ALL {
            assert_eq!(PortType::from_linux(t.linux_number()), Some(t));
        }
        assert_eq!(PortType::from_linux(4), Some(PortType::Port16550A));
        assert_eq!(PortType::from_linux(31), None);
        assert_eq!(PortType::ALL.len(), 41);
    }

    #[test]
    fn flag_bits_match_linux() {
        assert_eq!(Caps::FIFO.0, 1 << 8);
        assert_eq!(Caps::AFE.0, 1 << 11);
        assert_eq!(Bugs::THRE.0, 1 << 3);
        assert_eq!(Bugs::TXRACE.0, 1 << 5);
        assert_eq!(PortFlags::SKIP_TEST.0, 1 << 6);
        assert_eq!(PortFlags::BOOT_AUTOCONF.0, 1 << 28);
        assert_eq!(PortFlags::FULL_PROBE.0, 1 << 32);
    }
}
