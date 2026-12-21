//! Register encodings and part-specific error syndromes.
use arm_ras::{
    Ack, Config, Kryo, Order, Report, Unit,
    regs::{self as r, Status},
    wire::decode,
};
use proptest::prelude::*;
#[test]
fn instructions() {
    // clang --target=aarch64-linux-gnu -march=armv8.2-a+ras
    // Assemble "mrs x0, <name>" using architectural names.
    let regs = [
        r::ERRIDR_EL1,
        r::ERRSELR_EL1,
        r::ERXCTLR_EL1,
        r::ERXSTATUS_EL1,
        r::ERXADDR_EL1,
        r::ERXMISC0_EL1,
        r::ERXMISC1_EL1,
    ];
    assert_eq!(
        regs.map(|reg| 0xd520_0000 | (u32::from(reg.encoding()) << 5)),
        [
            0xd538_5300,
            0xd538_5320,
            0xd538_5420,
            0xd538_5440,
            0xd538_5460,
            0xd538_5500,
            0xd538_5520
        ]
    );
}
#[test]
fn parts() {
    for p in [0x803, 0x805, 0xd05, 0x804, 0xd0d, 0xd41, 0xd44] {
        let cpu = if matches!(p, 0x803 | 0x805 | 0xd05) {
            Kryo::Silver
        } else {
            Kryo::Gold
        };
        assert_eq!(
            Config::kryo(0x511f_0001 | p << 4, true).unwrap(),
            Config::Kryo { cpu, shared: true }
        );
    }
    for (order, parts) in [
        (Order::CoreDsu, &[0xd05, 0xd0b, 0xd41, 0xd44][..]),
        (Order::DsuL1L2, &[0xd46]),
        (Order::DsuCore, &[0xd4d, 0xd4e, 0xd80, 0xd81, 0xd82]),
    ] {
        for &p in parts {
            assert_eq!(
                Config::exynos(0x412f_0002 | p << 4).unwrap(),
                Config::Exynos(order)
            );
        }
    }
    assert!(Config::exynos(0).is_err());
    assert!(Config::kryo(u32::MAX, false).is_err());
}
proptest! {
    #[test]
    fn private(raw: u64, extra: u64, silver: bool) {
        let cpu = if silver { Kryo::Silver } else { Kryo::Gold };
        let cfg = Config::Kryo { cpu, shared: false };
        let d = decode(cfg, 0, Status(raw), extra);
        let way = if silver { extra >> 30 & 3 } else { extra >> 28 & 15 };
        let expected = if silver {
            match extra & 0xe {
                0 => Unit::L1,
                2 => Unit::L2,
                _ => Unit::Unknown,
            }
        } else {
            match extra & 15 {
                1 => Unit::Instruction,
                2 => Unit::Tlb,
                4 => Unit::Data,
                8 => Unit::L2,
                _ => Unit::Unknown,
            }
        };
        prop_assert_eq!(d.ack, Ack::Status);
        prop_assert_eq!(d.way, Some(way as u8));
        prop_assert_eq!(d.unit, expected);
        prop_assert_eq!(decode(cfg, 1, Status(raw), extra).ack, Ack::Retain);
    }

    #[test]
    fn external(raw: u64, index: u16) {
        let status = Status(raw);
        let decoded = decode(Config::Exynos(Order::DsuL1L2), index, status, 0);
        let report = Report { index, address: None, misc: None, misc1: None, status, decoded };
        let unit = match index {
            0 => Unit::Dsu,
            1 => Unit::L1,
            2 => Unit::L2,
            _ => Unit::Unknown,
        };
        prop_assert_eq!(report.clear(), (raw & 255 != 0).then_some((raw >> 16 | 0x330) << 16));
        prop_assert_eq!(decoded.unit, unit);
        prop_assert_eq!(status.get(Status::CE), raw >> 24 & 3);
        prop_assert_eq!(status.is_set(Status::VALID), raw & 0x4000_0000 != 0);
        prop_assert_eq!(status.is_set(Status::UE), raw & 0x2000_0000 != 0);
    }
}
