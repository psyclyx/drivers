//! Power sequences and PCIe PHY parameters, extracted from Linux.
//!
//! Generated from `drivers/net/wireless/realtek/rtw88/rtw8822b.c`, `rtw8822c.c`,
//! `rtw8821c.c`, `rtw8723d.c` and `rtw8814a_table.c` by a table extractor that
//! keeps the PCIe rows (`intf_mask & RTW_PWR_INTF_PCI_MSK`) of every
//! `card_enable_flow_*`/`card_disable_flow_*` sub-sequence in order, and every
//! `pcie_gen{1,2}_param_*` row up to its `0xffff` terminator. Values are
//! Linux's, unchanged; do not edit by hand.

#![allow(clippy::unreadable_literal)]

use crate::pcie::{IntfPhyPara, IpSel};
use crate::power::{PwrCmd, PwrOp};

/// `trans_carddis_to_cardemu_8822b[]`.
pub const TRANS_CARDDIS_TO_CARDEMU_8822B: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x98,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0300,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0301,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_act_8822b[]`.
pub const TRANS_CARDEMU_TO_ACT_8822B: &[PwrCmd] = &[
    PwrCmd::new(
        0x0012,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0012,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x1c,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x80,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0020,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x08,
        },
    ),
    PwrCmd::new(
        0x10a8,
        0x08,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x10a9,
        0x08,
        PwrOp::Write {
            mask: 0xff,
            value: 0xef,
        },
    ),
    PwrCmd::new(
        0x10aa,
        0x08,
        PwrOp::Write {
            mask: 0xff,
            value: 0x0c,
        },
    ),
    PwrCmd::new(
        0x0029,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0xf9,
        },
    ),
    PwrCmd::new(
        0x0024,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0074,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x00af,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
];

/// `card_enable_flow_8822b[]`.
pub const CARD_ENABLE_FLOW_8822B: &[&[PwrCmd]] =
    &[TRANS_CARDDIS_TO_CARDEMU_8822B, TRANS_CARDEMU_TO_ACT_8822B];

/// `trans_act_to_cardemu_8822b[]`.
pub const TRANS_ACT_TO_CARDEMU_8822B: &[PwrCmd] = &[
    PwrCmd::new(
        0x0093,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x00ef,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0049,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0020,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_carddis_8822b[]`.
pub const TRANS_CARDEMU_TO_CARDDIS_8822B: &[PwrCmd] = &[
    PwrCmd::new(
        0x0067,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0081,
        0xff,
        PwrOp::Write {
            mask: 0xc0,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0090,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
];

/// `card_disable_flow_8822b[]`.
pub const CARD_DISABLE_FLOW_8822B: &[&[PwrCmd]] =
    &[TRANS_ACT_TO_CARDEMU_8822B, TRANS_CARDEMU_TO_CARDDIS_8822B];

/// `trans_carddis_to_cardemu_8822c[]`.
pub const TRANS_CARDDIS_TO_CARDEMU_8822C: &[PwrCmd] = &[
    PwrCmd::new(
        0x002e,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x002d,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x007f,
        0xff,
        PwrOp::Write {
            mask: 0x80,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x98,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_act_8822c[]`.
pub const TRANS_CARDEMU_TO_ACT_8822C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x1c,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x002e,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x1018,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0074,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x0071,
        0xff,
        PwrOp::Write {
            mask: 0x10,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0062,
        0xff,
        PwrOp::Write {
            mask: 0xe0,
            value: 0xe0,
        },
    ),
    PwrCmd::new(
        0x0061,
        0xff,
        PwrOp::Write {
            mask: 0xe0,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xc0,
            value: 0x80,
        },
    ),
    PwrCmd::new(
        0x00ef,
        0xff,
        PwrOp::Write {
            mask: 0xc0,
            value: 0x80,
        },
    ),
    PwrCmd::new(
        0x1045,
        0xff,
        PwrOp::Write {
            mask: 0x10,
            value: 0x10,
        },
    ),
    PwrCmd::new(
        0x0010,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x1064,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
];

/// `card_enable_flow_8822c[]`.
pub const CARD_ENABLE_FLOW_8822C: &[&[PwrCmd]] =
    &[TRANS_CARDDIS_TO_CARDEMU_8822C, TRANS_CARDEMU_TO_ACT_8822C];

/// `trans_act_to_cardemu_8822c[]`.
pub const TRANS_ACT_TO_CARDEMU_8822C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0093,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x00ef,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x1045,
        0xff,
        PwrOp::Write {
            mask: 0x10,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0049,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_carddis_8822c[]`.
pub const TRANS_CARDEMU_TO_CARDDIS_8822C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0067,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0081,
        0xff,
        PwrOp::Write {
            mask: 0xc0,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0090,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0092,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x0093,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
];

/// `card_disable_flow_8822c[]`.
pub const CARD_DISABLE_FLOW_8822C: &[&[PwrCmd]] =
    &[TRANS_ACT_TO_CARDEMU_8822C, TRANS_CARDEMU_TO_CARDDIS_8822C];

/// `trans_carddis_to_cardemu_8821c[]`.
pub const TRANS_CARDDIS_TO_CARDEMU_8821C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x98,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0300,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0301,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_act_8821c[]`.
pub const TRANS_CARDEMU_TO_ACT_8821C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x1c,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x80,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0020,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x08,
        },
    ),
    PwrCmd::new(
        0x0074,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x0022,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0062,
        0xff,
        PwrOp::Write {
            mask: 0xe0,
            value: 0xe0,
        },
    ),
    PwrCmd::new(
        0x0061,
        0xff,
        PwrOp::Write {
            mask: 0xe0,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x007c,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
];

/// `card_enable_flow_8821c[]`.
pub const CARD_ENABLE_FLOW_8821C: &[&[PwrCmd]] =
    &[TRANS_CARDDIS_TO_CARDEMU_8821C, TRANS_CARDEMU_TO_ACT_8821C];

/// `trans_act_to_cardemu_8821c[]`.
pub const TRANS_ACT_TO_CARDEMU_8821C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0093,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0049,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0020,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_carddis_8821c[]`.
pub const TRANS_CARDEMU_TO_CARDDIS_8821C: &[PwrCmd] = &[
    PwrCmd::new(
        0x0067,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0081,
        0xff,
        PwrOp::Write {
            mask: 0xc0,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0090,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
];

/// `card_disable_flow_8821c[]`.
pub const CARD_DISABLE_FLOW_8821C: &[&[PwrCmd]] =
    &[TRANS_ACT_TO_CARDEMU_8821C, TRANS_CARDEMU_TO_CARDDIS_8821C];

/// `trans_carddis_to_cardemu_8723d[]`.
pub const TRANS_CARDDIS_TO_CARDEMU_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x88,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0301,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_act_8723d[]`.
pub const TRANS_CARDEMU_TO_ACT_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x1c,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0075,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x03,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x80,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0010,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x40,
        },
    ),
    PwrCmd::new(
        0x0049,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0063,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0062,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0058,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x005a,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0068,
        0x01,
        PwrOp::Write {
            mask: 0x08,
            value: 0x08,
        },
    ),
    PwrCmd::new(
        0x0069,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x40,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0077,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x07,
        },
    ),
    PwrCmd::new(
        0x0077,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x07,
        },
    ),
];

/// `card_enable_flow_8723d[]`.
pub const CARD_ENABLE_FLOW_8723D: &[&[PwrCmd]] =
    &[TRANS_CARDDIS_TO_CARDEMU_8723D, TRANS_CARDEMU_TO_ACT_8723D];

/// `trans_act_to_lps_8723d[]`.
pub const TRANS_ACT_TO_LPS_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0301,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0xff,
        },
    ),
    PwrCmd::new(
        0x0522,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0xff,
        },
    ),
    PwrCmd::new(
        0x05f8,
        0xff,
        PwrOp::Poll {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x05f9,
        0xff,
        PwrOp::Poll {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x05fa,
        0xff,
        PwrOp::Poll {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x05fb,
        0xff,
        PwrOp::Poll {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(0x0000, 0xff, PwrOp::DelayUs(2)),
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0100,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x03,
        },
    ),
    PwrCmd::new(
        0x0101,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0553,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
];

/// `trans_act_to_pre_carddis_8723d[]`.
pub const TRANS_ACT_TO_PRE_CARDDIS_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0003,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0080,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
];

/// `trans_act_to_cardemu_8723d[]`.
pub const TRANS_ACT_TO_CARDEMU_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0002,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0049,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0010,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_carddis_8723d[]`.
pub const TRANS_CARDEMU_TO_CARDDIS_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x18,
            value: 0x18,
        },
    ),
];

/// `trans_act_to_post_carddis_8723d[]`.
pub const TRANS_ACT_TO_POST_CARDDIS_8723D: &[PwrCmd] = &[
    PwrCmd::new(
        0x001d,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001d,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x001c,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x0e,
        },
    ),
];

/// `card_disable_flow_8723d[]`.
pub const CARD_DISABLE_FLOW_8723D: &[&[PwrCmd]] = &[
    TRANS_ACT_TO_LPS_8723D,
    TRANS_ACT_TO_PRE_CARDDIS_8723D,
    TRANS_ACT_TO_CARDEMU_8723D,
    TRANS_CARDEMU_TO_CARDDIS_8723D,
    TRANS_ACT_TO_POST_CARDDIS_8723D,
];

/// `init_power_on_8814a[]`.
pub const INIT_POWER_ON_8814A: &[PwrCmd] = &[];

/// `trans_carddis_to_cardemu_8814a[]`.
pub const TRANS_CARDDIS_TO_CARDEMU_8814A: &[PwrCmd] = &[
    PwrCmd::new(
        0x0012,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x40,
        },
    ),
    PwrCmd::new(
        0x0015,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0015,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0023,
        0xff,
        PwrOp::Write {
            mask: 0x10,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0046,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0062,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0301,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0071,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_act_8814a[]`.
pub const TRANS_CARDEMU_TO_ACT_8814A: &[PwrCmd] = &[
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0006,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x00f0,
        0xff,
        PwrOp::Write {
            mask: 0x80,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0081,
        0xff,
        PwrOp::Write {
            mask: 0x30,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x01,
            value: 0x00,
        },
    ),
];

/// `card_enable_flow_8814a[]`.
pub const CARD_ENABLE_FLOW_8814A: &[&[PwrCmd]] = &[
    INIT_POWER_ON_8814A,
    TRANS_CARDDIS_TO_CARDEMU_8814A,
    TRANS_CARDEMU_TO_ACT_8814A,
];

/// `trans_act_to_cardemu_8814a[]`.
pub const TRANS_ACT_TO_CARDEMU_8814A: &[PwrCmd] = &[
    PwrCmd::new(
        0x0c00,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x0e00,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x04,
        },
    ),
    PwrCmd::new(
        0x1002,
        0xff,
        PwrOp::Write {
            mask: 0x01,
            value: 0x00,
        },
    ),
    PwrCmd::new(0x0000, 0xff, PwrOp::DelayUs(2)),
    PwrCmd::new(
        0x1002,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0007,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x28,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x02,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Poll {
            mask: 0x02,
            value: 0x00,
        },
    ),
];

/// `trans_cardemu_to_carddis_8814a[]`.
pub const TRANS_CARDEMU_TO_CARDDIS_8814A: &[PwrCmd] = &[
    PwrCmd::new(
        0x0003,
        0xff,
        PwrOp::Write {
            mask: 0x04,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0080,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x01,
        },
    ),
    PwrCmd::new(
        0x0081,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x30,
        },
    ),
    PwrCmd::new(
        0x0045,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0046,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0xff,
        },
    ),
    PwrCmd::new(
        0x0047,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0015,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x40,
        },
    ),
    PwrCmd::new(
        0x0015,
        0xff,
        PwrOp::Write {
            mask: 0x20,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x0012,
        0xff,
        PwrOp::Write {
            mask: 0x40,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0023,
        0xff,
        PwrOp::Write {
            mask: 0x10,
            value: 0x10,
        },
    ),
    PwrCmd::new(
        0x0008,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0007,
        0xff,
        PwrOp::Write {
            mask: 0xff,
            value: 0x20,
        },
    ),
    PwrCmd::new(
        0x001f,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0020,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0021,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0076,
        0xff,
        PwrOp::Write {
            mask: 0x02,
            value: 0x00,
        },
    ),
    PwrCmd::new(
        0x0091,
        0xff,
        PwrOp::Write {
            mask: 0xa0,
            value: 0xa0,
        },
    ),
    PwrCmd::new(
        0x0070,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x08,
        },
    ),
    PwrCmd::new(
        0x0005,
        0xff,
        PwrOp::Write {
            mask: 0x08,
            value: 0x08,
        },
    ),
];

/// `card_disable_flow_8814a[]`.
pub const CARD_DISABLE_FLOW_8814A: &[&[PwrCmd]] =
    &[TRANS_ACT_TO_CARDEMU_8814A, TRANS_CARDEMU_TO_CARDDIS_8814A];

/// `pcie_gen1_param_8822b[]` (up to its `0xffff` terminator).
pub const PCIE_GEN1_PARAM_8822B: &[IntfPhyPara] = &[
    IntfPhyPara::new(0x0001, 0xa841, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0002, 0x60c6, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0008, 0x3596, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0009, 0x321c, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x000a, 0x9623, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0020, 0x94ff, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0021, 0xffcf, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0026, 0xc006, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0029, 0xff0e, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x002a, 0x1840, IpSel::Phy, 0x0004),
];

/// `pcie_gen2_param_8822b[]` (up to its `0xffff` terminator).
pub const PCIE_GEN2_PARAM_8822B: &[IntfPhyPara] = &[
    IntfPhyPara::new(0x0001, 0xa841, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0002, 0x60c6, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0008, 0x3597, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0009, 0x321c, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x000a, 0x9623, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0020, 0x94ff, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0021, 0xffcf, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0026, 0xc006, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x0029, 0xff0e, IpSel::Phy, 0x0004),
    IntfPhyPara::new(0x002a, 0x3040, IpSel::Phy, 0x0004),
];

/// `pcie_gen1_param_8822c[]` (up to its `0xffff` terminator).
pub const PCIE_GEN1_PARAM_8822C: &[IntfPhyPara] = &[];

/// `pcie_gen2_param_8822c[]` (up to its `0xffff` terminator).
pub const PCIE_GEN2_PARAM_8822C: &[IntfPhyPara] = &[];

/// `pcie_gen1_param_8821c[]` (up to its `0xffff` terminator).
pub const PCIE_GEN1_PARAM_8821C: &[IntfPhyPara] =
    &[IntfPhyPara::new(0x0009, 0x6380, IpSel::Phy, 0xffff)];

/// `pcie_gen2_param_8821c[]` (up to its `0xffff` terminator).
pub const PCIE_GEN2_PARAM_8821C: &[IntfPhyPara] = &[];

/// `pcie_gen1_param_8723d[]` (up to its `0xffff` terminator).
pub const PCIE_GEN1_PARAM_8723D: &[IntfPhyPara] = &[
    IntfPhyPara::new(0x0008, 0x4a22, IpSel::Phy, 0xffff),
    IntfPhyPara::new(0x0009, 0x1000, IpSel::Phy, 0xfffc),
];

/// `pcie_gen2_param_8723d[]` (up to its `0xffff` terminator).
pub const PCIE_GEN2_PARAM_8723D: &[IntfPhyPara] = &[];
