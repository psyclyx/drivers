//! SD/MMC commands and responses as the SDHCI command register and
//! response registers carry them.
//!
//! Opcodes are the `MMC_*`/`SD_*` numbers of `include/linux/mmc/mmc.h` and
//! `sd.h`. A [`RespType`] is one of the `MMC_RSP_R*` flag combinations of
//! `include/linux/mmc/core.h`; [`RespType::sdhci_flags`] is the low byte
//! `sdhci_send_command` builds from them. [`Response`] holds the words in
//! Linux's `cmd->resp[]` order, with [`Response::from_raw_136`] doing the
//! CRC-stripping shift of `sdhci_read_rsp_136`.

use crate::regs::CommandReg;

/// Command indices (`include/linux/mmc/mmc.h`, `sd.h`).
pub mod opcode {
    /// `MMC_GO_IDLE_STATE` (CMD0, bc, no response).
    pub const GO_IDLE_STATE: u8 = 0;
    /// `MMC_SEND_OP_COND` (CMD1, bcr, R3): eMMC OCR negotiation.
    pub const SEND_OP_COND: u8 = 1;
    /// `MMC_ALL_SEND_CID` (CMD2, bcr, R2).
    pub const ALL_SEND_CID: u8 = 2;
    /// `MMC_SET_RELATIVE_ADDR` / `SD_SEND_RELATIVE_ADDR` (CMD3).
    pub const SET_RELATIVE_ADDR: u8 = 3;
    /// `MMC_SET_DSR` (CMD4).
    pub const SET_DSR: u8 = 4;
    /// `MMC_SLEEP_AWAKE` (CMD5, R1b).
    pub const SLEEP_AWAKE: u8 = 5;
    /// `MMC_SWITCH` (CMD6, ac, R1b) and `SD_SWITCH` (CMD6, adtc, R1).
    pub const SWITCH: u8 = 6;
    /// `MMC_SELECT_CARD` (CMD7, R1 with RCA, no response with RCA 0).
    pub const SELECT_CARD: u8 = 7;
    /// `MMC_SEND_EXT_CSD` (CMD8, adtc, R1) and `SD_SEND_IF_COND` (CMD8, bcr, R7).
    pub const SEND_EXT_CSD: u8 = 8;
    /// `SD_SEND_IF_COND` (CMD8, R7).
    pub const SEND_IF_COND: u8 = 8;
    /// `MMC_SEND_CSD` (CMD9, ac, R2).
    pub const SEND_CSD: u8 = 9;
    /// `MMC_SEND_CID` (CMD10, ac, R2).
    pub const SEND_CID: u8 = 10;
    /// `SD_SWITCH_VOLTAGE` (CMD11, ac, R1).
    pub const SWITCH_VOLTAGE: u8 = 11;
    /// `MMC_STOP_TRANSMISSION` (CMD12, ac, R1b).
    pub const STOP_TRANSMISSION: u8 = 12;
    /// `MMC_SEND_STATUS` (CMD13, ac, R1).
    pub const SEND_STATUS: u8 = 13;
    /// `MMC_BUS_TEST_R` (CMD14).
    pub const BUS_TEST_R: u8 = 14;
    /// `MMC_GO_INACTIVE_STATE` (CMD15).
    pub const GO_INACTIVE_STATE: u8 = 15;
    /// `MMC_SET_BLOCKLEN` (CMD16, ac, R1).
    pub const SET_BLOCKLEN: u8 = 16;
    /// `MMC_READ_SINGLE_BLOCK` (CMD17, adtc, R1).
    pub const READ_SINGLE_BLOCK: u8 = 17;
    /// `MMC_READ_MULTIPLE_BLOCK` (CMD18, adtc, R1).
    pub const READ_MULTIPLE_BLOCK: u8 = 18;
    /// `MMC_SEND_TUNING_BLOCK` (CMD19, SD tuning) and `MMC_BUS_TEST_W`.
    pub const SEND_TUNING_BLOCK: u8 = 19;
    /// `MMC_SEND_TUNING_BLOCK_HS200` (CMD21, eMMC tuning).
    pub const SEND_TUNING_BLOCK_HS200: u8 = 21;
    /// `SD_ADDR_EXT` (CMD22, SDUC).
    pub const ADDR_EXT: u8 = 22;
    /// `MMC_SET_BLOCK_COUNT` (CMD23, ac, R1).
    pub const SET_BLOCK_COUNT: u8 = 23;
    /// `MMC_WRITE_BLOCK` (CMD24, adtc, R1).
    pub const WRITE_BLOCK: u8 = 24;
    /// `MMC_WRITE_MULTIPLE_BLOCK` (CMD25, adtc, R1).
    pub const WRITE_MULTIPLE_BLOCK: u8 = 25;
    /// `SD_ERASE_WR_BLK_START` (CMD32, ac, R1).
    pub const SD_ERASE_WR_BLK_START: u8 = 32;
    /// `SD_ERASE_WR_BLK_END` (CMD33, ac, R1).
    pub const SD_ERASE_WR_BLK_END: u8 = 33;
    /// `MMC_ERASE_GROUP_START` (CMD35, ac, R1).
    pub const ERASE_GROUP_START: u8 = 35;
    /// `MMC_ERASE_GROUP_END` (CMD36, ac, R1).
    pub const ERASE_GROUP_END: u8 = 36;
    /// `MMC_ERASE` (CMD38, ac, R1b).
    pub const ERASE: u8 = 38;
    /// MMC_CMDQ_TASK_MGMT (CMD48, R1b).
    pub const CMDQ_TASK_MGMT: u8 = 48;
    /// `SD_READ_EXTR_SINGLE` (CMD48).
    pub const READ_EXTR_SINGLE: u8 = 48;
    /// `SD_WRITE_EXTR_SINGLE` (CMD49).
    pub const WRITE_EXTR_SINGLE: u8 = 49;
    /// `MMC_APP_CMD` (CMD55, ac, R1).
    pub const APP_CMD: u8 = 55;
    /// `MMC_GEN_CMD` (CMD56).
    pub const GEN_CMD: u8 = 56;

    /// `SD_APP_SET_BUS_WIDTH` (ACMD6, ac, R1).
    pub const APP_SET_BUS_WIDTH: u8 = 6;
    /// `SD_APP_SD_STATUS` (ACMD13, adtc, R1).
    pub const APP_SD_STATUS: u8 = 13;
    /// `SD_APP_SEND_NUM_WR_BLKS` (ACMD22).
    pub const APP_SEND_NUM_WR_BLKS: u8 = 22;
    /// `SD_APP_OP_COND` (ACMD41, bcr, R3).
    pub const APP_OP_COND: u8 = 41;
    /// `SD_APP_SEND_SCR` (ACMD51, adtc, R1).
    pub const APP_SEND_SCR: u8 = 51;

    /// `mmc_op_multi`: a multiple-block read or write.
    #[inline]
    #[must_use]
    pub const fn is_multi(op: u8) -> bool {
        op == WRITE_MULTIPLE_BLOCK || op == READ_MULTIPLE_BLOCK
    }
    /// `mmc_op_tuning`: CMD19 or CMD21.
    #[inline]
    #[must_use]
    pub const fn is_tuning(op: u8) -> bool {
        op == SEND_TUNING_BLOCK || op == SEND_TUNING_BLOCK_HS200
    }
}

/// `MMC_RSP_*` flag bits (`include/linux/mmc/core.h`).
pub mod rsp {
    /// `MMC_RSP_PRESENT`.
    pub const PRESENT: u8 = 1 << 0;
    /// `MMC_RSP_136`.
    pub const LONG_136: u8 = 1 << 1;
    /// `MMC_RSP_CRC`.
    pub const CRC: u8 = 1 << 2;
    /// `MMC_RSP_BUSY`.
    pub const BUSY: u8 = 1 << 3;
    /// `MMC_RSP_OPCODE`.
    pub const OPCODE: u8 = 1 << 4;
}

/// A response type: one of Linux's `MMC_RSP_R*` combinations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum RespType {
    /// `MMC_RSP_NONE`.
    #[default]
    None,
    /// `MMC_RSP_R1`: 48 bits, CRC and opcode checked (also R5, R6, R7).
    R1,
    /// `MMC_RSP_R1B`: R1 with busy signalling on DAT0.
    R1b,
    /// `MMC_RSP_R2`: 136 bits with CRC (CID/CSD).
    R2,
    /// `MMC_RSP_R3`: 48 bits, no CRC, no opcode (OCR; also R4).
    R3,
    /// `MMC_RSP_R6`: R1 flags; the response carries an RCA.
    R6,
    /// `MMC_RSP_R7`: R1 flags; the response echoes CMD8's pattern.
    R7,
}

impl RespType {
    /// The `MMC_RSP_*` flags (`mmc_resp_type`).
    #[inline]
    #[must_use]
    pub const fn flags(self) -> u8 {
        match self {
            Self::None => 0,
            Self::R1 | Self::R6 | Self::R7 => rsp::PRESENT | rsp::CRC | rsp::OPCODE,
            Self::R1b => rsp::PRESENT | rsp::CRC | rsp::OPCODE | rsp::BUSY,
            Self::R2 => rsp::PRESENT | rsp::LONG_136 | rsp::CRC,
            Self::R3 => rsp::PRESENT,
        }
    }
    /// Does the response exist (`MMC_RSP_PRESENT`)?
    #[inline]
    #[must_use]
    pub const fn present(self) -> bool {
        self.flags() & rsp::PRESENT != 0
    }
    /// Is it 136 bits (`MMC_RSP_136`)?
    #[inline]
    #[must_use]
    pub const fn is_136(self) -> bool {
        self.flags() & rsp::LONG_136 != 0
    }
    /// Does the card signal busy on DAT0 afterwards (`MMC_RSP_BUSY`)?
    #[inline]
    #[must_use]
    pub const fn busy(self) -> bool {
        self.flags() & rsp::BUSY != 0
    }
    /// From `MMC_RSP_*` flags (the `BUSY` + `136` combination has no type
    /// and maps to R2 as `sdhci_send_command` strips busy from it).
    #[must_use]
    pub const fn from_flags(flags: u8) -> Self {
        if flags & rsp::PRESENT == 0 {
            Self::None
        } else if flags & rsp::LONG_136 != 0 {
            Self::R2
        } else if flags & rsp::CRC == 0 {
            Self::R3
        } else if flags & rsp::BUSY != 0 {
            Self::R1b
        } else {
            Self::R1
        }
    }
    /// The low byte of the SDHCI command register (`sdhci_send_command`):
    /// response type select, CRC and index check enables, data present.
    #[inline]
    #[must_use]
    pub const fn sdhci_flags(self, data_present: bool) -> u8 {
        let f = self.flags();
        let mut flags = if f & rsp::PRESENT == 0 {
            CommandReg::RESP_NONE
        } else if f & rsp::LONG_136 != 0 {
            CommandReg::RESP_LONG
        } else if f & rsp::BUSY != 0 {
            CommandReg::RESP_SHORT_BUSY
        } else {
            CommandReg::RESP_SHORT
        } as u8;
        if f & rsp::CRC != 0 {
            flags |= 0x08; // SDHCI_CMD_CRC
        }
        if f & rsp::OPCODE != 0 {
            flags |= 0x10; // SDHCI_CMD_INDEX
        }
        if data_present {
            flags |= 0x20; // SDHCI_CMD_DATA
        }
        flags
    }
}

/// One command as the card protocol defines it (`struct mmc_command`
/// without the kernel's bookkeeping).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Command {
    /// Command index.
    pub opcode: u8,
    /// 32-bit argument.
    pub arg: u32,
    /// Response type.
    pub resp: RespType,
    /// For R1b commands: how long the card may hold DAT0 low, in
    /// milliseconds (`cmd->busy_timeout`); 0 = unspecified, the host
    /// uses its maximum (`sdhci_calc_timeout`).
    pub busy_timeout_ms: u32,
}

impl Command {
    /// A command.
    #[inline]
    #[must_use]
    pub const fn new(opcode: u8, arg: u32, resp: RespType) -> Self {
        Self {
            opcode,
            arg,
            resp,
            busy_timeout_ms: 0,
        }
    }
    /// With a busy timeout (`mmc_prepare_busy_cmd`).
    #[inline]
    #[must_use]
    pub const fn with_busy_timeout(mut self, ms: u32) -> Self {
        self.busy_timeout_ms = ms;
        self
    }
    /// The SDHCI command register value (`SDHCI_MAKE_CMD(opcode, flags)`).
    /// `data_present` also covers the tuning commands, whose data the
    /// controller consumes itself ("CMD19 is special in that the Data
    /// Present Select should be set").
    #[inline]
    #[must_use]
    pub const fn sdhci_reg(&self, data_present: bool) -> CommandReg {
        let dp = data_present || opcode::is_tuning(self.opcode);
        CommandReg::make(self.opcode, self.resp.sdhci_flags(dp))
    }
    /// `sdhci_data_line_cmd`: does this command use the DAT lines (data
    /// transfer or busy signalling), so `DATA_INHIBIT` must be clear?
    #[inline]
    #[must_use]
    pub const fn uses_data_line(&self, has_data: bool) -> bool {
        has_data || self.resp.busy()
    }
}

/// A response as Linux stores it: `cmd->resp[0..4]`, most significant word
/// first; short responses use `resp[0]` only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Response {
    /// The words.
    pub words: [u32; 4],
}

impl Response {
    /// A short (48-bit) response from `SDHCI_RESPONSE`.
    #[inline]
    #[must_use]
    pub const fn short(r0: u32) -> Self {
        Self {
            words: [r0, 0, 0, 0],
        }
    }
    /// `sdhci_read_rsp_136`: from the four `SDHCI_RESPONSE` dwords as read
    /// (`raw[i]` is the register at `0x10 + 4 * i`). The controller strips
    /// the CRC and start bit, so bits 127:8 of the card's 136-bit response
    /// sit in bits 119:0 of the registers; Linux shifts them up by 8 so
    /// `resp[0]` bit 31 is response bit 127. `has_crc` is
    /// `SDHCI_QUIRK2_RSP_136_HAS_CRC`: the controller already left the
    /// bits in place.
    #[must_use]
    pub const fn from_raw_136(raw: [u32; 4], has_crc: bool) -> Self {
        // for (i = 0; i < 4; i++) cmd->resp[i] = readl(RESPONSE + (3 - i) * 4)
        let mut r = [raw[3], raw[2], raw[1], raw[0]];
        if !has_crc {
            r[0] = (r[0] << 8) | (r[1] >> 24);
            r[1] = (r[1] << 8) | (r[2] >> 24);
            r[2] = (r[2] << 8) | (r[3] >> 24);
            r[3] <<= 8;
        }
        Self { words: r }
    }
    /// Reverse of [`from_raw_136`](Self::from_raw_136) without CRC: the
    /// register dwords a controller presents for these response words
    /// (for models and tests).
    #[must_use]
    pub const fn to_raw_136(self) -> [u32; 4] {
        let r = self.words;
        // Register 3 (0x1c) holds bits 119:88 = r[0] >> 8 | r[1] << 24 ...
        let w3 = r[0] >> 8; // top byte of the 136-bit field is the CRC/start the hw strips
        let w2 = (r[1] >> 8) | (r[0] << 24);
        let w1 = (r[2] >> 8) | (r[1] << 24);
        let w0 = (r[3] >> 8) | (r[2] << 24);
        [w0, w1, w2, w3]
    }
    /// `resp[0]`.
    #[inline]
    #[must_use]
    pub const fn r0(&self) -> u32 {
        self.words[0]
    }
    /// The R1 card status in a short response.
    #[inline]
    #[must_use]
    pub const fn card_status(&self) -> CardStatus {
        CardStatus(self.words[0])
    }
    /// The RCA in an R6 response (`cmd.resp[0] >> 16`,
    /// `mmc_send_relative_addr`).
    #[inline]
    #[must_use]
    pub const fn rca(&self) -> u16 {
        (self.words[0] >> 16) as u16
    }
}

hw::bitfield! {
    /// R1 card status (`R1_*` in `include/linux/mmc/mmc.h`; SD Physical
    /// Layer §4.10.1, JEDEC JESD84 §6.13).
    pub struct CardStatus(u32) {
        /// `R1_APP_CMD`: the card expects an ACMD.
        APP_CMD: [5],
        /// `R1_EXCEPTION_EVENT` (eMMC).
        EXCEPTION_EVENT: [6],
        /// `R1_SWITCH_ERROR` (eMMC CMD6 failed).
        SWITCH_ERROR: [7],
        /// `R1_READY_FOR_DATA`.
        READY_FOR_DATA: [8],
        /// `R1_CURRENT_STATE`: the card state machine (`R1_STATE_*`).
        CURRENT_STATE: [9..13],
        /// `R1_ERASE_RESET`.
        ERASE_RESET: [13],
        /// `R1_CARD_ECC_DISABLED`.
        CARD_ECC_DISABLED: [14],
        /// `R1_WP_ERASE_SKIP`.
        WP_ERASE_SKIP: [15],
        /// `R1_CID_CSD_OVERWRITE`.
        CID_CSD_OVERWRITE: [16],
        /// `R1_OVERRUN`.
        OVERRUN: [17],
        /// `R1_UNDERRUN`.
        UNDERRUN: [18],
        /// `R1_ERROR`: a general or unknown error.
        ERROR: [19],
        /// `R1_CC_ERROR`.
        CC_ERROR: [20],
        /// `R1_CARD_ECC_FAILED`.
        CARD_ECC_FAILED: [21],
        /// `R1_ILLEGAL_COMMAND`.
        ILLEGAL_COMMAND: [22],
        /// `R1_COM_CRC_ERROR`.
        COM_CRC_ERROR: [23],
        /// `R1_LOCK_UNLOCK_FAILED`.
        LOCK_UNLOCK_FAILED: [24],
        /// `R1_CARD_IS_LOCKED`.
        CARD_IS_LOCKED: [25],
        /// `R1_WP_VIOLATION`.
        WP_VIOLATION: [26],
        /// `R1_ERASE_PARAM`.
        ERASE_PARAM: [27],
        /// `R1_ERASE_SEQ_ERROR`.
        ERASE_SEQ_ERROR: [28],
        /// `R1_BLOCK_LEN_ERROR`.
        BLOCK_LEN_ERROR: [29],
        /// `R1_ADDRESS_ERROR`.
        ADDRESS_ERROR: [30],
        /// `R1_OUT_OF_RANGE`.
        OUT_OF_RANGE: [31],
    }
}

/// `R1_STATE_*`: the card states in `CardStatus::CURRENT_STATE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum CardState {
    /// `R1_STATE_IDLE`.
    Idle = 0,
    /// `R1_STATE_READY`.
    Ready = 1,
    /// `R1_STATE_IDENT`.
    Ident = 2,
    /// `R1_STATE_STBY`.
    Stby = 3,
    /// `R1_STATE_TRAN`.
    Tran = 4,
    /// `R1_STATE_DATA`.
    Data = 5,
    /// `R1_STATE_RCV`.
    Rcv = 6,
    /// `R1_STATE_PRG`.
    Prg = 7,
    /// `R1_STATE_DIS`.
    Dis = 8,
    /// Reserved encodings 9..=15.
    Reserved = 15,
}

impl CardStatus {
    /// `R1_STATUS(x)`: the error bits Linux checks after a switch
    /// (`0xFFF9A000`).
    pub const ERROR_BITS: u32 = 0xfff9_a000;

    /// `R1_CURRENT_STATE(x)` as a [`CardState`].
    #[inline]
    #[must_use]
    pub const fn state(self) -> CardState {
        match (self.0 >> 9) & 0xf {
            0 => CardState::Idle,
            1 => CardState::Ready,
            2 => CardState::Ident,
            3 => CardState::Stby,
            4 => CardState::Tran,
            5 => CardState::Data,
            6 => CardState::Rcv,
            7 => CardState::Prg,
            8 => CardState::Dis,
            _ => CardState::Reserved,
        }
    }
    /// `mmc_ready_for_data`: `READY_FOR_DATA` set and in the transfer
    /// state ("some cards mishandle the status bits, so check both").
    #[inline]
    #[must_use]
    pub const fn ready_for_data(self) -> bool {
        self.0 & (1 << 8) != 0 && (self.0 >> 9) & 0xf == 4
    }
    /// `R1_STATUS(x)`: the error bits that are set.
    #[inline]
    #[must_use]
    pub const fn errors(self) -> u32 {
        self.0 & Self::ERROR_BITS
    }
    /// A status with `state` in `CURRENT_STATE` and `READY_FOR_DATA` as given
    /// (for models and tests).
    #[must_use]
    pub const fn in_state(state: CardState, ready: bool) -> Self {
        Self(((state as u32) << 9) | if ready { 1 << 8 } else { 0 })
    }
}

/// `MMC_CARD_BUSY`: OCR bit 31, "card power up status" (clear while busy).
pub const OCR_CARD_BUSY: u32 = 0x8000_0000;

/// `SD_SEND_IF_COND` argument (`__mmc_send_if_cond`): the host voltage
/// supply flag (bit 8, set when `ocr & 0xFF8000` has any 2.7-3.6 V bit),
/// PCIe probe bits, and the `0xAA` check pattern.
#[must_use]
pub const fn if_cond_arg(ocr: u32) -> u32 {
    let vhs = if ocr & 0xff_8000 != 0 { 1 } else { 0 };
    (vhs << 8) | 0xaa
}

/// `IF_COND_PATTERN`: the check pattern CMD8 echoes.
pub const IF_COND_PATTERN: u8 = 0xaa;

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_flag_values() {
        // MMC_RSP_R1 = PRESENT|CRC|OPCODE = 0x15, R1B = 0x1d, R2 = 0x07, R3 = 0x01
        assert_eq!(RespType::R1.flags(), 0x15);
        assert_eq!(RespType::R1b.flags(), 0x1d);
        assert_eq!(RespType::R2.flags(), 0x07);
        assert_eq!(RespType::R3.flags(), 0x01);
        assert_eq!(RespType::None.flags(), 0);
        // sdhci_send_command: R1 -> SHORT|CRC|INDEX = 0x1a; with data 0x3a
        assert_eq!(RespType::R1.sdhci_flags(false), 0x1a);
        assert_eq!(RespType::R1.sdhci_flags(true), 0x3a);
        assert_eq!(RespType::R1b.sdhci_flags(false), 0x1b);
        assert_eq!(RespType::R2.sdhci_flags(false), 0x09);
        assert_eq!(RespType::R3.sdhci_flags(false), 0x02);
        assert_eq!(RespType::None.sdhci_flags(false), 0x00);
        let c = Command::new(opcode::READ_SINGLE_BLOCK, 0x1234, RespType::R1);
        assert_eq!(c.sdhci_reg(true).0, 0x113a);
        // CMD19 sets Data Present even without a data descriptor.
        let t = Command::new(opcode::SEND_TUNING_BLOCK, 0, RespType::R1);
        assert_eq!(t.sdhci_reg(false).0, 0x133a);
        assert!(Command::new(12, 0, RespType::R1b).uses_data_line(false));
        assert!(!Command::new(13, 0, RespType::R1).uses_data_line(false));
    }

    #[test]
    fn response_136_shift_matches_sdhci_read_rsp_136() {
        // A CSD whose 128 bits are 0x00112233_44556677_8899aabb_ccddeeff
        // arrives in the registers as bits 119:0 = the 128 bits >> 8.
        let words = [0x0011_2233u32, 0x4455_6677, 0x8899_aabb, 0xccdd_eeff];
        let r = Response { words };
        let raw = r.to_raw_136();
        assert_eq!(Response::from_raw_136(raw, false).words[..3], words[..3]);
        // The lowest byte (the CRC, stripped) comes back as zero.
        assert_eq!(
            Response::from_raw_136(raw, false).words[3],
            words[3] & !0xff
        );
        // With the CRC quirk the words are as read, reversed.
        assert_eq!(
            Response::from_raw_136([1, 2, 3, 4], true).words,
            [4, 3, 2, 1]
        );
    }

    #[test]
    fn card_status_decodes() {
        let s = CardStatus::in_state(CardState::Tran, true);
        assert_eq!(s.0, 0x0900);
        assert!(s.ready_for_data());
        assert_eq!(s.state(), CardState::Tran);
        assert!(!CardStatus::in_state(CardState::Prg, false).ready_for_data());
        assert_eq!(CardStatus(1 << 22).errors(), 1 << 22);
        assert_eq!(CardStatus(0xffff_ffff).errors(), 0xfff9_a000);
        assert_eq!(CardStatus(9 << 9).state(), CardState::Reserved);
        assert_eq!(Response::short(0x1234_0520).rca(), 0x1234);
        assert_eq!(if_cond_arg(0x00ff_8000), 0x1aa);
        assert_eq!(if_cond_arg(0x80), 0xaa);
    }

    proptest! {
        #[test]
        fn from_flags_roundtrip(f in 0u8..32) {
            let t = RespType::from_flags(f);
            // Presence and length always survive; every named type is a fixed
            // point (R6/R7 alias R1).
            prop_assert_eq!(t.present(), f & rsp::PRESENT != 0);
            prop_assert_eq!(t.is_136(), f & (rsp::PRESENT | rsp::LONG_136) == (rsp::PRESENT | rsp::LONG_136));
            for t in [RespType::None, RespType::R1, RespType::R1b, RespType::R2, RespType::R3] {
                prop_assert_eq!(RespType::from_flags(t.flags()), t);
            }
            prop_assert_eq!(RespType::from_flags(RespType::R6.flags()), RespType::R1);
        }

        #[test]
        fn raw_136_roundtrip(w0: u32, w1: u32, w2: u32, w3: u32) {
            let r = Response { words: [w0, w1, w2, w3 & !0xff] };
            prop_assert_eq!(Response::from_raw_136(r.to_raw_136(), false), r);
        }
    }
}
