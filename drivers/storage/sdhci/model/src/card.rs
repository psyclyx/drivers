//! The card behind the slot: an SD memory card (SDSC or SDHC) or an eMMC
//! device, as the SD Physical Layer Simplified Specification and JESD84
//! describe their command state machines. Register images (CID, CSD, SCR,
//! SD Status, switch status, EXT_CSD) are packed here with this module's
//! own bit writer, independently of the driver's decoders.

mod partitions;
use partitions::Partitions;
use std::time::Duration;

/// What kind of card.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CardType {
    /// Standard capacity SD (byte addressed, CSD v1.0).
    Sdsc,
    /// High capacity SD (block addressed, CSD v2.0).
    Sdhc,
    /// An eMMC device (JESD84-B51).
    Mmc,
}

/// How the card is built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CardConfig {
    /// Advertise SD discard through the SCR and SD Status.
    pub sd_discard: bool,
    /// eMMC high-capacity erase group in 512 KiB units.
    pub mmc_erase_units: u8,
    /// Reject the switch to high-capacity erase groups.
    pub reject_group_def: bool,
    /// The type.
    pub kind: CardType,
    /// Capacity in 512-byte sectors.
    pub sectors: u64,
    /// The slot's write-protect switch is on.
    pub write_protect: bool,
    /// SD: the CSD says that the card itself is protected for now
    /// (`TMP_WRITE_PROTECT`). The switch in the slot does not know.
    pub csd_protect: bool,
    /// The card answers CMD8 (a v2.00+ SD card). Ignored for MMC.
    pub if_cond: bool,
    /// The card supports high speed (SD CMD6 group 1 function 1; eMMC
    /// `CARD_TYPE` HS_26 | HS_52).
    pub high_speed: bool,
    /// SD: `SCR.CMD_SUPPORT` advertises CMD23.
    pub cmd23: bool,
    /// ACMD41 / CMD1 polls answered busy before power-up completes.
    pub op_cond_polls: u32,
    /// DAT0 held low after a write's data before Transfer Complete.
    pub write_busy: Duration,
    /// After a write the card reports `PRG` in CMD13 this many times.
    pub prg_polls_after_write: u32,
    /// DAT0 held low after an eMMC CMD6.
    pub switch_busy: Duration,
    /// eMMC: sector addressing (OCR bit 30); also implied above 2 GiB.
    pub mmc_sector_mode: bool,
    /// eMMC: data lines actually wired to the host (8, 4 or 1). A bus
    /// width switch beyond this succeeds on the card but data CRC fails.
    pub mmc_wired_lines: u8,
    /// eMMC: the initial `PART_CONFIG`.
    pub mmc_part_config: u8,
    /// Boot area size in 128 KiB units, zero disables both areas.
    pub mmc_boot_mult: u8,
    /// GP areas in units of a high-capacity write-protect group.
    pub mmc_gp_mult: [u8; 4],
    /// RPMB size in 128 KiB units.
    pub mmc_rpmb_mult: u8,
    /// Enhanced reliable write parameter in WR_REL_PARAM.
    pub mmc_enhanced_rpmb: bool,
    /// eMMC: `CACHE_SIZE` in KiB.
    pub mmc_cache_kib: u32,
    /// eMMC: HPI supported.
    pub mmc_hpi: bool,
    /// eMMC: `EXT_CSD_REV`.
    pub mmc_rev: u8,
    /// SD UHS-I access functions (CMD6 group 1). Zero declines S18R.
    pub sd_modes: u8,
    /// The supply never falls, so the card keeps 1.8 V signalling while the
    /// host believes that it was off.
    pub keeps_power: bool,
    /// Supported UHS output drivers in CMD6 group 3.
    pub sd_drivers: u8,
    /// Supported current limits in CMD6 group 4.
    pub sd_current: u8,
    /// Additional EXT_CSD CARD_TYPE bits beyond SDR high speed.
    pub mmc_modes: u8,
    /// Enhanced strobe support.
    pub mmc_strobe: bool,
    /// Maximum number of queued commands, zero disables CMDQ.
    pub mmc_cmdq_depth: u8,
}

impl CardConfig {
    /// A high-capacity SD card of `sectors` (rounded down to 512 KiB).
    #[must_use]
    pub fn sdhc(sectors: u64) -> Self {
        Self {
            sd_discard: false,
            mmc_erase_units: 1,
            reject_group_def: false,
            kind: CardType::Sdhc,
            sectors: sectors & !1023,
            write_protect: false,
            csd_protect: false,
            if_cond: true,
            high_speed: true,
            cmd23: true,
            op_cond_polls: 2,
            write_busy: Duration::ZERO,
            prg_polls_after_write: 0,
            switch_busy: Duration::ZERO,
            mmc_sector_mode: false,
            mmc_wired_lines: 8,
            mmc_part_config: 0,
            mmc_boot_mult: 0,
            mmc_gp_mult: [0; 4],
            mmc_rpmb_mult: 0,
            mmc_enhanced_rpmb: false,
            mmc_cache_kib: 0,
            mmc_hpi: false,
            mmc_rev: 8,
            sd_modes: 0,
            keeps_power: false,
            sd_drivers: 1,
            sd_current: 1,
            mmc_modes: 0,
            mmc_strobe: false,
            mmc_cmdq_depth: 0,
        }
    }
    /// A standard-capacity SD card (v1.x: no CMD8, no CMD23, no switch).
    #[must_use]
    pub fn sdsc_v1(sectors: u64) -> Self {
        Self {
            kind: CardType::Sdsc,
            sectors,
            if_cond: false,
            high_speed: false,
            cmd23: false,
            ..Self::sdhc(0)
        }
    }
    /// An eMMC device of `sectors`, sector addressed, 8 lines wired.
    #[must_use]
    pub fn mmc(sectors: u64) -> Self {
        Self {
            kind: CardType::Mmc,
            sectors,
            mmc_sector_mode: true,
            mmc_cache_kib: 512,
            mmc_hpi: true,
            ..Self::sdhc(0)
        }
    }
    /// SDHC with all UHS-I speed, driver and current choices.
    #[must_use]
    pub fn uhs(sectors: u64) -> Self {
        Self {
            sd_modes: 0x1f,
            sd_drivers: 15,
            sd_current: 15,
            ..Self::sdhc(sectors)
        }
    }
    /// eMMC 5.1 with DDR52, HS200, HS400, command queuing and optional strobe.
    #[must_use]
    pub fn hs400(sectors: u64, enhanced: bool) -> Self {
        Self {
            mmc_modes: 0x54,
            mmc_strobe: enhanced,
            mmc_cmdq_depth: 32,
            ..Self::mmc(sectors)
        }
    }
    const fn is_sd(&self) -> bool {
        !matches!(self.kind, CardType::Mmc)
    }
}

/// Card states (`CURRENT_STATE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum State {
    /// idle
    Idle = 0,
    /// ready
    Ready = 1,
    /// ident
    Ident = 2,
    /// stby
    Stby = 3,
    /// tran
    Tran = 4,
    /// data
    Data = 5,
    /// rcv
    Rcv = 6,
    /// prg
    Prg = 7,
    /// Fixed MMC sleeping after CMD5. Only CMD5 awake is accepted.
    Sleep = 10,
    /// ina (inactive): never answers again until power cycle.
    Inactive = 15,
}

/// The response the card puts on CMD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resp {
    /// No response (CMD0, or a command the card ignores).
    None,
    /// A 48-bit response's 32 payload bits.
    Short(u32),
    /// A 136-bit response's 128 bits (CID / CSD, with CRC7 and end bit).
    Long(u128),
}

/// The data phase the command starts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DataOp {
    /// None.
    None,
    /// The card sends these bytes (a register read).
    Send(Vec<u8>),
    /// The card sends storage starting at this byte offset.
    Read(u64),
    /// The card receives into storage at this byte offset.
    Write(u64),
}

/// What the card did with a command.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reply {
    /// The response.
    pub resp: Resp,
    /// The data phase.
    pub data: DataOp,
    /// DAT0 busy after the response (R1b).
    pub busy: Duration,
}

impl Reply {
    fn short(r: u32) -> Self {
        Self {
            resp: Resp::Short(r),
            data: DataOp::None,
            busy: Duration::ZERO,
        }
    }
}

const R1_APP_CMD: u32 = 1 << 5;
const R1_ERASE_SEQUENCE: u32 = 1 << 28;
const R1_ERASE_PARAM: u32 = 1 << 27;
const R1_SWITCH_ERROR: u32 = 1 << 7;
const R1_READY_FOR_DATA: u32 = 1 << 8;
const R1_ILLEGAL_COMMAND: u32 = 1 << 22;
const R1_WP_VIOLATION: u32 = 1 << 26;
const R1_ADDRESS_ERROR: u32 = 1 << 30;
const R1_OUT_OF_RANGE: u32 = 1 << 31;

const OCR_BUSY: u32 = 1 << 31;
const OCR_CCS: u32 = 1 << 30;
/// The voltage window the card supports (2.7–3.6 V).
pub const OCR_VOLTAGES: u32 = 0x00ff_8000;

/// Physical CMD38 sequence received by the target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Erase {
    /// First byte offset in the selected partition.
    pub first: u64,
    /// First byte after the selected interval.
    pub end: u64,
    /// Argument supplied in CMD38.
    pub argument: u32,
}

#[derive(Debug, Default, Clone)]
struct EraseState {
    start: Option<u64>,
    end: Option<u64>,
    secure: Option<(u64, u64)>,
    log: Vec<Erase>,
}

/// A card.
#[derive(Debug, Clone)]
pub struct Card {
    cfg: CardConfig,
    state: State,
    rca: u16,
    app: bool,
    /// Error bits latched for the next status (`ILLEGAL_COMMAND` etc.).
    pending_err: u32,
    op_cond_seen: u32,
    hcs: bool,
    /// Data lines the card is using.
    width: u8,
    /// SD: switched to high speed.
    hs: bool,
    s18a: bool,
    pub(super) switching: bool,
    low: bool,
    functions: [u8; 4],
    pub(super) bad_sample: bool,
    /// CMD23 count for the next multi-block transfer.
    block_count: Option<u32>,
    prg_polls: u32,
    ext_csd: [u8; 512],
    serial: Option<u32>,
    storage: Vec<u8>,
    erase: EraseState,
    partitions: Partitions,
    /// Commands seen, by index (statistics for tests).
    pub seen: [u32; 64],
}

fn put(bits: &mut u128, start: u32, size: u32, v: u128) {
    let mask = if size == 128 {
        u128::MAX
    } else {
        (1u128 << size) - 1
    };
    *bits &= !(mask << start);
    *bits |= (v & mask) << start;
}

/// CRC7 over the 15 bytes above the CRC field, as the card computes it.
fn crc7(bytes: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in bytes {
        for i in (0..8).rev() {
            let bit = (b >> i) & 1;
            let top = (crc >> 6) & 1;
            crc = (crc << 1) & 0x7f;
            if bit ^ top != 0 {
                crc ^= 0x09;
            }
        }
    }
    crc
}

fn seal(mut v: u128) -> u128 {
    let bytes = v.to_be_bytes();
    let c = crc7(&bytes[..15]);
    put(&mut v, 1, 7, u128::from(c));
    put(&mut v, 0, 1, 1);
    v
}

impl Card {
    /// A card fresh from the factory: idle, storage zeroed.
    #[must_use]
    pub fn new(cfg: CardConfig) -> Self {
        let bytes = usize::try_from(cfg.sectors * 512).expect("card fits in memory");
        let mut c = Self {
            state: State::Idle,
            rca: 0,
            app: false,
            pending_err: 0,
            op_cond_seen: 0,
            hcs: false,
            width: 1,
            hs: false,
            s18a: false,
            switching: false,
            low: false,
            functions: [0; 4],
            bad_sample: false,
            block_count: None,
            prg_polls: 0,
            erase: EraseState::default(),
            partitions: Partitions::new(&cfg),
            ext_csd: [0; 512],
            serial: None,
            storage: vec![0; bytes],
            seen: [0; 64],
            cfg,
        };
        c.ext_csd = c.build_ext_csd();
        c
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &CardConfig {
        &self.cfg
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Override the serial in the CID to model media replacement.
    pub fn set_serial(&mut self, serial: u32) {
        self.serial = Some(serial);
    }
    /// Inject loss of volatile cache enable across a retained sleep.
    pub fn lose_cache_state(&mut self) {
        self.ext_csd[33] = 0;
    }
    /// The RCA the card answers to.
    #[must_use]
    pub const fn rca(&self) -> u16 {
        self.rca
    }
    /// Data lines the card drives.
    #[must_use]
    pub const fn width(&self) -> u8 {
        self.width
    }
    /// The card's storage.
    #[must_use]
    pub fn storage(&self) -> &[u8] {
        &self.storage
    }
    /// Mutable storage (to preload images).
    pub fn storage_mut(&mut self) -> &mut [u8] {
        &mut self.storage
    }
    /// The live EXT_CSD (eMMC).
    #[must_use]
    pub const fn ext_csd(&self) -> &[u8; 512] {
        &self.ext_csd
    }
    /// SD: switched to high speed; eMMC: `HS_TIMING` is 1.
    #[must_use]
    pub const fn high_speed(&self) -> bool {
        if self.cfg.is_sd() {
            self.hs
        } else {
            self.ext_csd[185] & 15 != 0
        }
    }
    /// Accepted erase requests. A secure trim appears twice, one entry
    /// for the mark phase and one for the actual erase.
    #[must_use]
    pub fn erases(&self) -> &[Erase] {
        &self.erase.log
    }

    /// VDD removed: everything volatile is lost.
    pub fn power_off(&mut self) {
        self.state = State::Idle;
        self.rca = 0;
        self.app = false;
        self.pending_err = 0;
        self.op_cond_seen = 0;
        self.width = 1;
        self.hs = false;
        self.hcs = false;
        self.s18a = false;
        self.switching = false;
        self.low &= self.cfg.keeps_power;
        self.functions = [0; 4];
        self.bad_sample = false;
        self.block_count = None;
        self.prg_polls = 0;
        self.erase.start = None;
        self.erase.end = None;
        self.erase.secure = None;
        self.partitions.reset();
        self.ext_csd = self.build_ext_csd();
    }
    /// Does the card address in sectors?
    #[must_use]
    pub const fn block_addressed(&self) -> bool {
        match self.cfg.kind {
            CardType::Sdsc => false,
            CardType::Sdhc => true,
            CardType::Mmc => self.cfg.mmc_sector_mode || self.cfg.sectors > (1 << 22),
        }
    }

    fn status(&mut self) -> u32 {
        let mut st = (self.state as u32 & 0xf) << 9;
        if matches!(self.state, State::Tran) {
            st |= R1_READY_FOR_DATA;
        }
        if self.app {
            st |= R1_APP_CMD;
        }
        st |= core::mem::take(&mut self.pending_err);
        st
    }

    fn illegal(&mut self) -> Option<Reply> {
        self.pending_err |= R1_ILLEGAL_COMMAND;
        None
    }

    /// The card's write-protect switch (seen by the host's PRESENT_STATE).
    #[must_use]
    pub const fn write_protected(&self) -> bool {
        self.cfg.write_protect
    }

    /// Handle one command. `None` is no response (a timeout on the host).
    pub fn command(&mut self, op: u8, arg: u32) -> Option<Reply> {
        self.seen[usize::from(op & 63)] += 1;
        if matches!(self.state, State::Inactive) || (self.state == State::Sleep && op != 5) {
            return None;
        }
        let app = core::mem::take(&mut self.app);
        if self.cfg.is_sd()
            && app
            && let Some(r) = self.sd_app(op, arg)
        {
            return r;
        }
        if self.cfg.is_sd() {
            self.sd(op, arg)
        } else {
            self.mmc(op, arg)
        }
    }

    fn addressed(&self, arg: u32) -> bool {
        (arg >> 16) as u16 == self.rca
    }

    fn data_offset(&mut self, arg: u32, blocks: u64) -> Option<u64> {
        let off = if self.block_addressed() {
            u64::from(arg) * 512
        } else {
            u64::from(arg)
        };
        if off % 512 != 0 {
            self.pending_err |= R1_ADDRESS_ERROR;
            return None;
        }
        if off + blocks * 512 > self.area_size(self.active_area()) {
            self.pending_err |= R1_OUT_OF_RANGE;
            return None;
        }
        Some(off)
    }

    fn erase_address(&mut self, arg: u32, first: bool) -> Reply {
        if self.active_area() != 0 {
            self.pending_err |= R1_ILLEGAL_COMMAND;
            return Reply::short(self.status());
        }
        let offset = self.data_offset(arg, 1);
        self.erase.end = None;
        if first {
            self.erase.start = offset;
        } else {
            match (self.erase.start, offset) {
                (Some(a), Some(b)) if a <= b => self.erase.end = Some(b + 512),
                _ => self.pending_err |= R1_ERASE_SEQUENCE,
            }
        }
        Reply::short(self.status())
    }

    fn erase_units(&self) -> u64 {
        if self.cfg.is_sd() {
            return 512;
        }
        if self.ext_csd[175] & 1 != 0 {
            u64::from(self.ext_csd[224]) * 524_288
        } else {
            524_288
        }
    }

    fn erase_command(&mut self, argument: u32) -> Reply {
        let (Some(first), Some(end)) = (self.erase.start.take(), self.erase.end.take()) else {
            self.pending_err |= R1_ERASE_SEQUENCE;
            return Reply::short(self.status());
        };
        let unit = self.erase_units();
        let aligned = unit != 0 && first.is_multiple_of(unit) && end.is_multiple_of(unit);
        let valid = if self.cfg.is_sd() {
            argument == 0 || argument == 1 && self.cfg.sd_discard
        } else {
            match argument {
                0 => aligned,
                1 => self.ext_csd[231] & 0x10 != 0,
                3 => self.ext_csd[192] >= 6,
                0x8000_0000 => self.ext_csd[231] & 1 != 0 && aligned,
                0x8000_0001 => self.ext_csd[231] & 0x11 == 0x11,
                0x8000_8000 => self.erase.secure == Some((first, end)),
                _ => false,
            }
        };
        if self.write_protected() {
            self.pending_err |= R1_WP_VIOLATION;
        }
        if !valid {
            self.pending_err |= R1_ERASE_PARAM;
        }
        if self.pending_err != 0 {
            return Reply::short(self.status());
        }
        self.erase.log.push(Erase {
            first,
            end,
            argument,
        });
        if argument == 0x8000_0001 {
            self.erase.secure = Some((first, end));
        } else {
            self.erase.secure = None;
            let erased = if self.cfg.is_sd() || self.ext_csd[181] == 0 {
                0
            } else {
                0xff
            };
            self.storage[first as usize..end as usize].fill(erased);
        }
        self.prg_polls = self.cfg.prg_polls_after_write;
        Reply {
            resp: Resp::Short(self.status()),
            data: DataOp::None,
            busy: self.cfg.write_busy,
        }
    }

    /// Commands common to SD and MMC in transfer state.
    fn common(&mut self, op: u8, arg: u32) -> Option<Reply> {
        match op {
            0 => {
                self.power_off_soft();
                Some(Reply {
                    resp: Resp::None,
                    data: DataOp::None,
                    busy: Duration::ZERO,
                })
            }
            2 if matches!(self.state, State::Ready) => {
                self.state = State::Ident;
                Some(Reply {
                    resp: Resp::Long(self.cid()),
                    data: DataOp::None,
                    busy: Duration::ZERO,
                })
            }
            7 => {
                if self.addressed(arg) && arg >> 16 != 0 {
                    let st = self.status();
                    if matches!(self.state, State::Stby) {
                        self.state = State::Tran;
                    }
                    Some(Reply::short(st))
                } else {
                    if matches!(self.state, State::Tran) {
                        self.state = State::Stby;
                    }
                    Some(Reply {
                        resp: Resp::None,
                        data: DataOp::None,
                        busy: Duration::ZERO,
                    })
                }
            }
            9 if self.addressed(arg) && matches!(self.state, State::Stby) => Some(Reply {
                resp: Resp::Long(self.csd()),
                data: DataOp::None,
                busy: Duration::ZERO,
            }),
            12 if matches!(self.state, State::Data | State::Rcv | State::Tran) => {
                self.state = State::Tran;
                let st = self.status();
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::None,
                    busy: Duration::ZERO,
                })
            }
            13 if self.addressed(arg) => {
                if self.prg_polls > 0 && matches!(self.state, State::Tran) {
                    self.prg_polls -= 1;
                    let st = ((State::Prg as u32) << 9) | core::mem::take(&mut self.pending_err);
                    return Some(Reply::short(st));
                }
                let st = self.status();
                Some(Reply::short(st))
            }
            32 | 33 if self.cfg.is_sd() && matches!(self.state, State::Tran) => {
                Some(self.erase_address(arg, op == 32))
            }
            35 | 36 if !self.cfg.is_sd() && matches!(self.state, State::Tran) => {
                Some(self.erase_address(arg, op == 35))
            }
            38 if matches!(self.state, State::Tran) => Some(self.erase_command(arg)),
            16 if matches!(self.state, State::Tran) => {
                let st = self.status();
                Some(Reply::short(st))
            }
            23 if matches!(self.state, State::Tran) && (!self.cfg.is_sd() || self.cfg.cmd23) => {
                self.partitions.reliable = arg & (1 << 31) != 0;
                self.block_count = Some(arg & 0xffff);
                let st = self.status();
                Some(Reply::short(st))
            }
            17 | 18 | 24 | 25 if self.active_area() == 3 && matches!(self.state, State::Tran) => {
                Some(self.rpmb_command(op, arg))
            }
            17 | 18 if matches!(self.state, State::Tran) => {
                let n = if op == 17 {
                    1
                } else {
                    u64::from(self.block_count.unwrap_or(1))
                };
                let st = self.status();
                let Some(off) = self.data_offset(arg, n) else {
                    let st = self.status();
                    return Some(Reply::short(st));
                };
                self.block_count = None;
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Read(off),
                    busy: Duration::ZERO,
                })
            }
            24 | 25 if matches!(self.state, State::Tran) => {
                let n = if op == 24 {
                    1
                } else {
                    u64::from(self.block_count.unwrap_or(1))
                };
                if (self.cfg.write_protect || self.cfg.csd_protect) && self.cfg.is_sd() {
                    self.pending_err |= R1_WP_VIOLATION;
                    let st = self.status();
                    return Some(Reply::short(st));
                }
                let st = self.status();
                let Some(off) = self.data_offset(arg, n) else {
                    let st = self.status();
                    return Some(Reply::short(st));
                };
                self.block_count = None;
                self.prg_polls = self.cfg.prg_polls_after_write;
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Write(off),
                    busy: self.cfg.write_busy,
                })
            }
            _ => self.illegal(),
        }
    }

    /// Current SD group selections (groups 1 through 4).
    #[must_use]
    pub const fn functions(&self) -> [u8; 4] {
        self.functions
    }

    /// The SD card accepted CMD11 and released `DAT[3:0]` at 1.8 V.
    #[must_use]
    pub const fn low_voltage(&self) -> bool {
        self.low
    }

    pub(super) const fn cfg_width_ok(&self, lines: u8) -> bool {
        self.cfg.is_sd() || lines <= self.cfg.mmc_wired_lines
    }

    pub(super) fn clock_restarted(&mut self) {
        if self.switching {
            self.low = true;
            self.switching = false;
        }
    }

    fn tuning(&mut self) -> Option<Reply> {
        let pattern = match self.width {
            4 => &sdhci::wire::tuning::FOUR[..],
            8 => &sdhci::wire::tuning::EIGHT[..],
            _ => return self.illegal(),
        };
        let mut block: Vec<u8> = pattern.iter().flat_map(|v| v.to_le_bytes()).collect();
        if self.bad_sample {
            block[3] ^= 0x10;
        }
        Some(Reply {
            resp: Resp::Short(self.status()),
            data: DataOp::Send(block),
            busy: Duration::ZERO,
        })
    }

    fn power_off_soft(&mut self) {
        let keep_ext = self.ext_csd;
        let sd = self.cfg.is_sd();
        let low = self.low;
        self.power_off();
        // Only a power cycle returns to 3.3 V signalling.
        self.low = low;
        if !sd {
            // CMD0 does not clear the EXT_CSD's persistent bytes.
            self.ext_csd[179] = keep_ext[179];
        }
    }

    // `None`: not an application command this card knows; `Some(None)`: no
    // response; `Some(Some(r))`: answered.
    #[allow(clippy::option_option)]
    fn sd_app(&mut self, op: u8, arg: u32) -> Option<Option<Reply>> {
        Some(match op {
            41 if matches!(self.state, State::Idle | State::Ready) => {
                let win = arg & OCR_VOLTAGES;
                if arg & 0x00ff_ff80 != 0 && win == 0 {
                    self.state = State::Inactive;
                    return Some(None);
                }
                let mut ocr = OCR_VOLTAGES;
                if win != 0 {
                    self.hcs = arg & OCR_CCS != 0;
                    self.op_cond_seen += 1;
                    if self.op_cond_seen > self.cfg.op_cond_polls {
                        ocr |= OCR_BUSY;
                        if matches!(self.cfg.kind, CardType::Sdhc) && self.hcs {
                            ocr |= OCR_CCS;
                            self.s18a = arg & (1 << 24) != 0 && self.cfg.sd_modes != 0 && !self.low;
                            if self.s18a {
                                ocr |= 1 << 24;
                            }
                        }
                        self.state = State::Ready;
                    }
                }
                if matches!(self.cfg.kind, CardType::Sdhc) && !self.hcs && ocr & OCR_BUSY != 0 {
                    // An SDHC card never powers up for a host without HCS.
                    ocr &= !OCR_BUSY;
                    self.state = State::Idle;
                }
                Some(Reply::short(ocr))
            }
            6 if matches!(self.state, State::Tran) => {
                match arg & 3 {
                    0 => self.width = 1,
                    2 => self.width = 4,
                    _ => self.pending_err |= R1_ILLEGAL_COMMAND,
                }
                let st = self.status() | R1_APP_CMD;
                Some(Reply::short(st))
            }
            13 if matches!(self.state, State::Tran) => {
                let st = self.status() | R1_APP_CMD;
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Send(self.ssr().to_vec()),
                    busy: Duration::ZERO,
                })
            }
            51 if matches!(self.state, State::Tran) => {
                let st = self.status() | R1_APP_CMD;
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Send(self.scr().to_vec()),
                    busy: Duration::ZERO,
                })
            }
            _ => return None,
        })
    }

    fn sd(&mut self, op: u8, arg: u32) -> Option<Reply> {
        match op {
            11 if self.state == State::Ready && self.s18a => {
                self.switching = true;
                Some(Reply::short(self.status()))
            }
            19 if self.state == State::Tran && self.low && matches!(self.functions[0], 2 | 3) => {
                self.tuning()
            }
            8 if matches!(self.state, State::Idle) => {
                if !self.cfg.if_cond {
                    return self.illegal();
                }
                // R7: voltage accepted + check pattern echoed.
                Some(Reply::short(arg & 0xfff))
            }
            55 => {
                if self.rca != 0 && !self.addressed(arg) {
                    return None;
                }
                self.app = true;
                let st = self.status();
                Some(Reply::short(st | R1_APP_CMD))
            }
            3 if matches!(self.state, State::Ident | State::Stby) => {
                self.rca = 0xb368;
                self.state = State::Stby;
                let st = self.status();
                // R6: RCA, then status bits 23, 22, 19, 12:0.
                let bits = (st & 0x1fff) | ((st >> 8) & (3 << 14)) | ((st >> 6) & (1 << 13));
                Some(Reply::short((u32::from(self.rca) << 16) | bits))
            }
            6 if matches!(self.state, State::Tran) && self.cfg.if_cond => {
                let mut selected = self.functions;
                let caps = [
                    self.access_modes(),
                    1,
                    self.cfg.sd_drivers,
                    self.cfg.sd_current,
                ];
                for (i, v) in selected.iter_mut().enumerate() {
                    let want = ((arg >> (i * 4)) & 15) as u8;
                    if want == 15 {
                        continue;
                    }
                    if want >= 8
                        || caps[i] & (1 << want) == 0
                        || (i == 0 && want > 1 && (!self.low || self.width != 4))
                    {
                        *v = 15;
                    } else {
                        *v = want;
                        if arg >> 31 != 0 {
                            self.functions[i] = want;
                        }
                    }
                }
                self.hs = self.functions[0] != 0;
                let st = self.status();
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Send(self.switch_status(selected).to_vec()),
                    busy: Duration::ZERO,
                })
            }
            1 => self.illegal(),
            _ => self.common(op, arg),
        }
    }

    fn mmc(&mut self, op: u8, arg: u32) -> Option<Reply> {
        match op {
            17 | 18 | 24 | 25 if self.ext_csd[15] != 0 => self.illegal(),
            5 if self.cfg.mmc_rev >= 3 && self.addressed(arg) && arg.trailing_zeros() >= 15 => {
                let next = match (self.state, arg & (1 << 15) != 0) {
                    (State::Stby, true) => State::Sleep,
                    (State::Sleep, false) => State::Stby,
                    _ => return None,
                };
                let st = self.status();
                self.state = next;
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::None,
                    busy: self.cfg.switch_busy,
                })
            }
            21 if self.state == State::Tran && self.ext_csd[185] & 15 == 2 => self.tuning(),
            48 if self.state == State::Tran && self.ext_csd[15] == 1 => {
                Some(Reply::short(self.status()))
            }
            1 if matches!(self.state, State::Idle | State::Ready) => {
                let mut ocr = OCR_VOLTAGES | 0x80;
                if arg != 0 {
                    if arg & OCR_VOLTAGES == 0 {
                        self.state = State::Inactive;
                        return None;
                    }
                    self.op_cond_seen += 1;
                    if self.op_cond_seen > self.cfg.op_cond_polls {
                        ocr |= OCR_BUSY;
                        self.state = State::Ready;
                    }
                }
                if self.block_addressed() {
                    ocr |= OCR_CCS;
                }
                Some(Reply::short(ocr))
            }
            3 if matches!(self.state, State::Ident) => {
                self.rca = (arg >> 16) as u16;
                self.state = State::Stby;
                let st = self.status();
                Some(Reply::short(st))
            }
            8 if matches!(self.state, State::Tran) => {
                let st = self.status();
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::Send(self.ext_csd.to_vec()),
                    busy: Duration::ZERO,
                })
            }
            6 if matches!(self.state, State::Tran) => {
                let st = self.status();
                let mode = (arg >> 24) & 3;
                let index = ((arg >> 16) & 0xff) as usize;
                let value = ((arg >> 8) & 0xff) as u8;
                let writable = matches!(
                    index,
                    15 | 32 | 33 | 34 | 113 | 161 | 175 | 179 | 183 | 185 | 187
                );
                if mode != 3 || !writable {
                    self.pending_err |= R1_SWITCH_ERROR;
                } else {
                    match index {
                        179 => self.select_partition(value),
                        32 => {} // FLUSH_CACHE: self-clearing
                        34 if (2..=3).contains(&value) && self.ext_csd[34] == 1 => {
                            self.ext_csd[34] = value;
                            self.state = State::Inactive;
                        }
                        34 if value != 1 => self.pending_err |= R1_SWITCH_ERROR,
                        15 if self.cfg.mmc_cmdq_depth < 3 || value > 1 => {
                            self.pending_err |= R1_SWITCH_ERROR;
                        }
                        183 if value & 0x80 != 0 && (!self.cfg.mmc_strobe || value & 15 != 6) => {
                            self.pending_err |= R1_SWITCH_ERROR;
                        }
                        183 if value & 4 != 0
                            && (self.ext_csd[196] & 0xcc == 0 || self.ext_csd[185] & 15 != 1) =>
                        {
                            self.pending_err |= R1_SWITCH_ERROR;
                        }
                        183 => {
                            self.width = match value & 0xf {
                                0 => 1,
                                1 | 5 => 4,
                                2 | 6 => 8,
                                _ => {
                                    self.pending_err |= R1_SWITCH_ERROR;
                                    self.width
                                }
                            };
                            self.ext_csd[183] = value;
                        }
                        175 if self.cfg.reject_group_def || value > 1 => {
                            self.pending_err |= R1_SWITCH_ERROR;
                        }
                        185 if !self.timing_valid(value & 15) => {
                            self.pending_err |= R1_SWITCH_ERROR;
                        }
                        33 if self.cfg.mmc_cache_kib == 0 => self.pending_err |= R1_SWITCH_ERROR,
                        161 if !self.cfg.mmc_hpi => self.pending_err |= R1_SWITCH_ERROR,
                        _ => self.ext_csd[index] = value,
                    }
                }
                Some(Reply {
                    resp: Resp::Short(st),
                    data: DataOp::None,
                    busy: self.cfg.switch_busy,
                })
            }
            55 | 41 => self.illegal(),
            _ => self.common(op, arg),
        }
    }

    // --- register images ---

    fn cid(&self) -> u128 {
        let mut v = 0u128;
        if self.cfg.is_sd() {
            put(&mut v, 120, 8, 0x03); // MID
            put(&mut v, 104, 16, u128::from(u16::from_be_bytes(*b"SD")));
            for (i, &c) in b"PURE5".iter().enumerate() {
                put(&mut v, 96 - 8 * i as u32, 8, u128::from(c));
            }
            put(&mut v, 56, 8, 0x10); // PRV 1.0
            put(
                &mut v,
                24,
                32,
                u128::from(self.serial.unwrap_or(0x1234_5678)),
            );
            put(&mut v, 12, 8, 24); // 2024
            put(&mut v, 8, 4, 6);
        } else {
            put(&mut v, 120, 8, 0x15);
            put(&mut v, 112, 2, 1); // CBX: BGA
            put(&mut v, 104, 8, 0x01);
            for (i, &c) in b"PURE66".iter().enumerate() {
                put(&mut v, 96 - 8 * i as u32, 8, u128::from(c));
            }
            put(&mut v, 48, 8, 0x10);
            put(
                &mut v,
                16,
                32,
                u128::from(self.serial.unwrap_or(0x0bad_cafe)),
            );
            put(&mut v, 12, 4, 6);
            put(&mut v, 8, 4, 11); // 2013 + 11 = 2024 with EXT_CSD rev > 4
        }
        seal(v)
    }

    const fn tran_speed() -> u8 {
        // TRAN_SPEED: 25 MHz (SD: 0x32) or 26 MHz (MMC: 0x32) both encode as
        // mantissa 6 (2.5 / 2.6) x 10 MHz.
        0x32
    }

    fn csd(&self) -> u128 {
        let mut v = 0u128;
        let ccc: u128 = 0x5b5;
        put(&mut v, 12, 1, u128::from(self.cfg.csd_protect));
        match self.cfg.kind {
            CardType::Sdhc => {
                put(&mut v, 126, 2, 1);
                put(&mut v, 112, 8, 0x0e); // TAAC 1 ms
                put(&mut v, 96, 8, u128::from(Self::tran_speed()));
                put(&mut v, 84, 12, ccc);
                put(&mut v, 80, 4, 9);
                put(&mut v, 48, 22, u128::from(self.cfg.sectors / 1024 - 1));
                put(&mut v, 46, 1, 1);
                put(&mut v, 39, 7, 0x7f);
                put(&mut v, 26, 3, 2);
                put(&mut v, 22, 4, 9);
            }
            CardType::Sdsc | CardType::Mmc => {
                let mmc = matches!(self.cfg.kind, CardType::Mmc);
                put(&mut v, 126, 2, if mmc { 3 } else { 0 });
                if mmc {
                    put(&mut v, 122, 4, 4); // SPEC_VERS 4: EXT_CSD
                }
                put(&mut v, 112, 8, 0x26); // TAAC 1.5 ms
                put(&mut v, 104, 8, 0);
                put(&mut v, 96, 8, u128::from(Self::tran_speed()));
                put(&mut v, 84, 12, ccc);
                put(&mut v, 80, 4, 9);
                let (c_size, mult) = if mmc && self.block_addressed() {
                    (0xfff, 7)
                } else {
                    small_geometry(self.cfg.sectors)
                };
                put(&mut v, 62, 12, c_size);
                put(&mut v, 47, 3, mult);
                if mmc {
                    put(&mut v, 42, 5, 31); // ERASE_GRP_SIZE
                    put(&mut v, 37, 5, 31); // ERASE_GRP_MULT
                } else {
                    put(&mut v, 46, 1, 1);
                    put(&mut v, 39, 7, 0x7f);
                }
                put(&mut v, 26, 3, if mmc { 3 } else { 2 });
                put(&mut v, 22, 4, 9);
            }
        }
        seal(v)
    }

    fn scr(&self) -> [u8; 8] {
        let mut v: u64 = 0;
        let mut set = |start: u32, size: u32, val: u64| {
            let m = (1u64 << size) - 1;
            v = (v & !(m << start)) | ((val & m) << start);
        };
        set(60, 4, 0); // SCR_STRUCTURE
        if self.cfg.if_cond {
            set(56, 4, 2); // SD_SPEC 2.00
            set(47, 1, 1); // SD_SPEC3
            if self.cfg.sd_discard {
                set(42, 1, 1);
                set(38, 4, 1);
            }
        } else {
            set(56, 4, 0); // SD_SPEC 1.0x
        }
        set(52, 3, 2);
        set(48, 4, 0b0101); // 1 and 4 bit
        if self.cfg.cmd23 && self.cfg.if_cond {
            set(33, 1, 1);
        }
        v.to_be_bytes()
    }

    fn ssr(&self) -> [u8; 64] {
        let mut b = [0u8; 64];
        // DAT_BUS_WIDTH (511:510): 0 = 1 bit, 2 = 4 bit.
        b[0] = if self.width == 4 { 0x80 } else { 0 };
        b[8] = 4; // SPEED_CLASS 10
        b[10] = 0x90; // AU_SIZE 9: 4 MiB
        b[11] = 0x00;
        b[12] = 0x10; // ERASE_SIZE 16 AUs
        if self.cfg.sd_discard {
            b[24] |= 2;
        }
        b[13] = (5 << 2) | 1; // ERASE_TIMEOUT 5 s, ERASE_OFFSET 1 s
        b
    }

    fn access_modes(&self) -> u8 {
        // SDR50, SDR104 and DDR50 are hidden while signalling at 3.3 V.
        let uhs = self.cfg.sd_modes & if self.low { 0x1f } else { 3 };
        (if self.cfg.high_speed { 3 } else { 1 }) | uhs
    }
    fn timing_valid(&self, value: u8) -> bool {
        match value {
            0 => true,
            1 => self.cfg.high_speed,
            2 => self.ext_csd[196] & 0x30 != 0 && matches!(self.ext_csd[183], 1 | 2),
            3 => {
                self.ext_csd[196] & 0xc0 != 0
                    && self.ext_csd[183] & 15 == 6
                    && self.ext_csd[185] & 15 == 1
            }
            _ => false,
        }
    }
    fn switch_status(&self, selected: [u8; 4]) -> [u8; 64] {
        let mut b = [0u8; 64];
        b[0..2].copy_from_slice(&200u16.to_be_bytes()); // max current
        // groups 6..2 support only function 0 (default)
        for g in 0..5 {
            b[2 + 2 * g + 1] = 0x01;
        }
        b[12] = 0x80; // group 1: bit 15 (vendor) per spec
        b[13] = self.access_modes();
        b[9] = self.cfg.sd_drivers;
        b[7] = self.cfg.sd_current;
        b[16] = selected[0] | selected[1] << 4;
        b[15] = selected[2] | selected[3] << 4;
        b[17] = 1; // data structure version
        b
    }

    fn build_ext_csd(&self) -> [u8; 512] {
        let mut e = [0u8; 512];
        if self.cfg.is_sd() {
            return e;
        }
        e[192] = self.cfg.mmc_rev; // EXT_CSD_REV
        e[194] = 2; // STRUCTURE
        e[196] = (if self.cfg.high_speed { 3 } else { 0 }) | self.cfg.mmc_modes;
        e[184] = u8::from(self.cfg.mmc_strobe);
        if self.cfg.mmc_modes != 0 {
            e[200..204].copy_from_slice(&[0x21, 0x11, 0x32, 0x21]);
            e[236..240].copy_from_slice(&[0x54, 0x65, 0x43, 0x54]);
            e[253] = 0x76;
        }
        if self.cfg.mmc_cmdq_depth > 0 {
            e[307] = self.cfg.mmc_cmdq_depth.min(32) - 1;
            e[308] = 1;
        }
        let sec = u32::try_from(self.cfg.sectors).unwrap_or(u32::MAX);
        e[212..216].copy_from_slice(&sec.to_le_bytes());
        e[248] = 10; // GENERIC_CMD6_TIME: 100 ms
        e[199] = 10; // PARTITION_SWITCH_TIME
        e[179] = self.cfg.mmc_part_config;
        e[226] = self.cfg.mmc_boot_mult;
        e[168] = self.cfg.mmc_rpmb_mult;
        e[166] = u8::from(self.cfg.mmc_enhanced_rpmb) << 4;
        for (index, mult) in self.cfg.mmc_gp_mult.iter().enumerate() {
            if *mult != 0 {
                e[155] = 1;
            }
            e[143 + index * 3] = *mult;
        }
        e[217] = 0x11; // S_A_TIMEOUT
        e[221] = 1;
        e[223] = 1; // ERASE_TIMEOUT_MULT
        e[224] = self.cfg.mmc_erase_units; // HC_ERASE_GRP_SIZE
        e[229] = 1;
        e[230] = 1;
        e[231] = 0x55; // SEC_FEATURE_SUPPORT
        e[232] = 1; // TRIM_MULT
        e[247] = 10;
        e[249..253].copy_from_slice(&self.cfg.mmc_cache_kib.to_le_bytes());
        e[503] = u8::from(self.cfg.mmc_hpi); // HPI_FEATURES
        e[160] = 0x01; // PARTITION_SUPPORT
        e
    }

    // --- data ---

    /// Read `len` bytes of storage at `off`.
    #[must_use]
    pub fn read(&self, off: u64, len: usize) -> Vec<u8> {
        if self.active_area() != 0 {
            return self.read_area(off, len);
        }
        let o = off as usize;
        let end = (o + len).min(self.storage.len());
        let mut v = self.storage[o.min(end)..end].to_vec();
        v.resize(len, 0);
        v
    }
    /// Write `bytes` into storage at `off` (clipped at the end).
    pub fn write(&mut self, off: u64, bytes: &[u8]) {
        if self.active_area() != 0 {
            return self.write_area(off, bytes);
        }
        let o = off as usize;
        let end = (o + bytes.len()).min(self.storage.len());
        if o < end {
            self.storage[o..end].copy_from_slice(&bytes[..end - o]);
        }
    }
}

/// `C_SIZE` and `C_SIZE_MULT` for a byte-addressed card of `sectors`
/// (`READ_BL_LEN` 9): the smallest multiplier whose `C_SIZE` fits.
fn small_geometry(sectors: u64) -> (u128, u128) {
    for mult in 0..8u32 {
        let unit = 1u64 << (mult + 2);
        let c = sectors / unit;
        if c <= 4096 && c > 0 {
            return (u128::from(c - 1), u128::from(mult));
        }
    }
    (4095, 7)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sdhci::wire::{Cid, Csd, ExtCsd, Scr, SwitchStatus};

    fn words(v: u128) -> [u32; 4] {
        [
            (v >> 96) as u32,
            (v >> 64) as u32,
            (v >> 32) as u32,
            v as u32,
        ]
    }

    #[test]
    fn images_decode_with_the_drivers_codecs() {
        let c = Card::new(CardConfig::sdhc(1 << 16));
        let csd = Csd::decode_sd(&words(c.csd()), false).unwrap();
        assert_eq!(csd.sectors(), 1 << 16);
        assert!(csd.blockaddr);
        let cid = Cid::decode_sd(&words(c.cid()));
        assert_eq!(cid.name(), "PURE5");
        let scr = Scr::decode(&c.scr()).unwrap();
        assert!(scr.wide_bus() && scr.sda_spec3);
        let ss = c.switch_status([0; 4]);
        assert_eq!(SwitchStatus(&ss).bus_speed_support() & 2, 2);

        let v1 = Card::new(CardConfig::sdsc_v1(2048));
        let csd = Csd::decode_sd(&words(v1.csd()), false).unwrap();
        assert_eq!(csd.sectors(), 2048);

        let m = Card::new(CardConfig::mmc(1 << 15));
        let csd = Csd::decode_mmc(&words(m.csd())).unwrap();
        assert_eq!(csd.structure, 3);
        let cid = Cid::decode_mmc(&words(m.cid()), csd.mmca_vsn).unwrap();
        assert_eq!(cid.name(), "PURE66");
        let e = ExtCsd::decode(m.ext_csd(), csd.structure, true, true).unwrap();
        assert_eq!(u64::from(e.sectors), 1 << 15);
        assert!(e.hpi && e.cache_size_kib == 512);
    }

    #[test]
    fn crc7_matches_the_spec_example() {
        // CMD0 with argument 0: 0x40 00 00 00 00 -> CRC7 0x4a.
        assert_eq!(crc7(&[0x40, 0, 0, 0, 0]), 0x4a);
    }
}
