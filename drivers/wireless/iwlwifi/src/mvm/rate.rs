//! Rates: how the firmware writes them (`fw/api/rs.h`, the first version
//! of `rate_n_flags`), and the rate scaling the host does for a station
//! before 9000 (`mvm/rs.c`), for legacy and 20 MHz HT rates.
//!
//! The firmware sends a frame by a table of sixteen rates
//! ([`LinkQuality`]), one step down for every retry, and says with each
//! answer how many tries it took. [`Scaler`] turns these answers into the
//! next table: within a *column* (a mode, antenna and guard interval) it
//! moves the first rate up and down by the throughput measured against the
//! throughput expected, and after enough frames it tries the columns next
//! to it.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Scaler::new`] | `rs_drv_rate_init()`, `rs_ht_init()`, `rs_get_initial_rate()` |
//! | [`Scaler::sent`] | `__iwl_mvm_rs_tx_status()`, `_rs_collect_tx_data()` |
//! | `Scaler::perform` | `rs_rate_scale_perform()`, `rs_get_rate_action()`, `rs_stay_in_table()` |
//! | `Scaler::next_column`, `Scaler::switch` | `rs_get_next_column()`, `rs_switch_to_column()`, `rs_get_best_rate()` |
//! | `Scaler::table` | `rs_fill_lq_cmd()`, `rs_build_rates_table()` |
//!
//! Not here: 40 and 80 MHz, VHT, beamforming, power reduction
//! (`rs_tpc_perform()`), and starting aggregation (`rs_tl_turn_on_agg()`).

use core::time::Duration;

use hw::Instant;

use super::cmd::Writer;

/// `IWL_RATE_COUNT`: the rates, CCK first: 1, 2, 5.5, 11, then 6, 9, 12,
/// 18, 24, 36, 48, 54 Mbit/s and MCS 7 to 9. An HT rate has the place of
/// the legacy rate one below it in the OFDM list: MCS 0 is 4, MCS 1 is 6.
pub const RATES: usize = 15;
/// `IWL_FIRST_OFDM_RATE`.
pub const FIRST_OFDM: u8 = 4;
/// `LQ_MAX_RETRY_NUM`.
pub const RETRIES: usize = 16;

/// `IWL_RATE_*M_PLCP`, by rate index.
const PLCP: [u8; 12] = [10, 20, 55, 110, 13, 15, 5, 7, 9, 11, 1, 3];
/// `RATE_MCS_CCK_MSK_V1`.
const CCK: u32 = 1 << 9;
/// `RATE_MCS_HT_MSK_V1`.
const HT: u32 = 1 << 8;
/// `RATE_MCS_SGI_MSK_V1`.
const SGI: u32 = 1 << 13;
/// `RATE_MCS_ANT_POS`.
const ANT: u32 = 14;
/// `RATE_MCS_STBC_MSK`.
const STBC: u32 = 1 << 17;
/// `RATE_MCS_VHT_MSK_V1`.
const VHT: u32 = 1 << 26;
/// `RATE_MCS_LDPC_MSK_V1`.
const LDPC: u32 = 1 << 27;
/// `RATE_MCS_RTS_REQUIRED_MSK`.
const RTS: u32 = 1 << 30;

/// `ANT_A`.
pub const ANT_A: u8 = 1;
/// `ANT_B`.
pub const ANT_B: u8 = 2;

/// `first_antenna()`.
#[must_use]
pub const fn first_antenna(valid: u8) -> u8 {
    valid & valid.wrapping_neg()
}

/// The `rate_n_flags` of legacy rate `index` on antennas `ant`
/// (`iwl_mvm_get_tx_rate_n_flags()` for a frame outside the table).
#[must_use]
pub fn legacy(index: u8, ant: u8) -> u32 {
    let plcp = PLCP.get(usize::from(index)).copied().unwrap_or(PLCP[4]);
    let cck = if index < FIRST_OFDM { CCK } else { 0 };
    u32::from(plcp) | cck | (u32::from(ant) << ANT)
}

/// Rates as bits: a set of legacy rates given in units of 500 kbit/s, as
/// 802.11's elements list them (the basic-rate bit is ignored).
#[must_use]
pub fn legacy_mask(rates: impl IntoIterator<Item = u8>) -> u16 {
    const UNITS: [u8; 12] = [2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108];
    rates.into_iter().fold(0, |m, r| {
        UNITS
            .iter()
            .position(|u| *u == r & 0x7f)
            .map_or(m, |i| m | 1 << i)
    })
}

/// What a received frame's `rate_n_flags` says, in 100 kbit/s; 0 for one
/// this decoder does not know.
#[must_use]
pub fn speed(flags: u32) -> u32 {
    // 20 MHz, one stream, long guard interval.
    const MCS: [u32; 10] = [65, 130, 195, 260, 390, 520, 585, 650, 780, 866];
    const LEGACY: [u32; 12] = [10, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540];
    if flags & (HT | VHT) == 0 {
        return PLCP
            .iter()
            .position(|p| u32::from(*p) == flags & 0xff)
            .map_or(0, |i| LEGACY[i]);
    }
    let (mcs, streams) = if flags & HT != 0 {
        (flags & 7, ((flags >> 3) & 3) + 1)
    } else {
        (flags & 0xf, ((flags >> 4) & 3) + 1)
    };
    let one = MCS.get(mcs as usize).copied().unwrap_or(0);
    // 40, 80, 160 MHz: 108, 234, 468 data carriers for 52.
    let wide = match (flags >> 11) & 3 {
        0 => one,
        1 => one * 108 / 52,
        2 => one * 234 / 52,
        _ => one * 468 / 52,
    };
    let short = if flags & SGI != 0 {
        wide * 10 / 9
    } else {
        wide
    };
    short * streams
}

/// The rate index in `flags` (`rs_rate_from_ucode_rate()`).
fn index(flags: u32, high_band: bool) -> Option<u8> {
    if flags & VHT != 0 {
        return None;
    }
    if flags & HT != 0 {
        return Some(match (flags & 7) as u8 {
            0 => FIRST_OFDM,
            m => m + 5,
        });
    }
    let first = if high_band { FIRST_OFDM } else { 0 };
    (first..12).find(|i| u32::from(PLCP[usize::from(*i)]) == flags & 0xff)
}

/// A rate's family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Legacy,
    Siso,
    Mimo,
}

/// `struct rs_rate`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Rate {
    mode: Mode,
    index: u8,
    ant: u8,
    sgi: bool,
    ldpc: bool,
    stbc: bool,
}

impl Rate {
    /// `ucode_rate_from_rs_rate()`.
    fn flags(self) -> u32 {
        if self.mode == Mode::Legacy {
            return legacy(self.index, self.ant);
        }
        let mcs = match self.index {
            4 | 5 => 0,
            i => u32::from(i) - 5,
        };
        let mut f = (u32::from(self.ant) << ANT) | RTS | HT | mcs;
        if self.mode == Mode::Mimo {
            f |= 1 << 3;
        } else if self.stbc {
            // "To enable STBC we need to set both a flag and ANT_AB".
            f |= (3 << ANT) | STBC;
        }
        if self.sgi {
            f |= SGI;
        }
        if self.ldpc {
            f |= LDPC;
        }
        f
    }

    /// `rs_rate_column_match()`.
    fn same_column(self, of: Self) -> bool {
        self.mode == of.mode
            && self.sgi == of.sgi
            && ((self.mode == Mode::Siso && self.stbc) || self.ant == of.ant)
    }
}

/// A column (`struct rs_tx_column`).
struct Column {
    mode: Mode,
    ant: u8,
    sgi: bool,
    /// The columns to try after it.
    next: &'static [u8],
}

// enum rs_column
const LEGACY_A: u8 = 0;
const LEGACY_B: u8 = 1;
const SISO_A: u8 = 2;
const SISO_B: u8 = 3;
const SISO_A_SGI: u8 = 4;
const SISO_B_SGI: u8 = 5;
const MIMO2: u8 = 6;
const MIMO2_SGI: u8 = 7;

/// `rs_tx_columns[]`.
static COLUMNS: [Column; 8] = [
    Column {
        mode: Mode::Legacy,
        ant: 1,
        sgi: false,
        next: &[LEGACY_B, SISO_A, MIMO2],
    },
    Column {
        mode: Mode::Legacy,
        ant: 2,
        sgi: false,
        next: &[LEGACY_A, SISO_B, MIMO2],
    },
    Column {
        mode: Mode::Siso,
        ant: 1,
        sgi: false,
        next: &[SISO_B, MIMO2, SISO_A_SGI, LEGACY_A, LEGACY_B],
    },
    Column {
        mode: Mode::Siso,
        ant: 2,
        sgi: false,
        next: &[SISO_A, MIMO2, SISO_B_SGI, LEGACY_A, LEGACY_B],
    },
    Column {
        mode: Mode::Siso,
        ant: 1,
        sgi: true,
        next: &[SISO_B_SGI, MIMO2_SGI, SISO_A, LEGACY_A, LEGACY_B],
    },
    Column {
        mode: Mode::Siso,
        ant: 2,
        sgi: true,
        next: &[SISO_A_SGI, MIMO2_SGI, SISO_B, LEGACY_A, LEGACY_B],
    },
    Column {
        mode: Mode::Mimo,
        ant: 3,
        sgi: false,
        next: &[SISO_A, MIMO2_SGI, LEGACY_A, LEGACY_B],
    },
    Column {
        mode: Mode::Mimo,
        ant: 3,
        sgi: true,
        next: &[SISO_A_SGI, MIMO2, LEGACY_A, LEGACY_B],
    },
];

impl Column {
    /// The throughput to expect without aggregation, by rate index
    /// (`rs_get_expected_tpt_table()`).
    const fn expected(&self) -> &'static [u16; RATES] {
        static LEGACY: [u16; RATES] = [7, 13, 35, 58, 40, 57, 72, 98, 121, 154, 177, 186, 0, 0, 0];
        static SISO: [[u16; RATES]; 2] = [
            [0, 0, 0, 0, 42, 0, 76, 102, 124, 159, 183, 193, 202, 216, 0],
            [0, 0, 0, 0, 46, 0, 82, 110, 132, 168, 192, 202, 210, 225, 0],
        ];
        static MIMO: [[u16; RATES]; 2] = [
            [0, 0, 0, 0, 74, 0, 123, 155, 179, 213, 235, 243, 250, 261, 0],
            [0, 0, 0, 0, 81, 0, 131, 164, 187, 221, 242, 250, 256, 267, 0],
        ];
        match self.mode {
            Mode::Legacy => &LEGACY,
            Mode::Siso => &SISO[self.sgi as usize],
            Mode::Mimo => &MIMO[self.sgi as usize],
        }
    }
}

/// `IWL_MVM_RS_*`, `mvm/constants.h`.
const WINDOW: u32 = 62;
const MIN_FAILURE: u32 = 3;
const MIN_SUCCESS: u32 = 8;
const STAY_IN_COLUMN: Duration = Duration::from_secs(5);
const IDLE: Duration = Duration::from_secs(5);
const MISSED_RATE_MAX: u32 = 15;
/// `RS_PERCENT(IWL_MVM_RS_SR_FORCE_DECREASE)`.
const FORCE_DECREASE: u32 = 128 * 15;
/// `RS_PERCENT(IWL_MVM_RS_SR_NO_DECREASE)`.
const NO_DECREASE: u32 = 128 * 85;

/// `struct iwl_rate_scale_data`: the last 62 tries at a rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Window {
    data: u64,
    success: u32,
    count: u32,
    /// Success in percent times 128; meaningless with no count.
    ratio: u32,
    /// Measured throughput times 100, once there is enough history.
    tpt: Option<u32>,
}

impl Window {
    fn add(&mut self, good: bool, expected: u16) {
        const OLDEST: u64 = 1 << (WINDOW - 1);
        if self.count >= WINDOW {
            self.count = WINDOW - 1;
            if self.data & OLDEST != 0 {
                self.data &= !OLDEST;
                self.success -= 1;
            }
        }
        self.count += 1;
        self.data <<= 1;
        if good {
            self.success += 1;
            self.data |= 1;
        }
        self.ratio = 128 * 100 * self.success / self.count;
        self.tpt = self
            .enough()
            .then(|| (self.ratio * u32::from(expected) + 64) / 128);
    }
    const fn enough(&self) -> bool {
        self.count - self.success >= MIN_FAILURE || self.success >= MIN_SUCCESS
    }
}

/// `struct iwl_scale_tbl_info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Table {
    rate: Rate,
    column: u8,
    win: [Window; RATES],
}

/// `enum rs_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Searching,
    Ended,
    Stay,
}

/// What the scaler needs to know of the station and the radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// On 5 GHz.
    pub high_band: bool,
    /// The legacy rates it takes, as [`legacy_mask`] gives them.
    pub legacy: u16,
    /// The HT rates it takes: one byte a stream, 0 without HT.
    pub mcs: [u8; 2],
    /// It takes the short guard interval on 20 MHz.
    pub sgi: bool,
    /// It and we can LDPC.
    pub ldpc: bool,
    /// It receives STBC.
    pub stbc: bool,
    /// Our antennas (`iwl_mvm_get_valid_tx_ant()`).
    pub antennas: u8,
    /// The firmware decides about STBC by `ss_params`
    /// (`IWL_UCODE_TLV_API_LQ_SS_PARAMS`).
    pub ss_params: bool,
}

/// What Bluetooth next to us leaves (`mvm/coex.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Coex {
    /// Two streams are allowed (`iwl_mvm_bt_coex_is_mimo_allowed()`).
    pub mimo: bool,
    /// The antennas free of it (`iwl_mvm_bt_coex_is_ant_avail()`).
    pub antennas: u8,
    /// `iwl_mvm_coex_agg_time_limit()`.
    pub time_limit: u16,
}

impl Coex {
    /// Bluetooth is quiet.
    pub const FREE: Self = Self {
        mimo: true,
        antennas: 3,
        time_limit: 4000,
    };
}

/// `struct iwl_lq_cmd`: the table the firmware sends by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkQuality {
    color: u8,
    mimo_delim: u8,
    single_antenna: u8,
    time_limit: u16,
    ss_params: u32,
    /// `rs_table`.
    pub rates: [u32; RETRIES],
}

impl LinkQuality {
    /// `sizeof(struct iwl_lq_cmd)`.
    pub const SIZE: usize = 88;

    /// The command for station `sta`.
    #[must_use]
    pub fn encode(&self, sta: u8) -> [u8; Self::SIZE] {
        const ANT_AB: u8 = 3;
        const AGG_DISABLE_START: u8 = 3;
        const LINK_QUAL_AGG_FRAME_LIMIT_DEF: u8 = 63;
        let mut c = Writer::<{ Self::SIZE }>::default()
            .u8(sta)
            .u8(0)
            .u16(0)
            .u8(self.color << 1)
            .u8(self.mimo_delim)
            .u8(self.single_antenna)
            .u8(ANT_AB)
            .u32(0)
            .u16(self.time_limit)
            .u8(AGG_DISABLE_START)
            .u8(LINK_QUAL_AGG_FRAME_LIMIT_DEF)
            .u32(0);
        for r in self.rates {
            c = c.u32(r);
        }
        c.u32(self.ss_params).done()
    }
}

/// How one frame went.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sent {
    /// It was acknowledged.
    pub good: bool,
    /// The tries it took beyond the first.
    pub retries: u8,
    /// The color of the table it was sent by.
    pub color: u8,
    /// `initial_rate`: for a single frame the rate of its last try.
    pub rate: u32,
}

/// The rate scaling of one station (`struct iwl_lq_sta`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scaler {
    peer: Peer,
    /// The rates by [`Mode`].
    rates: [u16; 3],
    tables: [Table; 2],
    active: usize,
    /// The other table is being tried (`search_better_tbl`).
    trying: bool,
    state: State,
    visited: u8,
    last_tpt: u32,
    since: Option<Instant>,
    last_tx: Option<Instant>,
    failed: u32,
    succeeded: u32,
    looks: u32,
    missed: u32,
    lq: LinkQuality,
    /// The rates behind [`LinkQuality::rates`].
    steps: [Rate; RETRIES],
}

impl Scaler {
    /// Start over for `peer` (`rs_drv_rate_init()`), on antenna `ant` if
    /// that is the one the station was heard best on.
    #[must_use]
    pub fn new(peer: Peer, ant: Option<u8>, coex: Coex) -> Self {
        // rs_ht_init(): the place of 9 Mbit/s stays free.
        let ht = |m: u8| {
            let m = u16::from(m);
            (((m << 1) | (m & 1)) & !2) << FIRST_OFDM
        };
        let legacy = if peer.legacy == 0 {
            // No station comes without rates; the mandatory ones.
            1 << FIRST_OFDM
        } else {
            peer.legacy
        };
        let ant = ant
            .filter(|a| a & peer.antennas != 0 && a.is_power_of_two())
            .unwrap_or(first_antenna(peer.antennas));
        let rate = Rate {
            mode: Mode::Legacy,
            index: legacy.trailing_zeros() as u8,
            ant,
            sgi: false,
            ldpc: false,
            stbc: false,
        };
        let table = Table {
            rate,
            column: if ant == ANT_B { LEGACY_B } else { LEGACY_A },
            win: [Window::default(); RATES],
        };
        let mut s = Self {
            peer,
            rates: [legacy, ht(peer.mcs[0]), ht(peer.mcs[1])],
            tables: [table; 2],
            active: 0,
            trying: false,
            state: State::Searching,
            visited: 0,
            last_tpt: 0,
            since: None,
            last_tx: None,
            failed: 0,
            succeeded: 0,
            looks: 0,
            missed: MISSED_RATE_MAX,
            lq: LinkQuality {
                color: 0,
                mimo_delim: 0,
                single_antenna: first_antenna(peer.antennas),
                time_limit: coex.time_limit,
                ss_params: 0,
                rates: [0; RETRIES],
            },
            steps: [rate; RETRIES],
        };
        s.table(0, coex);
        s
    }

    /// The table the firmware should have.
    #[must_use]
    pub const fn link_quality(&self) -> &LinkQuality {
        &self.lq
    }

    /// The first rate of it, in 100 kbit/s.
    #[must_use]
    pub fn speed(&self) -> u32 {
        speed(self.lq.rates[0])
    }

    fn mask(&self, m: Mode) -> u16 {
        self.rates[m as usize]
    }

    /// `rs_get_adjacent_rate()`: the next rates below and above.
    fn beside(&self, mode: Mode, index: u8) -> (Option<u8>, Option<u8>) {
        // iwl_rates[]: prev_rs, next_rs on 2.4 GHz, by speed but for the
        // steps around 11 Mbit/s.
        const NONE: u8 = 0xff;
        const PREV: [u8; 12] = [NONE, 0, 1, 5, 2, 4, 3, 6, 7, 8, 9, 10];
        const NEXT: [u8; 12] = [1, 2, 3, 6, 3, 3, 7, 8, 9, 10, 11, NONE];
        let mask = self.mask(mode);
        let has = |i: &u8| mask & (1 << *i) != 0;
        if self.peer.high_band || mode != Mode::Legacy {
            let low = (0..index).rev().find(has);
            let high = (index + 1..RATES as u8).find(has);
            return (low, high);
        }
        let walk = |by: &[u8; 12]| {
            let mut i = index;
            // Every step goes one way: at most as many as there are rates.
            for _ in 0..RATES {
                i = *by.get(usize::from(i))?;
                if i == NONE {
                    return None;
                }
                if has(&i) {
                    return Some(i);
                }
            }
            None
        };
        (walk(&PREV), walk(&NEXT))
    }

    /// `rs_get_lower_rate_in_column()`; `true` at the bottom.
    fn lower(&self, r: &mut Rate) -> bool {
        match self.beside(r.mode, r.index).0 {
            Some(low) => {
                r.index = low;
                false
            }
            None => true,
        }
    }

    /// `rs_get_lower_rate_down_column()`.
    fn down_column(&self, r: &mut Rate) {
        match r.mode {
            Mode::Legacy => return,
            Mode::Siso => {
                // rs_ht_to_legacy[]
                r.mode = Mode::Legacy;
                r.index = match r.index {
                    i @ ..=4 => i.max(FIRST_OFDM),
                    i @ 5..=12 => i - 1,
                    _ => 11,
                };
                r.ldpc = false;
            }
            Mode::Mimo => r.mode = Mode::Siso,
        }
        if r.ant.count_ones() > 1 {
            r.ant = first_antenna(self.peer.antennas);
        }
        r.sgi = false;
        if self.mask(r.mode) & (1 << r.index) == 0 {
            self.lower(r);
        }
    }

    /// `rs_fill_rates_for_column()`.
    fn fill(&mut self, r: &mut Rate, at: &mut usize, rates: u32, tries: u32, toggle: bool) {
        let mut bottom = false;
        let mut before = r.index;
        for _ in 0..rates {
            if *at >= RETRIES {
                break;
            }
            for _ in 0..tries {
                if *at >= RETRIES {
                    break;
                }
                self.steps[*at] = *r;
                self.lq.rates[*at] = r.flags();
                *at += 1;
                // rs_toggle_antenna()
                let other = r.ant ^ 3;
                if toggle && r.ant != 3 && other & self.peer.antennas != 0 {
                    r.ant = other;
                }
            }
            before = r.index;
            bottom = self.lower(r);
            if bottom && r.mode != Mode::Legacy {
                break;
            }
        }
        if !bottom && r.mode != Mode::Legacy {
            r.index = before;
        }
    }

    /// `rs_fill_lq_cmd()`, `rs_build_rates_table()`: table `t`'s rate
    /// first, then slower and slower ones.
    fn table(&mut self, t: usize, coex: Coex) {
        const LQ_SS_STBC_1SS_ALLOWED: u32 = 1 << 0;
        const LQ_SS_PARAMS_VALID: u32 = 1 << 31;
        let first = self.tables[t].rate;
        let stbc = self.peer.stbc && self.peer.antennas.count_ones() > 1 && coex.mimo;
        let mut r = first;
        r.stbc = stbc && !self.peer.ss_params;
        let mut at = 0;
        match r.mode {
            Mode::Legacy => self.fill(&mut r, &mut at, 2, 2, true),
            Mode::Siso | Mode::Mimo => self.fill(&mut r, &mut at, 3, 2, false),
        }
        self.down_column(&mut r);
        if r.mode == Mode::Siso {
            self.lq.mimo_delim = at as u8;
            self.fill(&mut r, &mut at, 3, 1, true);
        } else {
            self.fill(&mut r, &mut at, 16, 1, true);
        }
        self.down_column(&mut r);
        self.fill(&mut r, &mut at, 16, 1, true);
        self.lq.color = (self.lq.color + 1) & 7;
        if self.peer.ss_params {
            self.lq.ss_params = LQ_SS_PARAMS_VALID | if stbc { LQ_SS_STBC_1SS_ALLOWED } else { 0 };
        }
        if first.ant.is_power_of_two() {
            self.lq.single_antenna = first.ant;
        }
        self.lq.time_limit = coex.time_limit;
    }

    /// A data frame was sent, or given up, at `now`
    /// (`__iwl_mvm_rs_tx_status()`). `true`: the firmware needs
    /// [`link_quality`](Self::link_quality) again.
    pub fn sent(&mut self, now: Instant, s: Sent, coex: Coex) -> bool {
        if self.last_tx.is_some_and(|t| now - t > IDLE) {
            // "Tx idle for too long. reinit rs".
            let color = self.lq.color;
            *self = Self::new(self.peer, None, coex);
            self.lq.color = (color + 1) & 7;
            self.last_tx = Some(now);
            return true;
        }
        self.last_tx = Some(now);
        if s.color & 7 != self.lq.color {
            // Sent by an earlier table, or the firmware missed the last.
            self.missed += 1;
            if self.missed > MISSED_RATE_MAX {
                self.missed = 0;
                return true;
            }
            return false;
        }
        self.missed = 0;
        let (cur, other) = if self.trying {
            (self.active ^ 1, self.active)
        } else {
            (self.active, self.active ^ 1)
        };
        if !self.steps[0].same_column(self.tables[cur].rate) {
            self.stay(now, true);
            return self.perform(now, coex);
        }
        let retries = usize::from(s.retries).min(RETRIES - 1);
        // Every try counts at the rate the answer names (`tx_resp_rate`).
        let at = index(s.rate, self.peer.high_band)
            .map_or(usize::from(self.steps[retries].index), usize::from);
        for i in 0..=retries {
            let step = self.steps[i];
            let t = if step.same_column(self.tables[cur].rate) {
                cur
            } else if step.same_column(self.tables[other].rate) {
                other
            } else {
                continue;
            };
            let t = &mut self.tables[t];
            let expected = COLUMNS[usize::from(t.column)].expected()[at];
            t.win[at].add(i == retries && s.good, expected);
        }
        if self.state == State::Stay {
            self.succeeded += u32::from(s.good);
            self.failed += retries as u32 + u32::from(!s.good);
        }
        self.perform(now, coex)
    }

    /// `rs_set_stay_in_table()`.
    fn settle(&mut self, now: Instant) {
        self.state = State::Stay;
        self.looks = 0;
        self.failed = 0;
        self.succeeded = 0;
        self.since = Some(now);
        self.visited = 0;
    }

    /// `rs_stay_in_table()`: is it time to look at other columns?
    fn stay(&mut self, now: Instant, force: bool) {
        if self.state != State::Stay {
            return;
        }
        // IWL_MVM_RS_{LEGACY,NON_LEGACY}_{FAILURE_LIMIT,SUCCESS_LIMIT,TABLE_COUNT}
        let legacy = self.tables[self.active].rate.mode == Mode::Legacy;
        let (fail, success, looks) = if legacy {
            (160, 480, 160)
        } else {
            (400, 4500, 1500)
        };
        let old = self.since.is_some_and(|t| now - t > STAY_IN_COLUMN);
        let t = &mut self.tables[self.active];
        if force || self.failed > fail || self.succeeded > success || (!self.trying && old) {
            self.state = State::Searching;
            self.failed = 0;
            self.succeeded = 0;
            self.since = None;
            self.visited = 1 << t.column;
            t.win = [Window::default(); RATES];
        } else {
            self.looks += 1;
            if self.looks >= looks {
                self.looks = 0;
                t.win = [Window::default(); RATES];
            }
        }
    }

    /// `rs_rate_scale_perform()`. `true`: the table changed.
    fn perform(&mut self, now: Instant, coex: Coex) -> bool {
        let t = if self.trying {
            self.active ^ 1
        } else {
            self.active
        };
        let tbl = self.tables[t];
        let index = tbl.rate.index;
        if self.mask(tbl.rate.mode) & (1 << index) == 0 {
            if self.trying {
                self.trying = false;
                self.table(self.active, coex);
                return true;
            }
            return false;
        }
        let win = tbl.win[usize::from(index)];
        let Some(measured) = win.tpt.filter(|_| win.enough()) else {
            self.stay(now, false);
            return false;
        };
        let mut update = false;
        let mut done = false;
        let mut current = measured;
        if self.trying {
            // The column being tried is better, or the old one comes back.
            if measured > self.last_tpt {
                self.active = t;
            } else {
                current = self.last_tpt;
                update = true;
            }
            self.trying = false;
            done = true;
        } else if tbl.rate.mode == Mode::Mimo && !coex.mimo {
            self.stay(now, true);
        } else {
            let (low, high) = self.beside(tbl.rate.mode, index);
            let next = match action(&tbl, win.ratio, low, high, measured) {
                Action::Stay => None,
                Action::Down => low,
                Action::Up => high,
            };
            if let Some(i) = next {
                self.tables[t].rate.index = i;
                update = true;
            }
        }
        if update {
            self.table(self.active, coex);
        }
        self.stay(now, false);
        if !update && !done && self.state == State::Searching {
            // rs_stay_in_table() may just have emptied the window; Linux
            // starts the search with the next frame then.
            let counted = self.tables[self.active].win[usize::from(index)].count != 0;
            if counted {
                self.last_tpt = current;
                if let Some(c) = self.next_column(coex) {
                    if self.switch(c) {
                        self.trying = true;
                        self.table(self.active ^ 1, coex);
                        update = true;
                    } else {
                        done = true;
                    }
                } else {
                    self.state = State::Ended;
                    done = true;
                }
            }
        }
        if done && self.state == State::Ended {
            self.settle(now);
        }
        update
    }

    /// `rs_get_next_column()`: a column not yet tried, allowed, and able to
    /// beat what we have.
    fn next_column(&self, coex: Coex) -> Option<u8> {
        let now = &COLUMNS[usize::from(self.tables[self.active].column)];
        now.next.iter().copied().find(|c| {
            let col = &COLUMNS[usize::from(*c)];
            let allowed = match col.mode {
                // rs_ant_allow()
                Mode::Legacy => coex.antennas & col.ant != 0,
                // rs_siso_allow(), rs_ant_allow(), rs_sgi_allow()
                Mode::Siso => coex.antennas & col.ant != 0 && (!col.sgi || self.peer.sgi),
                // rs_mimo_allow(), rs_sgi_allow()
                Mode::Mimo => coex.mimo && (!col.sgi || self.peer.sgi),
            };
            let mask = self.mask(col.mode);
            self.visited & (1 << c) == 0
                && col.ant & self.peer.antennas == col.ant
                && allowed
                && mask != 0
                && self.last_tpt / 100
                    < u32::from(col.expected()[15 - mask.leading_zeros() as usize])
        })
    }

    /// `rs_switch_to_column()`: set the other table up for column `c`.
    fn switch(&mut self, c: u8) -> bool {
        let old = self.tables[self.active];
        let col = &COLUMNS[usize::from(c)];
        let mut rate = Rate {
            mode: col.mode,
            index: old.rate.index,
            ant: col.ant,
            sgi: col.sgi,
            ldpc: col.mode != Mode::Legacy && self.peer.ldpc,
            stbc: false,
        };
        self.visited |= 1 << c;
        if old.rate.mode != col.mode {
            // rs_get_best_rate()
            let win = old.win[usize::from(old.rate.index)];
            let expected = COLUMNS[usize::from(old.column)].expected()[usize::from(old.rate.index)];
            let target = if win.count != 0 && win.ratio >= NO_DECREASE {
                100 * u32::from(expected)
            } else {
                self.last_tpt
            };
            let mut i = Some(self.mask(col.mode).trailing_zeros() as u8);
            while let Some(k) = i {
                if target < 100 * u32::from(col.expected()[usize::from(k).min(RATES - 1)]) {
                    break;
                }
                i = self.beside(col.mode, k).1;
            }
            let Some(k) = i else {
                return false;
            };
            rate.index = k;
        }
        self.tables[self.active ^ 1] = Table {
            rate,
            column: c,
            win: [Window::default(); RATES],
        };
        true
    }
}

/// `enum rs_action`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    Stay,
    Down,
    Up,
}

/// `rs_get_rate_action()`: compare the throughput measured at this rate
/// with that at the rates below and above.
fn action(t: &Table, ratio: u32, low: Option<u8>, high: Option<u8>, current: u32) -> Action {
    let at = |i: Option<u8>| i.and_then(|i| t.win[usize::from(i)].tpt);
    let (low_tpt, high_tpt) = (at(low), at(high));
    if ratio <= FORCE_DECREASE || current == 0 {
        return Action::Down;
    }
    match (low_tpt, high_tpt) {
        (None, None) if high.is_some() => return Action::Up,
        (Some(l), None) if high.is_some() && l < current => return Action::Up,
        (_, Some(h)) if h > current => return Action::Up,
        (Some(l), Some(h)) if l < current && h < current => return Action::Stay,
        _ => {}
    }
    let down = match low_tpt {
        Some(l) => l > current,
        None => low.is_some(),
    };
    let Some(low) = low.filter(|_| down) else {
        return if down { Action::Down } else { Action::Stay };
    };
    let expected = COLUMNS[usize::from(t.column)].expected()[usize::from(low)];
    if ratio >= NO_DECREASE || current > 100 * u32::from(expected) {
        Action::Stay
    } else {
        Action::Down
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn peer() -> Peer {
        Peer {
            high_band: true,
            legacy: 0xff0,
            mcs: [0xff; 2],
            sgi: true,
            ldpc: true,
            stbc: true,
            antennas: 3,
            ss_params: false,
        }
    }

    /// A link that carries rates up to `best` (100 kbit/s), sending for a
    /// while; the speed it ends at.
    fn run(peer: Peer, best: u32, frames: u32) -> Scaler {
        let mut s = Scaler::new(peer, None, Coex::FREE);
        let mut now = Instant::ZERO;
        for _ in 0..frames {
            now = now + Duration::from_millis(5);
            let lq = *s.link_quality();
            let n = lq.rates.iter().position(|r| speed(*r) <= best);
            let retries = n.unwrap_or(15);
            s.sent(
                now,
                Sent {
                    good: n.is_some(),
                    retries: retries as u8,
                    color: lq.color,
                    rate: lq.rates[retries],
                },
                Coex::FREE,
            );
        }
        s
    }

    #[test]
    fn a_good_link_climbs_to_two_streams() {
        let s = run(peer(), 10_000, 4000);
        assert_eq!(s.speed(), 1444);
    }

    #[test]
    fn a_link_stays_below_what_fails() {
        for best in [60, 240, 650] {
            let s = run(peer(), best, 4000);
            assert!(s.speed() <= 2 * best, "{} at {best}", s.speed());
            assert!(s.speed() >= best / 3, "{} at {best}", s.speed());
        }
    }

    #[test]
    fn a_station_without_ht_gets_legacy_rates_only() {
        let p = Peer {
            high_band: false,
            legacy: 0xfff,
            mcs: [0; 2],
            ..peer()
        };
        let s = run(p, 10_000, 3000);
        assert_eq!(s.speed(), 540);
        assert!(s.link_quality().rates.iter().all(|r| r & HT == 0));
    }

    #[test]
    fn rates_read_back_as_written() {
        for i in 0..12 {
            let high = i >= FIRST_OFDM;
            assert_eq!(index(legacy(i, 1), high), Some(i));
        }
        assert_eq!(speed(legacy(0, 1)), 10);
        assert_eq!(speed(legacy(11, 2)), 540);
        assert_eq!(speed(HT | 7), 650);
        assert_eq!(speed(HT | SGI | 15), 1444);
        assert_eq!(legacy_mask([0x82, 0x84, 12, 108, 7]), 0x813);
    }

    #[test]
    fn the_command_is_linux_layout() {
        let s = Scaler::new(peer(), Some(ANT_B), Coex::FREE);
        let b = s.link_quality().encode(0);
        assert_eq!(b[0], 0);
        assert_eq!((b[6], b[7]), (ANT_B, 3));
        assert_eq!(b[12..16], [0xa0, 0x0f, 3, 63]);
        // 6 Mbit/s on antenna B.
        assert_eq!(b[20..24], legacy(4, ANT_B).to_le_bytes());
    }

    proptest! {
        #[test]
        fn any_answers_leave_a_table_the_radio_can_send(
            legacy in 0u16..0x1000, mcs in any::<[u8; 2]>(), high_band: bool, sgi: bool,
            antennas in 1u8..4, mimo: bool,
            answers in prop::collection::vec((any::<bool>(), 0u8..20, 0u64..200), 1..400),
        ) {
            let p = Peer {
                high_band,
                legacy: if high_band { legacy & 0xff0 } else { legacy },
                mcs, sgi, antennas,
                ..peer()
            };
            let coex = Coex { mimo, ..Coex::FREE };
            let mut s = Scaler::new(p, None, coex);
            let mut now = Instant::ZERO;
            for (good, retries, ms) in answers {
                now = now + Duration::from_millis(ms);
                let lq = *s.link_quality();
                let rate = lq.rates[usize::from(retries).min(15)];
                s.sent(now, Sent { good, retries, color: lq.color, rate }, coex);
                for r in s.link_quality().rates {
                    prop_assert!(speed(r) != 0);
                    let ant = (r >> ANT) as u8 & 3;
                    prop_assert!(ant != 0 && ant & !antennas == 0, "{:x}", r);
                    prop_assert!(!high_band || r & CCK == 0);
                    prop_assert!(antennas == 3 || r & (HT | 8) != HT | 8);
                }
            }
        }
    }
}
