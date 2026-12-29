//! The control path: attach, initialise, disable (with Linux's abort
//! loop), the transfer loop around the service step, and recovery.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`] | `i2c_dw_pci_probe` table handling |
//! | [`Config::for_platform`] | `dw_i2c_plat_probe` clock and property handling |
//! | [`Controller::new`] | `i2c_dw_init_regmap`, `i2c_dw_set_sda_hold`, `i2c_dw_set_fifo_size`, `i2c_dw_probe_master` (reads only) |
//! | [`Controller::init`] | `i2c_dw_init` (+ `i2c_dw_probe`'s interrupt mask) |
//! | [`Controller::disable`] | `i2c_dw_disable` (`__i2c_dw_disable`'s abort and disable loops) |
//! | [`Controller::transfer`](i2c::I2c::transfer) | `__i2c_transfer`'s retries → `i2c_dw_xfer_common` → `__i2c_dw_xfer_one_part` |
//! | [`Controller::begin`], [`Controller::service`], [`IrqHandle::take_irq`] + [`Controller::on_irq`], [`Controller::end`] | the same split for a caller with an interrupt line (`i2c_dw_isr_master`) |
//! | [`Controller::recover`] | `i2c_dw_init` after the caller's `i2c_recover_bus`; SDA-stuck recovery |

use hw::time::{ms, s, us};
use hw::wait::{self, Waited};
use hw::{Bound, Diag, Mmio, PciKey, Sleep, log};
use i2c::{Adapter, ErrorKind, Func, I2c, Msg, MsgFlags};

use crate::abort::Cause;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::quirks::{self, Board, Flags, TXGBE_RX_FIFO_DEPTH, TXGBE_TX_FIFO_DEPTH};
use crate::regs::{
    self, COMP_TYPE_VALUE, CompParam1, Con, Enable, IC_COMP_PARAM_1, IC_COMP_TYPE, IC_COMP_VERSION,
    IC_CON, IC_ENABLE, IC_ENABLE_STATUS, IC_FS_SCL_HCNT, IC_FS_SCL_LCNT, IC_HS_SCL_HCNT,
    IC_HS_SCL_LCNT, IC_INTR_MASK, IC_RAW_INTR_STAT, IC_RX_TL, IC_SDA_HOLD, IC_SMBUS_INTR_MASK,
    IC_SS_SCL_HCNT, IC_SS_SCL_LCNT, IC_STATUS, IC_TX_TL, Intr, Status,
};
use crate::timing::{
    self, MasterTimings, SclCounts, Speed, TimingInputs, enable_settle_us, fifo_depths, master_cfg,
    sda_hold, sda_hold_from_ns, set_timings_master,
};
use crate::xfer::{self, Geometry, Irq, Progress, Transfer};

/// Every bounded wait the driver performs, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A whole transfer (`adapter.timeout`, `HZ` by default in
    /// `i2c_register_adapter`; also bounds `__i2c_transfer`'s retries),
    /// serviced every 3 µs (`i2c_dw_wait_transfer`: `usleep_range(3, 25)`).
    pub transfer: Bound,
    /// `IC_STATUS.ACTIVITY` to clear before a transfer
    /// (`i2c_dw_wait_bus_not_busy`: 20 × `DW_IC_BUSY_POLL_TIMEOUT_US`,
    /// polled every 1 ms).
    pub bus_idle: Bound,
    /// `IC_STATUS.MASTER_ACTIVITY` to clear after the transfer
    /// (`i2c_dw_is_controller_active`: 20 ms, every 1100 µs).
    pub controller_idle: Bound,
    /// `IC_ENABLE.ABORT` to self-clear (`__i2c_dw_disable`:
    /// 10 × `DW_IC_ABORT_TIMEOUT_US`, every 10 µs).
    pub abort: Bound,
    /// `IC_ENABLE_STATUS.IC_EN` to clear (`__i2c_dw_disable`: 100 retries
    /// of `usleep_range(25, 250)`, at least 2.5 ms).
    pub disable: Bound,
    /// `IC_ENABLE.SDA_STUCK_RECOVERY_ENABLE` to self-clear (not in Linux;
    /// the databook's recovery clocks at most 9 SCL pulses per attempt).
    pub sda_recovery: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        transfer: Bound::new(s(1), us(3)),
        bus_idle: Bound::new(ms(20), ms(1)),
        controller_idle: Bound::new(ms(20), us(1100)),
        abort: Bound::new(us(100), us(10)),
        disable: Bound::new(us(2500), us(25)),
        sda_recovery: Bound::new(ms(10), us(100)),
    };
}

/// `adap->retries` (`i2c_dw_probe`): attempts after the first while the
/// transfer loses arbitration (`-EAGAIN`).
pub const RETRIES: u32 = 3;

/// One set of ACPI timing parameters (`SSCN`/`FMCN`/`FPCN`/`HSCN`
/// packages: HCNT, LCNT, SDA hold).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AcpiCounts {
    /// HCNT.
    pub hcnt: u16,
    /// LCNT.
    pub lcnt: u16,
    /// SDA hold (`IC_SDA_HOLD` value).
    pub sda_hold: u32,
}

/// The `struct i2c_timings` fields `i2c_parse_fw_timings` fills from the
/// device's properties and this driver uses (0 / `None`: absent).
/// Reading the properties is the caller's; for an Intel LPSS function they
/// are `halos-intel-lpss`'s `Props::I2c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwTimings {
    /// `clock-frequency`.
    pub bus_freq_hz: Option<u32>,
    /// `i2c-sda-hold-time-ns`.
    pub sda_hold_ns: u32,
    /// `i2c-sda-falling-time-ns` (0 = 300 ns).
    pub sda_fall_ns: u32,
    /// `i2c-scl-falling-time-ns` (0 = 300 ns).
    pub scl_fall_ns: u32,
}

/// What `i2c_dw_acpi_configure` reads from the device's ACPI methods
/// (each absent method is `None`). Evaluating ACPI is the caller's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AcpiParams {
    /// `SSCN`.
    pub sscn: Option<AcpiCounts>,
    /// `FMCN`.
    pub fmcn: Option<AcpiCounts>,
    /// `FPCN`.
    pub fpcn: Option<AcpiCounts>,
    /// `HSCN`.
    pub hscn: Option<AcpiCounts>,
}

/// Caller-supplied configuration: the board row and what Linux takes
/// from the firmware (bus speed, timings) for one controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The board row (flags, legacy counts, clock).
    pub board: Board,
    /// `t->bus_freq_hz`: 100 kHz, 400 kHz, 1 MHz or 3.4 MHz.
    pub bus_freq_hz: u32,
    /// The controller's input clock in kHz (`get_clk_rate_khz`); `None`
    /// takes counts Linux would compute from the registers instead.
    pub clk_khz: Option<u32>,
    /// `t->sda_fall_ns` (0 = 300 ns).
    pub sda_fall_ns: u32,
    /// `t->scl_fall_ns` (0 = 300 ns).
    pub scl_fall_ns: u32,
    /// Counts the platform gives (`dw_scl_sda_cfg`, ACPI); 0 = compute.
    pub counts: SclCounts,
    /// `dev->sda_hold_time` requested (0 = keep the register's).
    pub sda_hold_time: u32,
    /// `snps,bus-capacitance-pf` (100).
    pub bus_capacitance_pf: u32,
    /// `snps,clk-freq-optimized`.
    pub clk_freq_optimized: bool,
    /// `dev->emptyfifo_hold_master`: the controller holds SCL when the TX
    /// FIFO runs dry instead of sending STOP (true except Mobileye
    /// EyeQ6Lplus). Without it consecutive same-direction messages are
    /// refused.
    pub emptyfifo_hold_master: bool,
    /// FIFO depths the interface driver presets (`tx_fifo_depth`,
    /// `rx_fifo_depth`); `None` reads `IC_COMP_PARAM_1`.
    pub fifo_depth: Option<(u32, u32)>,
    /// `adap->retries` on arbitration loss.
    pub retries: u32,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// A controller with no board row: `clk_khz` input clock (or `None`
    /// to keep the firmware's counts) at `bus_freq_hz`, Linux's defaults
    /// otherwise. What the device-tree/ACPI platform probe starts from.
    #[must_use]
    pub const fn new(clk_khz: Option<u32>, bus_freq_hz: u32) -> Self {
        Self {
            board: Board::platform(clk_khz),
            bus_freq_hz,
            clk_khz,
            sda_fall_ns: 0,
            scl_fall_ns: 0,
            counts: SclCounts {
                ss_hcnt: 0,
                ss_lcnt: 0,
                fs_hcnt: 0,
                fs_lcnt: 0,
                fp_hcnt: 0,
                fp_lcnt: 0,
                hs_hcnt: 0,
                hs_lcnt: 0,
            },
            sda_hold_time: 0,
            bus_capacitance_pf: timing::DEFAULT_BUS_CAPACITANCE_PF,
            clk_freq_optimized: false,
            emptyfifo_hold_master: true,
            fifo_depth: None,
            retries: RETRIES,
            timeouts: Timeouts::LINUX,
        }
    }

    /// Linux's configuration for a `pcidrv` board row: the row's forced
    /// speed or fast mode (`i2c_dw_adjust_bus_speed` with no firmware
    /// speed), its clock, its legacy counts and SDA hold
    /// (`i2c_dw_pci_probe`).
    #[must_use]
    pub const fn for_board(board: Board) -> Self {
        let mut c = Self::new(
            board.clk_khz,
            match board.bus_freq_hz {
                Some(hz) => hz,
                None => timing::I2C_MAX_FAST_MODE_FREQ,
            },
        );
        c.board = board;
        if let Some(t) = board.scl_sda {
            c.counts.ss_hcnt = t.ss_hcnt;
            c.counts.fs_hcnt = t.fs_hcnt;
            c.counts.ss_lcnt = t.ss_lcnt;
            c.counts.fs_lcnt = t.fs_lcnt;
            c.sda_hold_time = t.sda_hold_time;
        }
        if board.flags.contains(Flags::MODEL_WANGXUN_SP) {
            c.fifo_depth = Some((TXGBE_TX_FIFO_DEPTH, TXGBE_RX_FIFO_DEPTH));
        }
        c
    }

    /// Linux's configuration for the PCI function `key`
    /// (`i2c_designware_pci_ids[]`); `None` if `i2c-designware-pcidrv`
    /// does not bind it. An Intel LPSS I2C function is not a `pcidrv`
    /// function: `halos-intel-lpss` binds it, and its clock and timings
    /// come here through [`for_platform`](Self::for_platform).
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(Self::for_board)
    }

    /// `dw_i2c_plat_probe`: a controller its parent or the firmware
    /// describes, with input clock `clk_khz` (`clk_get_rate` on the
    /// device's clock; `None` when it has none, which keeps the counts
    /// the firmware left) and the `i2c_parse_fw_timings` properties. The
    /// bus speed is the properties' or fast mode; the SDA hold is
    /// converted from ns with the clock (`DIV_S64_ROUND_CLOSEST(clk_khz *
    /// sda_hold_ns, MICRO)`). An Intel LPSS I2C function is this, with
    /// `halos-intel-lpss`'s clock and `Props::I2c` timings.
    // linux: dw_i2c_plat_probe(), i2c_dw_fw_parse_and_configure()
    #[must_use]
    pub const fn for_platform(clk_khz: Option<u32>, fw: &FwTimings) -> Self {
        let mut c = Self::new(
            clk_khz,
            match fw.bus_freq_hz {
                Some(hz) => hz,
                None => timing::I2C_MAX_FAST_MODE_FREQ,
            },
        );
        c.sda_fall_ns = fw.sda_fall_ns;
        c.scl_fall_ns = fw.scl_fall_ns;
        if let Some(k) = clk_khz
            && fw.sda_hold_ns != 0
        {
            c.sda_hold_time = sda_hold_from_ns(k, fw.sda_hold_ns);
        }
        c
    }

    /// With `flags` added to the row's (`dev->flags |= match data`: what a
    /// platform match table, such as the ACPI ids with
    /// `ACCESS_NO_IRQ_SUSPEND`, gives a firmware-described controller).
    #[must_use]
    pub const fn with_flags(mut self, flags: Flags) -> Self {
        self.board.flags = Flags(self.board.flags.0 | flags.0);
        self
    }

    /// With another bus speed (an `I2cSerialBus` or `clock-frequency`
    /// speed, through [`timing::adjust_bus_speed`]).
    #[must_use]
    pub const fn with_bus_freq(self, bus_freq_hz: u32) -> Self {
        Self {
            bus_freq_hz,
            ..self
        }
    }

    /// `i2c_dw_acpi_configure`: the counts the ACPI methods give, and the
    /// SDA hold of the method for the bus speed. On a `pcidrv` board the
    /// table's counts and hold win, as `i2c_dw_pci_probe` applies them
    /// after the firmware's.
    #[must_use]
    pub fn with_acpi(mut self, p: &AcpiParams) -> Self {
        let mut c = self.counts;
        let pick = |x: Option<AcpiCounts>| x.unwrap_or_default();
        let (ss, fs, fp, hs) = (pick(p.sscn), pick(p.fmcn), pick(p.fpcn), pick(p.hscn));
        if p.sscn.is_some() {
            (c.ss_hcnt, c.ss_lcnt) = (ss.hcnt, ss.lcnt);
        }
        if p.fmcn.is_some() {
            (c.fs_hcnt, c.fs_lcnt) = (fs.hcnt, fs.lcnt);
        }
        if p.fpcn.is_some() {
            (c.fp_hcnt, c.fp_lcnt) = (fp.hcnt, fp.lcnt);
        }
        if p.hscn.is_some() {
            (c.hs_hcnt, c.hs_lcnt) = (hs.hcnt, hs.lcnt);
        }
        let hold = match self.bus_freq_hz {
            timing::I2C_MAX_STANDARD_MODE_FREQ => ss.sda_hold,
            timing::I2C_MAX_FAST_MODE_PLUS_FREQ => fp.sda_hold,
            timing::I2C_MAX_HIGH_SPEED_MODE_FREQ => hs.sda_hold,
            _ => fs.sda_hold,
        };
        if let Some(t) = self.board.scl_sda {
            (c.ss_hcnt, c.fs_hcnt, c.ss_lcnt, c.fs_lcnt) =
                (t.ss_hcnt, t.fs_hcnt, t.ss_lcnt, t.fs_lcnt);
        } else {
            self.sda_hold_time = hold;
        }
        self.counts = c;
        self
    }

    /// `dev->flags`.
    #[inline]
    #[must_use]
    pub const fn flags(&self) -> Flags {
        self.board.flags
    }

    /// `i2c_dw_validate_speed`.
    pub const fn validate(&self) -> core::result::Result<Speed, Invalid> {
        match Speed::from_hz(self.bus_freq_hz) {
            Some(s) => Ok(s),
            None => Err(Invalid::BusSpeed(self.bus_freq_hz)),
        }
    }
}

/// What [`Controller::new`] read from the controller and decided: the
/// pure half of `i2c_dw_probe`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HwInfo {
    /// `IC_COMP_VERSION`.
    pub comp_version: u32,
    /// `IC_COMP_PARAM_1`.
    pub param1: CompParam1,
    /// The FIFO depths and the knobs of the service step.
    pub geometry: Geometry,
    /// SCL counts and the bus speed after the high-speed fallback.
    pub timings: MasterTimings,
    /// `IC_SDA_HOLD` to program (0 = leave it).
    pub sda_hold: u32,
    /// A hold time was asked for on a controller too old to have
    /// `IC_SDA_HOLD` (`i2c_dw_set_sda_hold`'s warning).
    pub sda_hold_too_old: bool,
    /// `dev->master_cfg` (`IC_CON`).
    pub master_cfg: Con,
    /// `i2c_dw_func`.
    pub functionality: Func,
}

/// `DW_IC_DEFAULT_FUNCTIONALITY`.
pub const DEFAULT_FUNCTIONALITY: Func = Func(
    Func::I2C.0
        | Func::SMBUS_BYTE.0
        | Func::SMBUS_BYTE_DATA.0
        | Func::SMBUS_WORD_DATA.0
        | Func::SMBUS_BLOCK_DATA.0
        | Func::SMBUS_I2C_BLOCK.0,
);

/// One DesignWare I2C master: its registers, the configuration, what
/// attach learned, and the transfer in flight. The unit of exclusive
/// access: one transfer at a time, `&mut self` throughout.
#[derive(Debug)]
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    hw: HwInfo,
    xfer: Transfer,
}

impl<M: Mmio> Controller<M> {
    /// Attach: validate the configuration and read what `i2c_dw_probe`
    /// reads (`IC_COMP_TYPE`, `IC_COMP_VERSION` and `IC_SDA_HOLD`,
    /// `IC_COMP_PARAM_1`, the SCL count registers when there is no clock,
    /// `IC_CON` for the firmware's `BUS_CLEAR_CTRL`). Writes nothing.
    // linux: i2c_dw_init_regmap(), i2c_dw_set_sda_hold(), i2c_dw_set_fifo_size(), i2c_dw_probe_master()
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        let ty = regs.read(IC_COMP_TYPE);
        if ty == u32::MAX {
            return Err(Error::Gone);
        }
        if ty != COMP_TYPE_VALUE {
            return Err(Error::Unsupported(if ty == COMP_TYPE_VALUE.swap_bytes() {
                Unsupported::ByteSwapped
            } else if ty == COMP_TYPE_VALUE & 0xffff {
                Unsupported::WordAccess
            } else {
                Unsupported::ComponentType(ty)
            }));
        }
        let comp_version = regs.read(IC_COMP_VERSION);
        let current_hold = if comp_version >= regs::SDA_HOLD_MIN_VERS && cfg.sda_hold_time == 0 {
            regs.read(IC_SDA_HOLD)
        } else {
            0
        };
        let hold = sda_hold(comp_version, current_hold, cfg.sda_hold_time);
        let wangxun = cfg.flags().contains(Flags::MODEL_WANGXUN_SP);
        let param1 = if wangxun {
            CompParam1(0)
        } else {
            regs.read(IC_COMP_PARAM_1)
        };
        let (tx_fifo_depth, rx_fifo_depth) = if wangxun {
            (TXGBE_TX_FIFO_DEPTH, TXGBE_RX_FIFO_DEPTH)
        } else {
            fifo_depths(param1, cfg.fifo_depth)
        };
        let current = if cfg.clk_khz.is_none_or(|k| k == 0) {
            SclCounts {
                ss_hcnt: regs.read(IC_SS_SCL_HCNT) as u16,
                ss_lcnt: regs.read(IC_SS_SCL_LCNT) as u16,
                fs_hcnt: regs.read(IC_FS_SCL_HCNT) as u16,
                fs_lcnt: regs.read(IC_FS_SCL_LCNT) as u16,
                fp_hcnt: 0,
                fp_lcnt: 0,
                hs_hcnt: regs.read(IC_HS_SCL_HCNT) as u16,
                hs_lcnt: regs.read(IC_HS_SCL_LCNT) as u16,
            }
        } else {
            SclCounts::default()
        };
        let timings = set_timings_master(&TimingInputs {
            bus_freq_hz: cfg.bus_freq_hz,
            clk_khz: cfg.clk_khz,
            sda_fall_ns: cfg.sda_fall_ns,
            scl_fall_ns: cfg.scl_fall_ns,
            bus_capacitance_pf: cfg.bus_capacitance_pf,
            clk_freq_optimized: cfg.clk_freq_optimized,
            preset: cfg.counts,
            current,
            param1,
        });
        let firmware_con = regs.read(IC_CON);
        let master =
            master_cfg(timings.bus_freq_hz, firmware_con).with(Con::SPEED, timings.con_speed);
        let mut func = Func(Func::TEN_BIT_ADDR.0 | DEFAULT_FUNCTIONALITY.0);
        let navi = cfg.flags().contains(Flags::MODEL_AMD_NAVI_GPU);
        if !navi {
            func |= Func::PROTOCOL_MANGLING;
        }
        let hw = HwInfo {
            comp_version,
            param1,
            geometry: Geometry {
                tx_fifo_depth,
                rx_fifo_depth,
                restart_en: master.is_set(Con::RESTART_EN),
                polling: cfg.flags().contains(Flags::POLLING),
                intr_mask_quirk: cfg.flags().contains(Flags::INTR_MASK),
            },
            timings,
            sda_hold: hold.value,
            sda_hold_too_old: hold.too_old,
            master_cfg: master,
            functionality: func,
        };
        Ok(Self {
            regs,
            cfg,
            hw,
            xfer: Transfer::new(0),
        })
    }

    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// `dev->flags`.
    #[inline]
    pub const fn quirks(&self) -> Flags {
        self.cfg.board.flags
    }
    /// The wait bounds.
    #[inline]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register region.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// What attach read and decided.
    #[inline]
    pub const fn info(&self) -> &HwInfo {
        &self.hw
    }
    /// The transfer state (for a caller driving [`service`](Self::service)).
    #[inline]
    pub const fn transfer_state(&self) -> &Transfer {
        &self.xfer
    }

    /// Reset and configure: `i2c_dw_init` (disable with abort, mask SMBus
    /// interrupts "to block storms from broken firmware", program the SCL
    /// counts, the SDA hold if any, `IC_TX_TL` at half the FIFO,
    /// `IC_RX_TL` 0 and `IC_CON`), then mask every interrupt as
    /// `i2c_dw_probe` does. Also the handoff from firmware: a controller
    /// left enabled or holding the bus is aborted and disabled first.
    // linux: i2c_dw_init(), i2c_dw_write_timings(), i2c_dw_configure_mode()
    pub async fn init<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.disable_inner(hal).await?;
        let r = &self.regs;
        r.write(IC_SMBUS_INTR_MASK, 0);
        let c = self.hw.timings.counts;
        r.write(IC_SS_SCL_HCNT, u32::from(c.ss_hcnt));
        r.write(IC_SS_SCL_LCNT, u32::from(c.ss_lcnt));
        r.write(IC_FS_SCL_HCNT, u32::from(c.fs_hcnt));
        r.write(IC_FS_SCL_LCNT, u32::from(c.fs_lcnt));
        r.write(IC_HS_SCL_HCNT, u32::from(c.hs_hcnt));
        r.write(IC_HS_SCL_LCNT, u32::from(c.hs_lcnt));
        if self.hw.sda_hold != 0 {
            r.write(IC_SDA_HOLD, self.hw.sda_hold);
        }
        r.write(IC_TX_TL, self.hw.geometry.tx_fifo_depth / 2);
        r.write(IC_RX_TL, 0);
        r.write(IC_CON, self.hw.master_cfg);
        self.write_intr_mask(0);
        if self.hw.sda_hold_too_old {
            log!(hal, Warn, "Hardware too old to adjust SDA hold time.");
        }
        if self.hw.timings.hs_fallback {
            log!(hal, Error, "High Speed not supported!");
        }
        log!(
            hal,
            Debug,
            "SS {}:{} FS {}:{} HS {}:{} SDA hold {:#x}, FIFO {}/{}",
            c.ss_hcnt,
            c.ss_lcnt,
            c.fs_hcnt,
            c.fs_lcnt,
            c.hs_hcnt,
            c.hs_lcnt,
            self.hw.sda_hold,
            self.hw.geometry.tx_fifo_depth,
            self.hw.geometry.rx_fifo_depth
        );
        Ok(())
    }

    /// Stop: `i2c_dw_disable`: disable (aborting a held bus), mask every
    /// interrupt, clear them. `Gone` if the controller left the bus.
    // linux: i2c_dw_disable()
    pub async fn disable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.disable_inner(hal).await?;
        self.write_intr_mask(0);
        // Not in Linux, which discards the value: all ones is a controller
        // that left while it was being stopped.
        if xfer::clear_all(&self.regs) {
            Ok(())
        } else {
            Err(Error::Gone)
        }
    }

    /// `__i2c_dw_write_intr_mask` outside a transfer.
    fn write_intr_mask(&self, mask: u32) {
        let val = if self.hw.geometry.polling { 0 } else { mask };
        self.regs.write(IC_INTR_MASK, Intr(val));
    }

    /// `__i2c_dw_disable`: if the master is holding the bus (`MST_ON_HOLD`
    /// or `MASTER_HOLD_TX_FIFO_EMPTY`) abort the transfer first (enabling
    /// for "10 times the signaling period" if needed, then `ABORT` and a
    /// bounded wait for it to clear), then write 0 to `IC_ENABLE` until
    /// `IC_ENABLE_STATUS` says disabled. Linux only warns when either
    /// wait runs out; so does this (only a vanished controller is an
    /// error; the timeout is an `Event::Ignored` for an observer).
    // linux: __i2c_dw_disable()
    async fn disable_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = &self.regs;
        let raw = r.read(IC_RAW_INTR_STAT);
        let st = r.read(IC_STATUS);
        let mut en = r.read(IC_ENABLE);
        if raw.is_all_ones() || st.is_all_ones() || en.is_all_ones() {
            return Err(Error::Gone);
        }
        let t = self.cfg.timeouts;
        let abort_needed =
            raw.is_set(Intr::MST_ON_HOLD) || st.is_set(Status::MASTER_HOLD_TX_FIFO_EMPTY);
        if abort_needed {
            if !en.is_set(Enable::ENABLE) {
                r.write(IC_ENABLE, Enable(0).with(Enable::ENABLE, 1));
                hal.sleep(us(enable_settle_us(self.hw.timings.bus_freq_hz)))
                    .await;
                en = en.with(Enable::ENABLE, 1);
            }
            r.write(IC_ENABLE, en.with(Enable::ABORT, 1));
            match wait::bit(
                hal,
                Wait::Abort,
                r,
                IC_ENABLE,
                Enable::ABORT,
                false,
                t.abort,
            )
            .await
            {
                Ok(_) => {}
                Err(Waited::Gone { .. }) => return Err(Error::Gone),
                Err(w) => {
                    log!(hal, Error, "timeout while trying to abort current transfer");
                    hw::ignore(hal, Wait::Abort, Err::<(), _>(w));
                }
            }
        }
        let res = wait::until(hal, Wait::Disable, t.disable, || {
            // __i2c_dw_disable_nowait
            r.write(IC_ENABLE, Enable(0));
            let s = r.read(IC_ENABLE_STATUS);
            if s == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (s & 1 == 0).then_some(Ok(()))
        })
        .await;
        self.xfer.set_active(false);
        match res {
            Ok(r) => r,
            Err(w) => {
                log!(hal, Warn, "timeout in disabling adapter");
                hw::ignore(hal, Wait::Disable, Err::<(), _>(w));
                Ok(())
            }
        }
    }

    /// `i2c_dw_wait_bus_not_busy`. Linux runs `i2c_recover_bus` on a
    /// timeout and checks once more; GPIO recovery is the caller's, so
    /// this only checks once more and reports the timeout.
    // linux: i2c_dw_wait_bus_not_busy()
    async fn wait_bus_not_busy<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let bound = self.cfg.timeouts.bus_idle;
        match wait::bit(
            hal,
            Wait::BusIdle,
            &self.regs,
            IC_STATUS,
            Status::ACTIVITY,
            false,
            bound,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(w) => {
                let e = Error::from(w);
                if e == Error::Gone || self.regs.read(IC_STATUS).is_set(Status::ACTIVITY) {
                    Err(e)
                } else {
                    Ok(())
                }
            }
        }
    }

    /// Check a transaction against `i2c_dw_msg_is_valid` and the adapter
    /// quirks before touching the bus.
    fn check(&self, msgs: &[Msg<'_>]) -> Result<()> {
        if self.cfg.flags().contains(Flags::MODEL_AMD_NAVI_GPU) {
            return Err(Unsupported::AmdNaviTransfer.into());
        }
        for (index, m) in msgs.iter().enumerate() {
            if m.is_empty() {
                return Err(Invalid::ZeroLength { index }.into());
            }
            if m.is_read() && m.flags.contains(MsgFlags::RECV_LEN) {
                let need = 1 + usize::from(m.flags.contains(MsgFlags::PEC));
                if m.len() < need {
                    return Err(Invalid::BufferTooSmall {
                        need,
                        have: m.len(),
                    }
                    .into());
                }
            }
        }
        Ok(())
    }

    /// `i2c_dw_msg_is_valid` for `msgs[idx]` within its part.
    fn msg_is_valid(&self, part: &[Msg<'_>], idx: usize, index: usize) -> Result<()> {
        if idx == 0 {
            return Ok(());
        }
        if part[idx - 1].addr != part[idx].addr {
            return Err(Invalid::AddressChange { index }.into());
        }
        if !self.cfg.emptyfifo_hold_master && part[idx - 1].is_read() == part[idx].is_read() {
            return Err(Invalid::NoRestart { index }.into());
        }
        Ok(())
    }

    /// Start a transaction (`__i2c_dw_xfer_one_part` up to the wait):
    /// reset the transfer state, wait for the bus to go idle, disable,
    /// program the target and enable. The caller then runs
    /// [`service`](Self::service) (polling) or, from its interrupt,
    /// [`IrqHandle::take_irq`] and [`on_irq`](Self::on_irq) until
    /// [`Progress::Done`], and calls [`end`](Self::end). `msgs` must not
    /// contain `I2C_M_STOP` splits: [`I2c::transfer`] does that.
    pub async fn begin<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &[Msg<'_>],
    ) -> Result<()> {
        self.xfer = Transfer::new(msgs.len());
        self.wait_bus_not_busy(hal).await?;
        self.disable_inner(hal).await?;
        self.xfer.program(&self.regs, &self.hw.geometry, msgs);
        Ok(())
    }

    /// One polling step of the transfer started by [`begin`](Self::begin)
    /// (sync, never waits).
    #[inline]
    pub fn service(&mut self, msgs: &mut [Msg<'_>]) -> Progress {
        self.xfer.service(&self.regs, &self.hw.geometry, msgs)
    }

    /// A handle for the interrupt context: the register block alone.
    /// Its [`take_irq`](IrqHandle::take_irq) says whether an interrupt is
    /// this controller's and silences the line; the owner of the
    /// transfer then applies the result with [`on_irq`](Self::on_irq).
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    /// [`IrqHandle::take_irq`] for a caller that keeps the controller
    /// itself in its interrupt context.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        xfer::take_irq(&self.regs)
    }

    /// Apply an interrupt [`take_irq`](IrqHandle::take_irq) found to the
    /// transfer started by [`begin`](Self::begin): clear it, move the
    /// transfer, unmask (sync, never waits).
    #[inline]
    pub fn on_irq(&mut self, irq: Irq, msgs: &mut [Msg<'_>]) -> Progress {
        self.xfer.on_irq(&self.regs, &self.hw.geometry, msgs, irq)
    }

    /// Finish a transaction after [`Progress::Done`]
    /// (`__i2c_dw_xfer_one_part`'s tail): if the master is still active
    /// ("controller active after xfer") wait for it, re-initialising if
    /// it stays active; otherwise disable at once. Then the outcome.
    pub async fn end<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let st = self.regs.read(IC_STATUS);
        if st.is_all_ones() {
            return Err(Error::Gone);
        }
        let mut active = false;
        if st.is_set(Status::MASTER_ACTIVITY) {
            let bound = self.cfg.timeouts.controller_idle;
            active = wait::bit(
                hal,
                Wait::ControllerIdle,
                &self.regs,
                IC_STATUS,
                Status::MASTER_ACTIVITY,
                false,
                bound,
            )
            .await
            .is_err();
        }
        if active {
            log!(hal, Error, "controller active after xfer, recovering");
            self.init(hal).await?;
        } else {
            // __i2c_dw_disable_nowait
            self.regs.write(IC_ENABLE, Enable(0));
            self.xfer.set_active(false);
        }
        let r = self.xfer.outcome();
        match r {
            Err(Error::Device(Fault::Abort(src))) => {
                for c in src.causes() {
                    if src.is_noack() {
                        log!(hal, Debug, "tx abort: {}", c.description());
                    } else {
                        log!(hal, Error, "tx abort: {}", c.description());
                    }
                }
            }
            Err(Error::Device(f)) => log!(hal, Error, "{f}"),
            _ => {}
        }
        r
    }

    /// One transaction up to a STOP (`__i2c_dw_xfer_one_part`), polled.
    async fn xfer_one_part<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        part: &mut [Msg<'_>],
    ) -> Result<()> {
        self.begin(hal, part).await?;
        let bound = self.cfg.timeouts.transfer;
        let regs = &self.regs;
        let geo = self.hw.geometry;
        let x = &mut self.xfer;
        let r = wait::until(hal, Wait::Transfer, bound, || {
            match x.service(regs, &geo, part) {
                Progress::Pending => None,
                Progress::Done => Some(Ok(())),
                Progress::Gone => Some(Err(Error::Gone)),
            }
        })
        .await;
        match r {
            Ok(Ok(())) => {}
            Ok(Err(e)) => return Err(e),
            Err(w) => {
                log!(hal, Error, "controller timed out");
                // i2c_recover_bus is the caller's; i2c_dw_init aborts and
                // disables the controller.
                self.init(hal).await?;
                return Err(w.into());
            }
        }
        let r = self.end(hal).await;
        if let Err(Error::Device(Fault::Abort(src))) = r
            && src.has(Cause::SdaStuckAtLow)
            && self.hw.master_cfg.is_set(Con::BUS_CLEAR_CTRL)
        {
            self.recover_sda_stuck(hal).await?;
        }
        r
    }

    /// `i2c_dw_xfer_common`: split at `I2C_M_STOP`, validate each part,
    /// run it.
    async fn xfer_common<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        let mut start = 0;
        while start < msgs.len() {
            let mut cnt = 1;
            loop {
                let part = &msgs[start..];
                self.msg_is_valid(part, cnt - 1, start + cnt - 1)?;
                if part[cnt - 1].flags.contains(MsgFlags::STOP) || start + cnt == msgs.len() {
                    break;
                }
                cnt += 1;
            }
            self.xfer_one_part(hal, &mut msgs[start..start + cnt])
                .await?;
            start += cnt;
        }
        Ok(())
    }

    /// The controller's own SDA-stuck recovery (`DW_apb_i2c` 2.02a, used
    /// when the firmware enabled `BUS_CLEAR_CTRL`): enable with
    /// `SDA_STUCK_RECOVERY_ENABLE`, wait for it to self-clear, check
    /// `SDA_STUCK_NOT_RECOVERED`, disable. Not in Linux, which relies on
    /// GPIO recovery (`i2c_generic_scl_recovery`, the caller's) and on
    /// AMD's firmware doing it; see the README.
    pub async fn recover_sda_stuck<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        log!(hal, Warn, "SDA stuck low, running bus clear");
        let r = &self.regs;
        r.write(
            IC_ENABLE,
            Enable(0)
                .with(Enable::ENABLE, 1)
                .with(Enable::SDA_STUCK_RECOVERY_ENABLE, 1),
        );
        let bound = self.cfg.timeouts.sda_recovery;
        let w = wait::bit(
            hal,
            Wait::SdaRecovery,
            r,
            IC_ENABLE,
            Enable::SDA_STUCK_RECOVERY_ENABLE,
            false,
            bound,
        )
        .await;
        let res = match w {
            Err(Waited::Gone { .. }) => return Err(Error::Gone),
            Err(w) => Err(w.into()),
            Ok(_) if r.read(IC_STATUS).is_set(Status::SDA_STUCK_NOT_RECOVERED) => {
                Err(Fault::BusStuck.into())
            }
            Ok(_) => Ok(()),
        };
        self.disable_inner(hal).await?;
        res
    }

    /// Recover after a fault the caller saw (a [`Wait::BusIdle`] timeout,
    /// [`Fault::BusStuck`], a transfer timeout): run the SDA-stuck
    /// recovery when the controller has it and the bus is stuck, then
    /// `i2c_dw_init`. The caller's GPIO recovery (`i2c_recover_bus`)
    /// belongs before this.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.hw.master_cfg.is_set(Con::BUS_CLEAR_CTRL)
            && self.regs.read(IC_STATUS).is_set(Status::ACTIVITY)
        {
            // Its outcome is the next step's to discover: init checks the
            // bus again.
            let r = self.recover_sda_stuck(hal).await;
            hw::ignore(hal, Wait::SdaRecovery, r);
        }
        self.init(hal).await
    }
}

/// The interrupt context's handle: the register block and nothing else
/// (`i2c_dw_isr_master`'s register half). Sync, never waits, no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
}

impl<M: Mmio> IrqHandle<M> {
    /// Is the interrupt this controller's? If so, the pending unmasked
    /// bits, with the line silenced until [`Controller::on_irq`].
    #[inline]
    pub fn take_irq(&self) -> Irq {
        xfer::take_irq(&self.regs)
    }
}

impl<M: Mmio> Adapter for Controller<M> {
    type Error = Error;
    #[inline]
    fn functionality(&self) -> Func {
        self.hw.functionality
    }
}

impl<M: Mmio> I2c for Controller<M> {
    /// `__i2c_transfer` (retry on arbitration loss within the adapter
    /// timeout) around `i2c_dw_xfer`.
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        self.check(msgs)?;
        let start = hal.now();
        let mut tries = 0;
        loop {
            let r = self.xfer_common(hal, msgs).await;
            let again = matches!(r, Err(Error::Device(Fault::Abort(src))) if src.kind() == ErrorKind::ArbitrationLost);
            if !again
                || tries >= self.cfg.retries
                || hal.now().since(start) > self.cfg.timeouts.transfer.limit
            {
                return r;
            }
            tries += 1;
        }
    }
}
