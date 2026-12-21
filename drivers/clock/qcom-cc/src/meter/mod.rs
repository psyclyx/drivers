//! Holi clock measurement. Linux clk-debug.c run_measurement,
//! clk_debug_mux_measure_rate and clk_debug_measure_get.
//!
//! Reserve the debug muxes and the XO reference before measuring. Hold
//! the measured clock's power domain and exclude rate changes. The caller
//! chooses whether to vote the clock on. Measuring a stopped clock can
//! legitimately return zero. After cancellation call [Meter::restore]
//! before releasing the reservation or removing power.
mod holi;
use crate::{
    Error, Fault, Invalid, Result, Wait,
    hardware::{check, read, update},
    regs::debug::{
        CBCR_ENA, CLR_CNT, CNT_EN, CPU_DEBUG_CLK_CTL, DISP_DEBUG_CBCR, DISP_DEBUG_CLK_CTL,
        DISP_DEBUG_DIV_CTL, GCC_DEBUG_CBCR, GCC_DEBUG_CLK_CTL, GCC_DEBUG_DIV_CTL, MCCC_PERIOD,
        MEASURE_CNT, MEASURE_CTL, MEASURE_STATUS, XO_DIV4_CBCR, XO_DIV4_CNT_DONE,
        XO_DIV4_TERM_CNT_MASK,
    },
};
use core::time::Duration;
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    time::{ms, us},
    wait,
};

/// XO divided by four in hertz on Holi.
pub const TCXO_DIV_4_HZ: u32 = 4_800_000;
/// Short reference window.
pub const SAMPLE_TICKS_1_MS: u32 = 0x1000;
/// Long reference window.
pub const SAMPLE_TICKS_27_MS: u32 = 0x2_0000;
const CPU_SELECT: u32 = 0x7f0;
const CPU_DIV: u32 = 0x7800;
const CONTROL: u32 = XO_DIV4_TERM_CNT_MASK | CNT_EN | CLR_CNT;

/// One measurable input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Global clock binding.
    Gcc(u16),
    /// Display clock binding.
    Display(u16),
    /// Shared L3 clock.
    L3,
    /// Performance cluster.
    Perf,
    /// Power cluster.
    Power,
    /// DRAM clock.
    Memory,
    /// Configuration NoC.
    Cnoc,
    /// IPA double-rate clock.
    Ipa2x,
    /// System NoC.
    Snoc,
    /// Key manager core.
    HwkmCore,
    /// Key manager bus.
    HwkmAhb,
    /// Public-key accelerator core.
    PkaCore,
    /// Public-key accelerator bus.
    PkaAhb,
}

/// Input to the GCC mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Global mux only.
    Direct,
    /// CPU debug selector.
    Cpu(u8),
    /// Display mux selector.
    Display(u8),
    /// Use independent period readout.
    Period,
}

/// Hardware path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Global selector.
    pub gcc: u16,
    /// Secondary mux or period path.
    pub path: Path,
    /// Combined fixed and programmed division.
    pub divider: u8,
}

/// Independent resource mappings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Windows<M> {
    /// Global clocks.
    pub gcc: M,
    /// Optional display block.
    pub display: Option<M>,
    /// Optional CPU clock block.
    pub cpu: Option<M>,
    /// Optional memory controller period block.
    pub memory: Option<M>,
}

/// Control bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Counter reset pulse, at least one microsecond.
    pub clear: Duration,
    /// Wait for one window including counter completion.
    pub sample: Bound,
}

impl Timeouts {
    /// Linux uses a one-microsecond clear pulse and spins on completion.
    /// Allow a 27.31 ms reference window plus device and scheduling latency.
    pub const LINUX: Self = Self {
        clear: us(1),
        sample: Bound::new(ms(50), us(50)),
    };
}
/// Hardware measurement parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Counter waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Holi timing.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}

/// Linux clk_debug_mux_measure_rate. Equal short and long counts
/// indicate no input transitions. Apply the path divider after rounding.
#[inline]
pub const fn frequency(short: u32, full: u32, divider: u8) -> Result<u64> {
    if short > MEASURE_CNT || full > MEASURE_CNT || divider == 0 {
        return Err(Error::Invalid(Invalid::Rate));
    }
    if short == full {
        return Ok(0);
    }
    let cycles = (full as u64 * 10 + 15) * TCXO_DIV_4_HZ as u64;
    let reference = SAMPLE_TICKS_27_MS as u64 * 10 + 35;
    Ok((cycles / reference) * divider as u64)
}
/// Convert the memory controller's measured period to hertz.
#[inline]
pub const fn memory_hz(period_ps: u32) -> Result<u64> {
    if period_ps == 0 {
        return Err(Error::Device(Fault::Period));
    }
    Ok(1_000_000_000_000 / period_ps as u64)
}

#[derive(Clone, Copy)]
struct Saved {
    path: Path,
    top: u32,
    div: u32,
    gate: u32,
    xo: u32,
    control: u32,
    leaf: [u32; 3],
}

fn set(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    update(m, r, mask, bits)?;
    check(m, r, mask, bits)
}

impl<M: Mmio> Windows<M> {
    fn cpu(&self) -> Result<&M> {
        self.cpu.as_ref().ok_or(Invalid::Input.into())
    }
    fn display(&self) -> Result<&M> {
        self.display.as_ref().ok_or(Invalid::Input.into())
    }
    fn memory(&self) -> Result<&M> {
        self.memory.as_ref().ok_or(Invalid::Input.into())
    }
    fn save(&self, path: Path) -> Result<Saved> {
        let leaf = match path {
            Path::Cpu(_) => [read(self.cpu()?, CPU_DEBUG_CLK_CTL)?, 0, 0],
            Path::Display(_) => {
                let d = self.display()?;
                [
                    read(d, DISP_DEBUG_CLK_CTL)?,
                    read(d, DISP_DEBUG_DIV_CTL)?,
                    read(d, DISP_DEBUG_CBCR)?,
                ]
            }
            Path::Direct => [0; 3],
            Path::Period => return Err(Invalid::Config.into()),
        };
        let m = &self.gcc;
        let control = read(m, MEASURE_CTL)?;
        if control & (CNT_EN | CLR_CNT) != 0 {
            return Err(Invalid::Measuring.into());
        }
        Ok(Saved {
            path,
            top: read(m, GCC_DEBUG_CLK_CTL)?,
            div: read(m, GCC_DEBUG_DIV_CTL)?,
            gate: read(m, GCC_DEBUG_CBCR)?,
            xo: read(m, XO_DIV4_CBCR)?,
            control,
            leaf,
        })
    }
    fn select(&self, r: Route) -> Result<()> {
        let m = &self.gcc;
        match r.path {
            Path::Cpu(sel) => {
                let cpu = self.cpu()?;
                set(
                    cpu,
                    CPU_DEBUG_CLK_CTL,
                    CPU_SELECT | CPU_DIV,
                    u32::from(sel) << 4,
                )?;
            }
            Path::Display(sel) => {
                let display = self.display()?;
                set(display, DISP_DEBUG_CLK_CTL, 0xff, u32::from(sel))?;
                set(display, DISP_DEBUG_DIV_CTL, 3, 3)?;
            }
            Path::Direct => {}
            Path::Period => return Err(Invalid::Config.into()),
        }
        set(m, GCC_DEBUG_CLK_CTL, 0x3ff, u32::from(r.gcc))?;
        set(m, GCC_DEBUG_DIV_CTL, 15, 0)?;
        match r.path {
            Path::Cpu(_) => set(self.cpu()?, CPU_DEBUG_CLK_CTL, CBCR_ENA, 1)?,
            Path::Display(_) => set(self.display()?, DISP_DEBUG_CBCR, CBCR_ENA, 1)?,
            _ => {}
        }
        set(m, GCC_DEBUG_CBCR, CBCR_ENA, 1)?;
        set(m, XO_DIV4_CBCR, CBCR_ENA, 1)
    }
}

/// Exclusive owner of a clock measurement transaction.
pub struct Meter<M> {
    maps: Windows<M>,
    cfg: Config,
    saved: Option<Saved>,
}
impl<M: Mmio> Meter<M> {
    /// Bind maps and validate the timeout policy without I/O.
    pub fn new(maps: Windows<M>, cfg: Config) -> Result<Self> {
        let t = cfg.timeouts;
        if t.clear < us(1) || t.sample.poll.is_zero() && !t.sample.limit.is_zero() {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            maps,
            cfg,
            saved: None,
        })
    }
    /// Active timing policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// A cancelled operation or failed restore needs attention.
    pub const fn pending(&self) -> bool {
        self.saved.is_some()
    }
    /// Stop the counter and return every owned field to its earlier value.
    /// Retry after an interrupted operation. Unrelated bits come from live reads.
    pub async fn restore(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let Some(s) = self.saved else {
            return Ok(());
        };
        let m = &self.maps.gcc;
        // A dropped future can leave reset asserted. Allow the entire
        // minimum pulse again, even if the first delay never ran.
        if read(m, MEASURE_CTL)? & CLR_CNT != 0 {
            wait::delay(h, self.cfg.timeouts.clear).await;
        }
        set(m, MEASURE_CTL, CONTROL, s.control)?;
        set(m, XO_DIV4_CBCR, CBCR_ENA, s.xo)?;
        set(m, GCC_DEBUG_CBCR, CBCR_ENA, 0)?;
        match s.path {
            Path::Cpu(_) => {
                set(
                    self.maps.cpu()?,
                    CPU_DEBUG_CLK_CTL,
                    CPU_SELECT | CPU_DIV | CBCR_ENA,
                    s.leaf[0],
                )?;
            }
            Path::Display(_) => {
                let d = self.maps.display()?;
                set(d, DISP_DEBUG_CBCR, CBCR_ENA, 0)?;
                set(d, DISP_DEBUG_CLK_CTL, 0xff, s.leaf[0])?;
                set(d, DISP_DEBUG_DIV_CTL, 3, s.leaf[1])?;
                set(d, DISP_DEBUG_CBCR, CBCR_ENA, s.leaf[2])?;
            }
            _ => {}
        }
        set(m, GCC_DEBUG_CLK_CTL, 0x3ff, s.top)?;
        set(m, GCC_DEBUG_DIV_CTL, 15, s.div)?;
        set(m, GCC_DEBUG_CBCR, CBCR_ENA, s.gate)?;
        self.saved = None;
        Ok(())
    }
    /// Run both XO windows, or take the independent MCCC period reading.
    /// Linux clk_debug_measure_get, with a bounded completion deadline.
    pub async fn measure(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        source: Source,
    ) -> Result<u64> {
        if self.pending() {
            return Err(Invalid::Measuring.into());
        }
        let r = source.route()?;
        if r.path == Path::Period {
            return memory_hz(read(self.maps.memory()?, MCCC_PERIOD)?);
        }
        self.saved = Some(self.maps.save(r.path)?);
        let result = self.run(h, r).await;
        if !matches!(result, Err(Error::Gone)) {
            self.restore(h).await?;
        }
        result
    }
    async fn run(&self, h: &(impl Sleep + Diag + ?Sized), r: Route) -> Result<u64> {
        self.maps.select(r)?;
        let short = self.sample(h, SAMPLE_TICKS_1_MS).await?;
        let full = self.sample(h, SAMPLE_TICKS_27_MS).await?;
        frequency(short, full, r.divider)
    }
    async fn sample(&self, h: &(impl Sleep + Diag + ?Sized), ticks: u32) -> Result<u32> {
        let m = &self.maps.gcc;
        let t = self.cfg.timeouts;
        set(m, MEASURE_CTL, CNT_EN, 0)?;
        update(m, MEASURE_CTL, CLR_CNT, CLR_CNT)?;
        wait::delay(h, t.clear).await;
        set(m, MEASURE_CTL, CLR_CNT, 0)?;
        set(m, MEASURE_CTL, XO_DIV4_TERM_CNT_MASK, ticks)?;
        set(m, MEASURE_CTL, CNT_EN, CNT_EN)?;
        wait::bit(
            h,
            Wait::Measure,
            m,
            MEASURE_STATUS,
            XO_DIV4_CNT_DONE,
            true,
            t.sample,
        )
        .await?;
        set(m, MEASURE_CTL, CNT_EN, 0)?;
        Ok(read(m, MEASURE_STATUS)? & MEASURE_CNT)
    }
}
