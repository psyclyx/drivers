//! Non-secure ICE lifecycle.
//! linux: `drivers/soc/qcom/crypto-qti-common.c`.

use crate::{Error, Fault, Invalid, Result, Unsupported, Wait, hwkm, read, regs as r};
use hw::time::{ms, us};
use hw::{Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Reg, lifecycle, wait};

/// ICE startup bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum BIST duration and polling interval.
    pub bist: Bound,
}

impl Timeouts {
    /// linux: `ice_wait_bist_status()` checks 100 times, 50 µs apart.
    pub const LINUX: Self = Self {
        bist: Bound::new(ms(5), us(50)),
    };
}

/// Engine policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Startup bounds.
    pub timeouts: Timeouts,
    /// Unmask the documented non-secure stream errors after a good BIST.
    pub interrupts: bool,
    /// Accept hardware-wrapped keys through the key manager slave
    /// (`qcom,ice-use-hwkm`). Raw keys are then refused by the engine.
    pub wrapped_keys: bool,
}

impl Config {
    /// Start with non-secure errors enabled.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        interrupts: true,
        wrapped_keys: false,
    };

    /// ICE 4 with its key manager, as SM8850 storage uses it. The device
    /// tree gives the host no ICE interrupt.
    pub const WRAPPED: Self = Self {
        timeouts: Timeouts::LINUX,
        interrupts: false,
        wrapped_keys: true,
    };
}

/// Hardware identification. The version lives on ICE, independently
/// of the storage host's version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version {
    /// Major revision.
    pub major: u8,
    /// Minor revision.
    pub minor: u8,
    /// Step.
    pub step: u16,
}

impl Version {
    /// linux: `ice_check_version()`.
    pub const fn decode(value: u32) -> Result<Self> {
        let major = (value >> 24) as u8;
        if major < 3 {
            Err(Error::Unsupported(Unsupported::Version(value)))
        } else {
            Ok(Self {
                major,
                minor: (value >> 16) as u8,
                step: value as u16,
            })
        }
    }
    /// linux: `ice_check_fuse_setting()`. ICE 3.2 and later 3.x no
    /// longer expose this register.
    pub const fn has_fuses(self) -> bool {
        !(self.major == 3 && self.minor >= 2)
    }
}

/// Lifecycle of the non-secure interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No registers touched.
    Attached,
    /// Testing. A cancelled start must be repeated before I/O.
    Testing,
    /// Hardware ready for host enable and keyslot restoration.
    Ready,
    /// Masked for power removal.
    Stopped,
    /// Quiesce and reset the host before retry.
    Failed,
}

hw::staged! {
    State {
        Attached => Attached,
        Testing => Reset,
        Ready => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Control context, serialized by the host owner.
pub struct Engine<M> {
    mmio: M,
    config: Config,
    state: State,
    version: Option<Version>,
    mask_touched: bool,
}

impl<M: Mmio> Engine<M> {
    /// The caller keeps power and clocks enabled across every operation.
    pub const fn new(mmio: M, config: Config) -> Self {
        Self {
            mmio,
            config,
            state: State::Attached,
            version: None,
            mask_touched: false,
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Version read during the last start.
    pub const fn version(&self) -> Option<Version> {
        self.version
    }
    /// Return the ICE window.
    pub fn into_inner(self) -> M {
        self.mmio
    }
    /// Slot programming with wrapped keys. Requires a started engine
    /// configured with [`Config::wrapped_keys`].
    pub fn wrapped_slots<F>(&self, firmware: F) -> Result<hwkm::Slots<M, F>>
    where
        M: Clone,
    {
        let version = match (self.state, self.version) {
            (State::Ready, Some(v)) if self.config.wrapped_keys => v,
            _ => return Err(Invalid::KeyManager.into()),
        };
        hwkm::Slots::new(self.mmio.clone(), firmware, hwkm::require(version)?)
    }
    /// Clone the register handle for the interrupt context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            mmio: self.mmio.clone(),
            mask: if self.config.interrupts {
                r::ICE_NON_SEC_IRQ_MASK
            } else {
                0
            },
        }
    }

    fn set<H: Barrier + ?Sized>(&self, h: &H, reg: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
        // An all-ones mask is a valid fully masked state. Confirm
        // presence at a register that cannot legally read all ones.
        let current = || -> Result<u32> {
            if reg.offset != r::ICE_REGS_NON_SEC_IRQ_MASK.offset {
                return read(&self.mmio, reg);
            }
            let v = self.mmio.read(reg);
            if v == u32::MAX {
                read(&self.mmio, r::ICE_REGS_VERSION)?;
            }
            Ok(v)
        };
        let old = current()?;
        self.mmio.write(reg, (old & !mask) | (bits & mask));
        h.fence(Fence::Full);
        if current()? & mask != bits & mask {
            return Err(Fault::Write(reg.offset).into());
        }
        Ok(())
    }

    /// linux: `crypto_qti_init_crypto()`, `crypto_qti_enable()`.
    /// Safe to repeat after a storage-host reset. Reprogram keys only
    /// after this succeeds.
    pub async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        lifecycle::enter(h, &mut self.state, State::Testing);
        self.version = None;
        let result = self.configure(h).await;
        self.finish(h, result, State::Ready)
    }

    async fn configure<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        let version = Version::decode(read(&self.mmio, r::ICE_REGS_VERSION)?)?;
        self.version = Some(version);
        if version.has_fuses() {
            let fuse = read(&self.mmio, r::ICE_REGS_FUSE_SETTING)?;
            if fuse & r::RESTRICTED != 0 {
                return Err(Unsupported::Fuses(fuse).into());
            }
        }
        self.set(
            h,
            r::ICE_REGS_ADVANCED_CONTROL,
            r::ADVANCED_ENABLE,
            r::ADVANCED_ENABLE,
        )?;
        let generation = if self.config.wrapped_keys {
            let g = hwkm::require(version)?;
            hwkm::select(&self.mmio, h, g)?;
            Some(g)
        } else {
            None
        };
        let status = wait::field(
            h,
            Wait::Bist,
            &self.mmio,
            r::ICE_REGS_BIST_STATUS,
            Field::range(28, 31),
            0,
            self.config.timeouts.bist,
        )
        .await?;
        if status != 0 {
            return Err(Fault::SelfTest(status).into());
        }
        if let Some(g) = generation {
            hwkm::open(&self.mmio, h, g)?;
        }
        // Only ICE 3 documents these registers (`crypto-qti-ice-regs.h`).
        // `ice.c`, which also drives ICE 4, never touches them.
        if version.major > 3 && !self.config.interrupts {
            return Ok(());
        }
        self.mask_touched = true;
        self.mask(h, !self.config.interrupts)
    }
    fn mask<H: Barrier + ?Sized>(&self, h: &H, masked: bool) -> Result<()> {
        let mask = r::ICE_NON_SEC_IRQ_MASK;
        self.set(
            h,
            r::ICE_REGS_NON_SEC_IRQ_MASK,
            mask,
            if masked { mask } else { 0 },
        )
    }
    /// linux: `crypto_qti_disable()`. The host drained requests and
    /// disabled crypto descriptors before this call.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Ok(());
        }
        // A rejected revision or fuse check grants no register access.
        let result = if self.mask_touched {
            self.mask(h, true)
        } else {
            Ok(())
        };
        if result.is_ok() {
            self.mask_touched = false;
        }
        self.finish(h, result, State::Stopped)
    }
    fn finish<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        result: Result<()>,
        success: State,
    ) -> Result<()> {
        lifecycle::enter(
            h,
            &mut self.state,
            if result.is_ok() {
                success
            } else {
                State::Failed
            },
        );
        result
    }
}

/// Acknowledged non-secure ICE status. Any set bit requires the owner
/// to stop submissions and fail the affected I/O.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq(pub u32);

/// Interrupt context. Does not borrow the engine.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    mask: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge just the enabled stream errors.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let pending = read(&self.mmio, r::ICE_REGS_NON_SEC_IRQ_STTS)? & self.mask;
        if pending != 0 {
            self.mmio.write(r::ICE_REGS_NON_SEC_IRQ_CLR, pending);
        }
        Ok(Irq(pending))
    }
}
