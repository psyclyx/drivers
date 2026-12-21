//! Capabilities and caller-owned integration policy.
//! linux: sde_hw_rotator_hw_rev_init and sde_hw_rotator_parse_dt.
use crate::{Invalid, MAX_DIMENSION, Policy, Result, Unsupported};
use hw::{
    Bound,
    time::{ms, us},
};

/// Immutable capabilities read from the two hardware identities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    mdss: u32,
    top: u32,
}
impl Capabilities {
    /// Decode known MDSS and rotator major/minor pairs. Low 16 bits
    /// identify steppings and are retained for diagnostics.
    pub fn detect(mdss: u32, top: u32) -> Result<Self> {
        if !matches!(
            mdss >> 16,
            0x3000 | 0x4000 | 0x4001 | 0x5000 | 0x5002..=0x5004 | 0x6000 | 0x6003 | 0x6006 | 0x6009
        ) {
            return Err(Unsupported::Mdss(mdss).into());
        }
        if !matches!(top >> 16, 0x1000 | 0x1001) {
            return Err(Unsupported::Revision(top).into());
        }
        Ok(Self { mdss, top })
    }
    /// Complete MDSS revision.
    pub const fn mdss(self) -> u32 {
        self.mdss
    }
    /// Complete ROTTOP revision.
    pub const fn top(self) -> u32 {
        self.top
    }
    pub(crate) const fn version(self) -> u32 {
        self.mdss >> 16
    }
    pub(crate) const fn legacy(self) -> bool {
        self.version() == 0x3000
    }
    /// Stream-buffer input to the display pipeline.
    pub const fn inline(self) -> bool {
        matches!(
            self.version(),
            0x4000 | 0x4001 | 0x5000 | 0x5002 | 0x5003 | 0x6000
        )
    }
    /// UBWC generation or zero on uncompressed parts.
    pub const fn ubwc(self) -> u8 {
        match self.version() {
            0x4000 | 0x4001 | 0x5002..=0x5004 => 2,
            0x5000 => 3,
            0x6000 => 4,
            _ => 0,
        }
    }
    /// Separate hardware completion counters.
    pub const fn counters(self) -> bool {
        self.version() >= 0x5000
    }
    /// 3:2 decimation.
    pub const fn fractional(self) -> bool {
        self.top != 0x1000_0000
    }
}

/// Job dispatch transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// One job at a time using direct register writes.
    Direct,
    /// Hardware register DMA with two eight-slot command RAM rings.
    RegisterDma,
}

/// Read or write request policy for one master.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Client {
    /// Enable amortized prefetch on tiled addresses and metadata.
    pub prefetch: bool,
    /// Low and high halves of the request LUT.
    pub request: Option<[u32; 2]>,
    /// Danger watermark LUT.
    pub danger: Option<u32>,
    /// Safe watermark LUT.
    pub safe: Option<u32>,
}
/// Per-path request tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Qos {
    /// SSPP read client.
    pub input: Client,
    /// WB write client.
    pub output: Client,
}
/// Mapping from each internal priority to a bus class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Remap {
    /// Leave remappers under parent control.
    #[default]
    Parent,
    /// Two bits per XIN and priority.
    Four([u8; 4]),
    /// Three bits per XIN and priority, both request and level banks.
    Eight([u8; 8]),
}
/// Static or calculated VBIF outstanding transaction limits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Limits {
    /// Read limit, zero to preserve the integration's initial value.
    pub read: u8,
    /// Write limit, zero to preserve the integration's initial value.
    pub write: u8,
}
impl Limits {
    /// Independent read and write limits.
    pub const fn new(read: u8, write: u8) -> Self {
        Self { read, write }
    }
}
/// VBIF configuration. The parent supplies read and write client IDs
/// and serializes shared register access against display controllers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interface {
    /// Fetch XIN, less than 16.
    pub input: u8,
    /// Writeback XIN, less than 16.
    pub output: u8,
    /// Per-client memory type fields, input then output.
    pub memory: Option<[u8; 2]>,
    /// QoS remap registers.
    pub remap: Remap,
    /// Maximum outstanding request policy.
    pub limits: Limits,
    /// Write gathering for the output XIN.
    pub gather: bool,
    /// Force clocks throughout operation on a dedicated VBIF.
    pub always_on: bool,
}
impl Interface {
    /// Preserve parent priorities and limits by default.
    pub const fn new(input: u8, output: u8) -> Self {
        Self {
            input,
            output,
            memory: None,
            remap: Remap::Parent,
            limits: Limits::new(0, 0),
            gather: false,
            always_on: false,
        }
    }
    pub(crate) fn validate(self) -> bool {
        self.input < 16
            && self.output < 16
            && self.input != self.output
            && self.memory.is_none_or(|m| m[0] < 8 && m[1] < 8)
            && match self.remap {
                Remap::Four(m) => m.iter().all(|p| *p < 4),
                Remap::Eight(m) => m.iter().all(|p| *p < 8),
                Remap::Parent => true,
            }
    }
}
/// Timeout and polling policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Software reset assertion period, at least 10 ms.
    pub reset: core::time::Duration,
    /// Offline frame or idle wait.
    pub frame: Bound,
    /// Inline trigger and display completion.
    pub inline: Bound,
    /// XIN halt and drain.
    pub halt: Bound,
}
impl Timeouts {
    /// KOFF_TIMEOUT, KOFF_TIMEOUT_SBUF and XIN_HALT_TIMEOUT_US.
    pub const LINUX: Self = Self {
        reset: ms(10),
        frame: Bound::new(ms(336), us(100)),
        inline: Bound::new(ms(10_000), ms(1)),
        halt: Bound::new(us(0x4000), ms(1)),
    };
}
/// Immutable caller policy and hardware integration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Direct or register DMA operation.
    pub mode: Mode,
    /// VBIF ownership.
    pub interface: Interface,
    /// Maximum source line width.
    pub line_width: u16,
    /// Highest DRAM bank field (two bits).
    pub highest_bank: u8,
    /// UBWC 2.0 minimum access length field (two bits).
    pub minimum_access: u8,
    /// UBWC 2.0 bank swizzle.
    pub swizzle: bool,
    /// Set of system cache slice IDs granted for inline output.
    pub slices: u32,
    /// Offline request policy.
    pub offline: Qos,
    /// Inline request policy.
    pub inline: Qos,
    /// Frame, bus and clock policy.
    pub performance: Policy,
    /// Wait policy.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux defaults and no implicit inline cache grant.
    pub const fn new(mode: Mode, interface: Interface) -> Self {
        let c = Client {
            prefetch: false,
            request: None,
            danger: None,
            safe: None,
        };
        let qos = Qos {
            input: c,
            output: c,
        };
        Self {
            mode,
            interface,
            line_width: 4096,
            highest_bank: 0,
            minimum_access: 0,
            swizzle: false,
            slices: 0,
            offline: qos,
            inline: qos,
            performance: Policy::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }
    pub(crate) fn validate(&self) -> Result<()> {
        if self.timeouts.reset < ms(10)
            || !self.interface.validate()
            || self.line_width == 0
            || u32::from(self.line_width) > MAX_DIMENSION
            || self.highest_bank > 3
            || self.minimum_access > 3
            || !self.performance.valid()
        {
            return Err(Invalid::Config.into());
        }
        for b in [
            self.timeouts.frame,
            self.timeouts.inline,
            self.timeouts.halt,
        ] {
            if b.poll.is_zero() && !b.limit.is_zero() {
                return Err(Invalid::Config.into());
            }
        }
        Ok(())
    }
}
