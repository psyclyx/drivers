//! Bounds-checked firmware statistics. Offsets in the header take
//! precedence over structure placement. linux: tz_log.c, tzdbg_t,
//! hypdbg_t and the _disp_tz_* and _disp_hyp_* accessors.
use crate::{Cursor, Error, Fault, Features, Invalid, Result, Ring, Unsupported, Width};

/// Host-visible firmware region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Public TrustZone diagnostics.
    Monitor,
    /// Hypervisor diagnostics with an embedded cursor.
    Hypervisor,
}

/// Entry and corresponding exit count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Count {
    /// Entry counter.
    pub entry: u32,
    /// Exit counter.
    pub exit: u32,
}
/// Per-CPU power counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cpu {
    /// Warm boots.
    pub warm: Count,
    /// Power collapse.
    pub collapse: Option<Count>,
    /// PSCI calls.
    pub psci: Option<Count>,
    /// Last reset cause and reset count.
    pub reset: Option<(u32, u32)>,
    /// HP PIR and alternate HP PIR.
    pub wake: Option<(u32, u32)>,
}
/// Fixed-width VM record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vm {
    /// VM ID.
    pub id: u8,
    /// Seven-byte firmware label. May lack a NUL.
    pub name: [u8; 7],
}
/// Public interrupt accounting record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interrupt {
    /// Interrupt number.
    pub number: u32,
    /// Raw type and flags.
    pub info: u16,
    /// Firmware availability field.
    pub available: u8,
    /// Sixteen-byte firmware label.
    pub name: [u8; 16],
    /// Counts, zero for CPUs above the reported limit.
    pub counts: [u64; 8],
}

/// Layout metadata only. Accessors on [`Snapshot`] never follow
/// pointers out of the supplied region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Firmware magic.
    pub magic: u32,
    /// Diagnostic version (TZ only).
    pub version: Option<u32>,
    /// Implemented CPU count.
    pub cpus: u8,
    /// Stage-2 fault count (hypervisor only).
    pub faults: Option<u32>,
    /// Number of interrupt records.
    pub interrupts: u8,
    /// Number of VM label slots, including empty entries.
    pub vms: u8,
}

const BAD: Error = Error::Device(Fault::Layout);
fn u32_at(b: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(b[offset..offset + 4].try_into().unwrap())
}
fn count(b: &[u8], p: usize) -> Count {
    Count {
        entry: u32_at(b, p),
        exit: u32_at(b, p + 4),
    }
}
fn cpus(n: u32) -> Result<u8> {
    if (1..=8).contains(&n) {
        Ok(n as u8)
    } else {
        Err(BAD)
    }
}
fn fits(lo: usize, len: usize, hi: usize) -> bool {
    lo.is_multiple_of(4) && lo <= hi && len <= hi - lo
}
fn region(b: &[u8], first: usize, len: usize) -> Result<&[u8]> {
    b.get(first..).and_then(|t| t.get(..len)).ok_or(BAD)
}

/// Read-only borrowed snapshot. Firmware may publish non-text bytes.
pub struct Snapshot<'a> {
    b: &'a [u8],
    header: Header,
    features: Features,
    ring: Option<Ring<'a>>,
    legacy: &'a [u8],
    position: Option<(usize, Width)>,
}
impl<'a> Snapshot<'a> {
    /// Parse a host-copied diagnostic image. Validates every indexed
    /// record before any table accessor becomes available.
    pub fn parse(b: &'a [u8], source: Source, features: Features) -> Result<Self> {
        if b.len() < 40 || b.len() > u32::MAX as usize || matches!(u32_at(b, 0), 0 | u32::MAX) {
            return Err(BAD);
        }
        match source {
            Source::Monitor if features.sealed => Err(Unsupported::Sealed.into()),
            Source::Monitor => Self::monitor(b, features),
            Source::Hypervisor => Self::hypervisor(b, features),
        }
    }
    fn monitor(b: &'a [u8], features: Features) -> Result<Self> {
        let version = u32_at(b, 4);
        let cpus = cpus(u32_at(b, 8))?;
        let n = usize::from(cpus);
        let vm = u32_at(b, 12) as usize;
        let boot = u32_at(b, 16) as usize;
        let reset = u32_at(b, 20) as usize;
        let irq = u32_at(b, 24) as usize;
        let start = u32_at(b, 28) as usize;
        let length = u32_at(b, 32) as usize;
        let wake = u32_at(b, 36) as usize;
        let width = features.width();
        let rotating = version >> 16 > 2;
        // linux: _disp_tz_log_stats_legacy reads a C string at ring_off
        // without consulting ring_len. Honor any declared limit and bound
        // an omitted legacy length by the approved mapping.
        let bytes = if !rotating && length == 0 {
            b.get(start..).ok_or(BAD)?
        } else {
            region(b, start, length)?
        };
        let end = start
            .checked_sub(if rotating { width.bytes() } else { 0 })
            .ok_or(BAD)?;
        if version == u32::MAX
            || vm < 40
            || !fits(vm, 0, boot)
            || !(boot - vm).is_multiple_of(8)
            || (boot - vm) / 8 > 16
            || !fits(boot, n * features.boot_stride(), reset)
            || !fits(reset, n * 8 + 4, irq)
            || !fits(irq, 0, end)
            || !end.is_multiple_of(4)
        {
            return Err(BAD);
        }
        // linux: _disp_tz_interrupt_stats reads the preceding word.
        // The illustrative C aggregate may pad before the IRQ array.
        // It loops over as many as there are. V9.1 on SM4350 has room for 64.
        let interrupts = u32_at(b, irq - 4);
        if interrupts > u32::from(u8::MAX) {
            return Err(BAD);
        }
        let irq_bytes = interrupts as usize * features.irq_stride();
        if wake == 0 {
            if !fits(irq, irq_bytes, end) {
                return Err(BAD);
            }
        } else if !fits(irq, irq_bytes, wake) || !fits(wake, n * 8, end) {
            return Err(BAD);
        }
        let header = Header {
            magic: u32_at(b, 0),
            version: Some(version),
            cpus,
            faults: None,
            interrupts: interrupts as u8,
            vms: ((boot - vm) / 8) as u8,
        };
        let (ring, legacy, position) = if rotating {
            (
                Some(Ring::new(width, width.position(&b[end..start])?, bytes)?),
                &[][..],
                Some((end, width)),
            )
        } else {
            let text = bytes.split(|c| *c == 0).next().unwrap_or_default();
            (None, text, None)
        };
        Ok(Self {
            b,
            header,
            features,
            ring,
            legacy,
            position,
        })
    }
    fn hypervisor(b: &'a [u8], features: Features) -> Result<Self> {
        let cpus = cpus(u32_at(b, 4))?;
        let start = u32_at(b, 8) as usize;
        if !fits(24, usize::from(cpus) * 8, start) || !start.is_multiple_of(4) {
            return Err(BAD);
        }
        let bytes = b.get(start..).ok_or(BAD)?;
        let width = Width::Short;
        let ring = Ring::new(width, width.position(&b[12..])?, bytes)?;
        let header = Header {
            magic: u32_at(b, 0),
            version: None,
            cpus,
            faults: Some(u32_at(b, 20)),
            interrupts: 0,
            vms: 0,
        };
        Ok(Self {
            b,
            features,
            ring: Some(ring),
            legacy: &[],
            header,
            position: Some((12, width)),
        })
    }
    /// Validated record counts and identity.
    pub const fn header(&self) -> Header {
        self.header
    }
    /// Access per-core accounting without exposing implementation-specific
    /// firmware jump fields.
    pub fn cpu(&self, id: u8) -> Result<Cpu> {
        if id >= self.header.cpus {
            return Err(Invalid::Index.into());
        }
        let b = self.b;
        let i = usize::from(id);
        if self.header.version.is_none() {
            return Ok(Cpu {
                warm: count(b, 24 + i * 8),
                collapse: None,
                psci: None,
                reset: None,
                wake: None,
            });
        }
        let boot = u32_at(b, 16) as usize + i * self.features.boot_stride();
        let reset = u32_at(b, 20) as usize + i * 8;
        let wake = u32_at(b, 36) as usize;
        Ok(Cpu {
            warm: count(b, boot),
            collapse: Some(count(b, boot + 8)),
            psci: (self.features.boot_stride() == 40).then(|| count(b, boot + 16)),
            reset: Some((u32_at(b, reset), u32_at(b, reset + 4))),
            wake: (wake != 0).then(|| (u32_at(b, wake + i * 8), u32_at(b, wake + i * 8 + 4))),
        })
    }
    /// Available VM labels only. Names are length delimited.
    pub fn vms(&self) -> impl Iterator<Item = Vm> + '_ {
        let start = if self.header.vms == 0 {
            0
        } else {
            u32_at(self.b, 12) as usize
        };
        self.b[start..start + usize::from(self.header.vms) * 8]
            .as_chunks::<8>()
            .0
            .iter()
            .filter(|v| v[0] != 255)
            .map(|v| Vm {
                id: v[0],
                name: v[1..].try_into().unwrap(),
            })
    }
    /// Read a variable-width interrupt record. Keep all 64 bits on
    /// earlier firmware.
    pub fn interrupt(&self, id: u8) -> Result<Interrupt> {
        if id >= self.header.interrupts {
            return Err(Invalid::Index.into());
        }
        let stride = self.features.irq_stride();
        let p = u32_at(self.b, 24) as usize + usize::from(id) * stride;
        let b = &self.b[p..p + stride];
        let mut counts = [0; 8];
        for (i, dst) in counts[..usize::from(self.header.cpus)]
            .iter_mut()
            .enumerate()
        {
            *dst = if stride == 88 {
                u64::from_le_bytes(b[24 + 8 * i..32 + 8 * i].try_into().unwrap())
            } else {
                u64::from(u32_at(b, 24 + 4 * i))
            };
        }
        Ok(Interrupt {
            number: u32_at(b, 4),
            info: u16::from_le_bytes([b[0], b[1]]),
            available: b[2],
            name: b[8..24].try_into().unwrap(),
            counts,
        })
    }
    /// Get the wrap-aware log reader.
    pub fn ring(&self) -> Result<Ring<'a>> {
        self.ring.ok_or(Unsupported::Legacy.into())
    }
    /// Single NUL-terminated diagnostic on legacy firmware.
    pub fn legacy(&self) -> Option<&'a [u8]> {
        self.ring.is_none().then_some(self.legacy)
    }
    pub(crate) fn position(&self) -> Option<(usize, Width, Cursor)> {
        self.position
            .zip(self.ring)
            .map(|((off, w), r)| (off, w, r.end()))
    }
}
