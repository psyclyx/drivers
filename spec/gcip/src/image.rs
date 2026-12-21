//! Google common signed image formats and packed IOMMU descriptions.
//!
//! linux: gcip-common-image-header.h, gcip-image-config.h,
//! gcip-image-config.c. Parsing never grants access. The caller must
//! authenticate metadata and match every request to granted memory.
use crate::{Error, Result};
use hw::ByteSource;

/// Standard GSA header length.
pub const STANDARD: usize = 4096;
/// Header length for post-quantum images.
pub const EXTENDED: usize = 5 * STANDARD;
/// Number of fixed IOMMU slots.
pub const FIXED: usize = 18;
/// Number of entries backed by host-provided memory.
pub const DYNAMIC: usize = 5;
/// Bytes in one packed image configuration.
pub const CONFIG: usize = 256;
/// Upper bound on addressable physical or device bytes.
pub const LIMIT: u64 = 1 << 36;
/// Encoded mapping granularity, independent of the host page size.
pub const PAGE: u32 = 4096;

const LEGACY: usize = 1024;
const RDO: usize = 4 + 4 * 512 + 96;
const PQ: usize = RDO + 2 * (7856 + 60);

/// Coprocessor family magic from gxp-firmware-loader.h and edgetpu-firmware.h.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Target {
    /// DSP or DSP management controller.
    Dsp = 0x4650_5344,
    /// Tensor processor.
    Tpu = 0x4655_5054,
}

/// Location and shape of the signed metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub enum Generation {
    /// First common format, 32-byte body digest.
    Legacy1,
    /// Second common format, 64-byte body digest.
    Legacy2,
    /// Delegated signing.
    Rdo,
    /// Extended post-quantum signing.
    Pq,
}
impl Generation {
    /// Size of the metadata and authentication area.
    #[inline]
    pub const fn header(self) -> usize {
        if matches!(self, Self::Pq) {
            EXTENDED
        } else {
            STANDARD
        }
    }
    /// Offset of the target magic within the header.
    #[inline]
    pub const fn magic(self) -> usize {
        match self {
            Self::Legacy1 | Self::Legacy2 => LEGACY,
            Self::Rdo => RDO,
            Self::Pq => PQ,
        }
    }
    /// Offset of the packed 256-byte configuration.
    #[inline]
    pub const fn config(self) -> usize {
        self.magic()
            + match self {
                Self::Legacy1 => 32 + 32 + 32 + 256,
                Self::Legacy2 => 32 + 64 + 32 + 256,
                Self::Rdo | Self::Pq => 56 + 64 + 20 + 256,
            }
    }
    fn detect(data: &[u8], target: Target) -> Result<Self> {
        if data.len() < STANDARD {
            return Err(Error::Length);
        }
        let found = |offset: usize| {
            data.get(offset..offset + 4) == Some(&(target as u32).to_le_bytes()[..])
        };
        match data.u32_at(0) {
            1 if found(RDO) => Ok(Self::Rdo),
            2 if found(PQ) => Ok(Self::Pq),
            _ if found(LEGACY) => match data.u32_at(LEGACY + 4) {
                1 => Ok(Self::Legacy1),
                2 => Ok(Self::Legacy2),
                _ => Err(Error::Header),
            },
            _ => Err(Error::Header),
        }
    }
}

/// Borrowed firmware envelope and validated mapping metadata.
#[derive(Clone)]
pub struct Image<'a> {
    target: Target,
    generation: Generation,
    header: &'a [u8],
    body: &'a [u8],
    config: Config,
}
impl core::fmt::Debug for Image<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Image")
            .field("target", &self.target)
            .field("generation", &self.generation)
            .field("body_bytes", &self.body.len())
            .finish_non_exhaustive()
    }
}
impl<'a> Image<'a> {
    /// Parse an image for one expected target. Neither the signature
    /// nor any embedded physical range is trusted by this operation.
    pub fn parse(data: &'a [u8], target: Target) -> Result<Self> {
        let generation = Generation::detect(data, target)?;
        let (header, body) = data
            .split_at_checked(generation.header())
            .ok_or(Error::Length)?;
        if body.is_empty() || body.len() > u32::MAX as usize {
            return Err(Error::Length);
        }
        let config = Config::parse(header.array_at(generation.config()))?;
        Ok(Self {
            target,
            generation,
            header,
            body,
            config,
        })
    }
    /// Target identified by the image magic.
    pub const fn target(&self) -> Target {
        self.target
    }
    /// Header generation.
    pub const fn generation(&self) -> Generation {
        self.generation
    }
    /// Metadata, signatures and public keys, in wire order.
    pub const fn header(&self) -> &'a [u8] {
        self.header
    }
    /// Return a header suitable for the standard 4 KiB load command.
    pub fn standard_header(&self) -> Result<&'a [u8; STANDARD]> {
        self.header.try_into().map_err(|_| Error::Header)
    }
    /// Firmware bytes to stage, derived from the file extent.
    pub const fn body(&self) -> &'a [u8] {
        self.body
    }
    /// Header length field, for the authentication service. The host
    /// always bounds memory copies by the actual file and destination.
    pub fn declared(&self) -> u32 {
        self.header.u32_at(self.generation.magic() + 12)
    }
    /// Parsed metadata.
    pub const fn config(&self) -> &Config {
        &self.config
    }
    /// Retain the mapping description while discarding the image bytes.
    pub fn into_config(self) -> Config {
        self.config
    }
}

/// Firmware privilege domain requested by the image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Privilege {
    /// Security processor.
    Gsa = 0,
    /// Trusted execution environment.
    Trusted = 1,
    /// Nonsecure.
    Nonsecure = 2,
}
impl Privilege {
    /// Whether private fixed mappings are managed by secure firmware.
    #[inline]
    pub const fn protected(self) -> bool {
        !matches!(self, Self::Nonsecure)
    }
}

/// One non-empty physical or device interval in the GCIP aperture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    start: u64,
    bytes: u32,
}
impl Region {
    /// Validate both endpoints.
    #[inline]
    pub const fn new(start: u64, bytes: u32) -> Result<Self> {
        if bytes == 0 {
            return Err(Error::Size);
        }
        if start > LIMIT - bytes as u64 {
            return Err(Error::Address);
        }
        Ok(Self { start, bytes })
    }
    /// First byte.
    #[inline]
    pub const fn start(self) -> u64 {
        self.start
    }
    /// Size in bytes.
    #[inline]
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    /// First byte after the interval.
    #[inline]
    pub const fn end(self) -> u64 {
        self.start + self.bytes as u64
    }
    /// Both ends aligned for page mappings.
    #[inline]
    pub const fn paged(self) -> bool {
        (self.start | self.bytes as u64).trailing_zeros() >= 12
    }
    /// Entirely within this range.
    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        self.start <= other.start && other.end() <= self.end()
    }
    /// At least one common byte.
    #[inline]
    pub const fn overlaps(self, other: Self) -> bool {
        self.start < other.end() && other.start < self.end()
    }
    /// Checked non-empty suballocation.
    #[inline]
    pub fn sub(self, offset: u32, bytes: u32) -> Result<Self> {
        if offset > self.bytes || bytes > self.bytes - offset {
            return Err(Error::Address);
        }
        Self::new(self.start + u64::from(offset), bytes)
    }
}

hw::flags! {
    /// Flags encoded in the low twelve bits of a fixed device address.
    pub struct Flags(u32) {
        /// Device memory or control registers.
        MMIO=0,"GCIP_IMAGE_CONFIG_MAP_MMIO_BIT";
        /// Replicate in every client context.
        SHARED=1,"GCIP_IMAGE_CONFIG_MAP_SHARED_BIT";
        /// Allow reads only.
        READ_ONLY=2,"GCIP_IMAGE_CONFIG_MAP_RO_BIT";
        /// Expand the packed virtual address by four bits.
        WIDE=3,"GCIP_IMAGE_CONFIG_MAP_36BIT_BIT";
    }
}

/// Physical or allocated backing for an IOMMU request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backing {
    /// Fixed physical address supplied in signed metadata.
    Fixed(Region),
    /// Byte offset in the host's independently provided scratch space.
    Scratch(u64),
}
/// One checked mapping request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// Virtual range as seen by the processor.
    pub device: Region,
    /// Declared backing.
    pub backing: Backing,
    /// Memory type, sharing and permissions.
    pub flags: Flags,
}

/// Telemetry sizes as advertised by newer images.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Telemetry {
    /// Number of instances of each enabled buffer.
    pub count: u8,
    /// Per-instance logging bytes.
    pub log: u32,
    /// Per-instance tracing bytes.
    pub trace: u32,
}
impl Telemetry {
    /// Decode the packed count and 4 KiB units.
    #[inline]
    pub const fn decode(raw: u32) -> Option<Self> {
        if raw == 0 {
            return None;
        }
        Some(Self {
            count: raw as u8,
            log: ((raw >> 8) & 0xff) * PAGE,
            trace: ((raw >> 16) & 0xff) * PAGE,
        })
    }
    /// Total log and trace bytes.
    #[inline]
    pub const fn bytes(self) -> u64 {
        (self.log as u64 + self.trace as u64) * self.count as u64
    }
}

/// Decode the low twelve size bits. Bit eleven selects a page count.
/// Otherwise a fixed mapping uses a page-order and scratch uses MiB.
#[inline]
pub const fn mapping_size(raw: u32, scratch: bool) -> Result<u32> {
    let units = raw & 0x7ff;
    let size = if raw & 0x800 != 0 {
        units << 12
    } else if scratch {
        units << 20
    } else if units < 20 {
        PAGE << units
    } else {
        return Err(Error::Size);
    };
    if size == 0 {
        Err(Error::Size)
    } else {
        Ok(size)
    }
}

/// Retained image configuration. Fixed entries use two words and
/// scratch entries use one. The original fields remain available for
/// per-client context setup after the image mapping is released.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    raw: [u8; CONFIG],
    privilege: Privilege,
}
impl Config {
    /// Validate the image config table counts and all mappings which
    /// host software would need to install. Never map a private region
    /// on behalf of a protected image.
    pub fn parse(raw: [u8; CONFIG]) -> Result<Self> {
        let privilege = match raw.u32_at(32) {
            0 => Privilege::Gsa,
            1 => Privilege::Trusted,
            2 => Privilege::Nonsecure,
            _ => return Err(Error::Privilege),
        };
        if raw.u32_at(44) > FIXED as u32 || raw.u32_at(232) > DYNAMIC as u32 {
            return Err(Error::Length);
        }
        let cfg = Self { raw, privilege };
        for i in 0..cfg.slots() {
            if let Some(a) = cfg.host(i)? {
                for j in 0..i {
                    if cfg.host(j)?.is_some_and(|b| a.device.overlaps(b.device)) {
                        return Err(Error::Overlap);
                    }
                }
            }
        }
        Ok(cfg)
    }
    /// Wire representation of the metadata.
    pub const fn bytes(&self) -> &[u8; CONFIG] {
        &self.raw
    }
    /// Processor privilege domain.
    pub const fn privilege(&self) -> Privilege {
        self.privilege
    }
    /// Four firmware version words.
    pub fn versions(&self) -> [u32; 4] {
        core::array::from_fn(|i| self.raw.u32_at(12 + 4 * i))
    }
    /// Firmware data protocol version.
    pub fn protocol(&self) -> u32 {
        self.raw.u32_at(28)
    }
    /// Expand the high address nibble used for memory accesses.
    #[inline]
    pub const fn memory(&self, low: u32) -> u64 {
        ((self.raw[192] as u64 & 15) << 32) | low as u64
    }
    /// Expand the independent high nibble for MMIO.
    #[inline]
    pub const fn registers(&self, low: u32) -> u64 {
        ((self.raw[192] as u64 >> 4) << 32) | low as u64
    }
    /// Requested beginning of the reserved memory.
    pub fn carveout(&self) -> u64 {
        self.memory(self.raw.u32_at(0))
    }
    /// Firmware execution region.
    pub fn code(&self) -> Result<Region> {
        Region::new(self.memory(self.raw.u32_at(4)), self.raw.u32_at(8))
    }
    /// Firmware-owned data range, when present.
    pub fn secure(&self) -> Result<Option<Region>> {
        self.optional(36)
    }
    /// Explicit host/firmware shared data range, when present.
    pub fn shared(&self) -> Result<Option<Region>> {
        self.optional(224)
    }
    fn optional(&self, index: usize) -> Result<Option<Region>> {
        let lo = self.raw.u32_at(index);
        let bytes = self.raw.u32_at(index + 4);
        if lo == 0 && bytes == 0 {
            return Ok(None);
        }
        Ok(Some(Region::new(self.memory(lo), bytes)?))
    }
    /// Device address override for the shared region, zero for default.
    pub fn shared_iova(&self) -> u32 {
        self.raw.u32_at(196)
    }
    /// Telemetry override, with sizes converted to bytes.
    pub fn telemetry(&self) -> Option<Telemetry> {
        Telemetry::decode(self.raw.u32_at(200))
    }
    /// Sanitizers enabled, in the low two bits, and backing index.
    pub fn sanitizer(&self) -> (u8, u32) {
        let v = self.raw.u32_at(204);
        ((v & 3) as u8, v >> 2)
    }
    /// Reserved protected-memory descriptors in their original encoding.
    pub fn protected(&self) -> [u32; 3] {
        core::array::from_fn(|i| self.raw.u32_at(208 + 4 * i))
    }
    /// Secure core telemetry start, zero if absent.
    pub fn secure_telemetry(&self) -> u32 {
        self.raw.u32_at(220)
    }
    /// Number of fixed descriptors, including private ones.
    pub fn fixed_count(&self) -> usize {
        self.raw.u32_at(44) as usize
    }
    /// Number of dynamic descriptors.
    pub fn scratch_count(&self) -> usize {
        self.raw.u32_at(232) as usize
    }
    /// Total request slots, including those skipped by the host.
    pub fn slots(&self) -> usize {
        self.fixed_count() + self.scratch_count()
    }
    /// Mapping at a fixed descriptor index. Private entries are exposed
    /// for inspecting firmware geometry. Use [Self::host] to decide
    /// which mappings to install.
    pub fn fixed(&self, index: usize) -> Result<Mapping> {
        let (address, flags) = self.fixed_word(index)?;
        let descriptor = self.raw.u32_at(52 + index * 8);
        let low = descriptor & !4095;
        let physical = if flags.contains(Flags::MMIO) {
            self.registers(low)
        } else {
            self.memory(low)
        };
        let device = if flags.contains(Flags::WIDE) {
            u64::from(address) << 4
        } else {
            u64::from(address)
        };
        let bytes = mapping_size(descriptor, false)?;
        let device = Region::new(device, bytes)?;
        if device.start() == 0 || (!flags.contains(Flags::WIDE) && device.end() > 1 << 32) {
            return Err(Error::Address);
        }
        Ok(Mapping {
            device,
            flags,
            backing: Backing::Fixed(Region::new(physical, bytes)?),
        })
    }
    fn fixed_word(&self, index: usize) -> Result<(u32, Flags)> {
        if index >= self.fixed_count() {
            return Err(Error::Length);
        }
        let raw = self.raw.u32_at(48 + index * 8);
        if raw & 0xff0 != 0 {
            return Err(Error::Value);
        }
        Ok((raw & !4095, Flags(raw & 15)))
    }
    fn scratch_word(&self, index: usize) -> u32 {
        self.raw.u32_at(236 + 4 * index)
    }
    fn scratch_start(&self, index: usize) -> Result<u64> {
        let mut offset = 0;
        for i in 0..index {
            offset += u64::from(mapping_size(self.scratch_word(i), true)?);
        }
        Ok(offset)
    }
    /// Total dynamic allocation requested by the image.
    pub fn scratch_bytes(&self) -> Result<u64> {
        self.scratch_start(self.scratch_count())
    }
    /// Host request in installation order, dynamic entries followed by
    /// fixed entries. Private mappings of a protected image yield `None`.
    /// Uninstall by traversing the same indices in reverse.
    pub fn host(&self, index: usize) -> Result<Option<Mapping>> {
        if index >= self.scratch_count() {
            let i = index - self.scratch_count();
            let (_, flags) = self.fixed_word(i)?;
            if self.privilege.protected() && !flags.contains(Flags::SHARED) {
                return Ok(None);
            }
            return self.fixed(i).map(Some);
        }
        let raw = self.scratch_word(index);
        let device = Region::new(u64::from(raw & !4095), mapping_size(raw, true)?)?;
        if device.start() == 0 || device.end() > 1 << 32 {
            return Err(Error::Address);
        }
        Ok(Some(Mapping {
            device,
            flags: Flags::NONE,
            backing: Backing::Scratch(self.scratch_start(index)?),
        }))
    }
}
