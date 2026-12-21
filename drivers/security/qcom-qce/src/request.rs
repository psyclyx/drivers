//! Typed cipher, digest and authentication requests. Keys stay borrowed
//! during command construction. No public request type formats keys.
//! linux: drivers/crypto/msm/{qce.h,qce50.c,ota_crypto.c}.
use crate::{
    Config, Detected, Engines, Invalid, Result, Unsupported,
    wire::{self, Report},
};
use hw::Segment;
/// Cipher direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Generate ciphertext.
    Encrypt,
    /// Recover plaintext.
    Decrypt,
}

/// Size of one AES key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    /// 128 bits.
    Aes128,
    /// 256 bits.
    Aes256,
}

/// Block-cipher source.
#[derive(Clone, Copy)]
pub enum Key<'a> {
    /// 16 or 32 bytes, doubled for XTS with the tweak key second.
    Aes(&'a [u8]),
    /// Securely provisioned AES key in this pipe pair.
    Pipe(Size),
    /// Hardware AES key, only when explicitly enabled.
    Hardware(Size),
    /// Legacy single DES.
    Des(&'a [u8; 8]),
    /// Legacy three-key DES.
    TripleDes(&'a [u8; 24]),
}

/// Block transformation.
#[derive(Clone, Copy)]
pub enum Mode<'a> {
    /// Independent blocks without an IV.
    Ecb,
    /// One block of chaining state.
    Cbc(&'a [u8]),
    /// AES counter.
    Ctr(&'a [u8; 16]),
    /// Little-endian tweak and data-unit size.
    Xts(&'a [u8; 16], u32),
}

/// Request for one cipher direction.
#[derive(Clone, Copy)]
pub struct Cipher<'a> {
    /// Cipher key.
    pub key: Key<'a>,
    /// Mode, IV and optional data unit.
    pub mode: Mode<'a>,
    /// Direction.
    pub direction: Direction,
}

/// Hash function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sha {
    /// 160 bits.
    Sha1,
    /// 256 bits.
    Sha256,
}

impl Sha {
    /// Digest size in bytes.
    pub const fn bytes(self) -> u8 {
        match self {
            Self::Sha1 => 20,
            Self::Sha256 => 32,
        }
    }
}
/// HMAC source.
#[derive(Clone, Copy)]
pub enum HmacKey<'a> {
    /// At most one block, prehash longer keys using the same SHA algorithm.
    Bytes(&'a [u8]),
    /// Securely provisioned authentication pipe key.
    Pipe,
    /// Hardware key, only when explicitly enabled.
    Hardware,
}

/// Incremental or one-shot SHA request.
#[derive(Clone, Copy)]
pub struct Hash<'a> {
    /// Digest algorithm.
    pub sha: Sha,
    /// Select HMAC if present.
    pub key: Option<HmacKey<'a>>,
    /// Result of a nonfinal block of this stream.
    pub prior: Option<&'a Report>,
    /// Apply hash padding and finish.
    pub last: bool,
}

/// Detached tag for encrypt-then-MAC.
#[derive(Clone, Copy)]
pub enum Tag<'a> {
    /// Number of digest bytes to return.
    Generate(u8),
    /// Expected tag for decryption.
    Verify(&'a [u8]),
}

/// Encrypt-then-MAC with an associated prefix.
#[derive(Clone, Copy)]
pub struct Authenc<'a> {
    /// Block or counter cipher.
    pub cipher: Cipher<'a>,
    /// HMAC function.
    pub sha: Sha,
    /// At most 64 authentication key bytes.
    pub auth_key: &'a [u8],
    /// Bytes copied unchanged ahead of the cipher segment.
    pub associated: u16,
    /// Tag handling, independent from the payload.
    pub tag: Tag<'a>,
}

/// CCM message with appended authentication tag.
#[derive(Clone, Copy)]
pub struct Ccm<'a> {
    /// AES key.
    pub key: Key<'a>,
    /// Raw nonce without the length field.
    pub nonce: &'a [u8],
    /// Associated data without prefix or padding.
    pub associated: &'a [u8],
    /// Appended tag length in bytes.
    pub tag: u8,
    /// Encrypt appends the tag, decrypt consumes it.
    pub direction: Direction,
}

/// Cellular confidentiality or integrity algorithm.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mobile {
    /// KASUMI.
    Kasumi,
    /// SNOW 3G.
    Snow3g,
}

/// F8 packet or batch of equal-size packets.
#[derive(Clone, Copy)]
pub struct F8<'a> {
    /// Confidentiality algorithm.
    pub algorithm: Mobile,
    /// Confidentiality key.
    pub key: &'a [u8; 16],
    /// First packet count.
    pub count: u32,
    /// Radio direction.
    pub downlink: bool,
    /// Five-bit bearer.
    pub bearer: u8,
    /// Packet count.
    pub packets: u16,
    /// Cipher offset in each packet.
    pub start: u16,
    /// Cipher size in each packet.
    pub length: u16,
}

/// F9 integrity calculation.
#[derive(Clone, Copy)]
pub struct F9<'a> {
    /// Integrity algorithm.
    pub algorithm: Mobile,
    /// Integrity key.
    pub key: &'a [u8; 16],
    /// Integrity count.
    pub count: u32,
    /// FRESH input.
    pub fresh: u32,
    /// Radio direction.
    pub downlink: bool,
    /// Valid bits in the last byte, zero for all bits.
    pub last_bits: u8,
}

/// Single hardware transaction.
#[derive(Clone, Copy)]
pub enum Operation<'a> {
    /// Encrypt or decrypt.
    Cipher(Cipher<'a>),
    /// SHA or HMAC with optional continuation.
    Hash(Hash<'a>),
    /// AES-CMAC.
    Cmac(Key<'a>),
    /// Cipher and HMAC.
    Authenc(Authenc<'a>),
    /// CCM with embedded tag.
    Ccm(Ccm<'a>),
    /// Cellular confidentiality.
    F8(F8<'a>),
    /// Cellular integrity.
    F9(F9<'a>),
}

/// Caller-owned and synchronized data mappings.
#[derive(Clone, Copy)]
pub struct Job<'a> {
    /// Validated before publication.
    pub operation: Operation<'a>,
    /// Scatter list of source bytes.
    pub input: &'a [Segment],
    /// Destination, empty for digest-only operations.
    pub output: &'a [Segment],
}

impl Key<'_> {
    pub(crate) const fn hardware(self) -> bool {
        matches!(self, Self::Hardware(_))
    }
    pub(crate) const fn aes256(self, xts: bool) -> bool {
        match self {
            Self::Aes(b) => b.len() == if xts { 64 } else { 32 },
            Self::Hardware(Size::Aes256) | Self::Pipe(Size::Aes256) => true,
            _ => false,
        }
    }
    fn aes(self, cfg: &Config, xts: bool) -> Result<()> {
        match self {
            Self::Hardware(_) if !cfg.hardware_key => Err(Unsupported::HardwareKey.into()),
            Self::Aes(bytes)
                if (if xts {
                    matches!(bytes.len(), 32 | 64)
                } else {
                    matches!(bytes.len(), 16 | 32)
                }) =>
            {
                Ok(())
            }
            Self::Hardware(_) | Self::Pipe(_) => Ok(()),
            _ => Err(Invalid::Key.into()),
        }
    }
}
impl Cipher<'_> {
    fn validate(self, cfg: &Config, length: u32) -> Result<Engines> {
        let des = matches!(self.key, Key::Des(_) | Key::TripleDes(_));
        let block = if des { 8 } else { 16 };
        if length == 0 {
            return Err(Invalid::Length.into());
        }
        match self.mode {
            Mode::Ecb | Mode::Cbc(_) => {
                if !length.is_multiple_of(block) {
                    return Err(Invalid::Length.into());
                }
                if let Mode::Cbc(iv) = self.mode
                    && iv.len() != block as usize
                {
                    return Err(Invalid::Iv.into());
                }
            }
            Mode::Ctr(_) if !des => {}
            Mode::Xts(_, unit) if !des => {
                if !(16..=0x000f_ffff).contains(&unit) || !length.is_multiple_of(unit) {
                    return Err(Invalid::Unit.into());
                }
            }
            _ => return Err(Invalid::Mode.into()),
        }
        if des {
            return Ok(Engines::DES);
        }
        self.key.aes(cfg, matches!(self.mode, Mode::Xts(..)))?;
        Ok(Engines::AES)
    }
}
/// Data counts needed before submitting a transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Data bytes supplied by the caller.
    pub input: u32,
    /// Data bytes returned to the caller.
    pub output: u32,
    /// Length of the result digest.
    pub digest: u8,
    /// Formatted CCM prefix.
    pub associated: u16,
    /// CCM bytes absorbed by a private DMA sink.
    pub padding: u8,
    /// Required private DMA size.
    pub workspace: usize,
    /// Input consumed by the engine including a formatted prefix or dummy burst.
    pub total: u32,
}
impl Layout {
    const fn plain(n: u32) -> Self {
        Self {
            input: n,
            output: n,
            digest: 0,
            associated: 0,
            padding: 0,
            workspace: wire::WORKSPACE,
            total: n,
        }
    }
    fn digest(&mut self, n: u8) {
        self.digest = n;
        self.output = 0;
        if self.total == 0 {
            self.total = wire::BURST as u32;
        }
    }
}
impl Ccm<'_> {
    fn validate(self, cfg: &Config, l: &mut Layout) -> Result<()> {
        self.key.aes(cfg, false)?;
        let tag = u32::from(self.tag);
        let payload = if self.direction == Direction::Encrypt {
            l.input
        } else {
            l.input.checked_sub(tag).ok_or(Invalid::Length)?
        };
        wire::ccm(self.nonce, self.tag, !self.associated.is_empty(), payload)?;
        l.associated = wire::associated(self.associated.len()).ok_or(Invalid::Length)?;
        l.workspace = wire::workspace(self.associated.len()).ok_or(Invalid::Length)?;
        l.total = l
            .input
            .checked_add(u32::from(l.associated))
            .ok_or(Invalid::Length)?;
        if l.total == 0 {
            return Err(Invalid::Length.into());
        }
        if self.direction == Direction::Encrypt {
            l.output = payload.checked_add(tag).ok_or(Invalid::Length)?;
            l.padding = wire::BURST as u8 - self.tag;
        } else {
            l.output = payload;
            l.padding = self.tag;
        }
        Ok(())
    }
}
impl Authenc<'_> {
    fn validate(self, cfg: &Config, l: &mut Layout) -> Result<Engines> {
        if matches!(self.cipher.mode, Mode::Xts(..)) {
            return Err(Invalid::Mode.into());
        }
        if self.auth_key.len() > 64 {
            return Err(Invalid::Key.into());
        }
        let len = l
            .input
            .checked_sub(u32::from(self.associated))
            .ok_or(Invalid::Length)?;
        let engines = self.cipher.validate(cfg, len)?;
        let size = match (self.cipher.direction, self.tag) {
            (Direction::Encrypt, Tag::Generate(n)) => usize::from(n),
            (Direction::Decrypt, Tag::Verify(expected)) => expected.len(),
            _ => return Err(Invalid::Tag.into()),
        };
        if size == 0 || size > usize::from(self.sha.bytes()) {
            return Err(Invalid::Tag.into());
        }
        l.digest = size as u8;
        Ok(engines | Engines::SHA)
    }
}
impl Hash<'_> {
    fn validate(self, cfg: &Config, l: &mut Layout) -> Result<()> {
        if !self.last && (l.input == 0 || !l.input.is_multiple_of(64)) {
            return Err(Invalid::Length.into());
        }
        if let Some(p) = self.prior
            && p.digest().len() != usize::from(self.sha.bytes())
        {
            return Err(Invalid::Hash.into());
        }
        match self.key {
            Some(HmacKey::Bytes(v)) if v.len() > 64 => return Err(Invalid::Key.into()),
            Some(HmacKey::Hardware) if !cfg.hardware_key => {
                return Err(Unsupported::HardwareKey.into());
            }
            _ => {}
        }
        l.digest(self.sha.bytes());
        Ok(())
    }
}
impl Operation<'_> {
    /// Validate the operation, engine availability, sizes and key sources.
    /// No addresses are inspected and no hardware state changes.
    pub fn layout(self, cfg: &Config, device: Detected, input: u32) -> Result<Layout> {
        let mut l = Layout::plain(input);
        let needs = match self {
            Self::Cipher(cipher) => cipher.validate(cfg, input)?,
            Self::Authenc(auth) => auth.validate(cfg, &mut l)?,
            Self::Hash(hash) => {
                hash.validate(cfg, &mut l)?;
                Engines::SHA
            }
            Self::Cmac(key) => {
                key.aes(cfg, false)?;
                l.digest(16);
                Engines::AUTH_AES
            }
            Self::Ccm(ccm) => {
                ccm.validate(cfg, &mut l)?;
                Engines::AES | Engines::AUTH_AES
            }
            Self::F8(packet) => {
                if packet.bearer >= 32
                    || packet.packets == 0
                    || !input.is_multiple_of(u32::from(packet.packets))
                    || packet.length == 0
                    || u32::from(packet.start) + u32::from(packet.length)
                        > input / u32::from(packet.packets)
                {
                    return Err(Invalid::Packet.into());
                }
                match packet.algorithm {
                    Mobile::Kasumi => Engines::KASUMI,
                    Mobile::Snow3g => Engines::SNOW3G,
                }
            }
            Self::F9(packet) => {
                if packet.last_bits > 7 || input == 0 {
                    return Err(Invalid::Packet.into());
                }
                l.digest(4);
                match packet.algorithm {
                    Mobile::Kasumi => Engines::AUTH_KASUMI,
                    Mobile::Snow3g => Engines::AUTH_SNOW3G,
                }
            }
        };
        let missing = needs.without(device.engines);
        if !missing.is_empty() {
            return Err(Unsupported::Engine(missing.0).into());
        }
        Ok(l)
    }
    pub(crate) const fn ccm_decrypt(self) -> bool {
        matches!(
            self,
            Self::Ccm(Ccm {
                direction: Direction::Decrypt,
                ..
            })
        )
    }
}
