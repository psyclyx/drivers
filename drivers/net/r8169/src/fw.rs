//! PHY/MAC firmware blobs (`r8169_firmware.c`): the format check
//! (`rtl_fw_format_ok()`), the action validator (`rtl_fw_data_ok()`) and
//! the interpreter (`rtl_fw_write_firmware()`), as pure code over bytes the
//! caller supplies.
//!
//! A blob is either the new format, a 45-byte header (`struct fw_info`:
//! zero magic, 32-byte version, `fw_start`, `fw_len`, checksum byte) with
//! the code at `fw_start`, or the old format: bare little-endian 32-bit
//! actions. Each action is `opcode:4 | regno:12 | data:16`.
//!
//! The interpreter is a state machine ([`Interp`]) whose [`step`](Interp::step)
//! returns the next effect (a PHY or MAC-MCU register write or read, or a
//! delay) and never touches hardware, so its bounds are provable; [`run`]
//! drives it over a [`FwAccess`].

use crate::error::{Error, FwError};

/// `FW_OPCODE_SIZE`: `sizeof(__le32)`.
pub const OPCODE_SIZE: usize = 4;
/// `RTL_VER_SIZE`.
pub const VER_SIZE: usize = 32;
/// `sizeof(struct fw_info)`: `u32 magic; char version[32]; __le32 fw_start;
/// __le32 fw_len; u8 chksum` (`__packed`).
pub const INFO_SIZE: usize = 4 + VER_SIZE + 4 + 4 + 1;

/// `enum rtl_fw_opcode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Opcode {
    /// `PHY_READ`: `predata = read(regno); count++`.
    Read = 0x0,
    /// `PHY_DATA_OR`: `predata |= data`.
    DataOr = 0x1,
    /// `PHY_DATA_AND`: `predata &= data`.
    DataAnd = 0x2,
    /// `PHY_BJMPN`: jump back `regno + 1` actions (then advance one).
    Bjmpn = 0x3,
    /// `PHY_MDIO_CHG`: `data` 1 selects the MAC MCU, 0 the PHY.
    MdioChg = 0x4,
    /// `PHY_CLEAR_READCOUNT`: `count = 0`.
    ClearReadcount = 0x7,
    /// `PHY_WRITE`: `write(regno, data)`.
    Write = 0x8,
    /// `PHY_READCOUNT_EQ_SKIP`: skip one action if `count == data`.
    ReadcountEqSkip = 0x9,
    /// `PHY_COMP_EQ_SKIPN`: skip `regno` actions if `predata == data`.
    CompEqSkipn = 0xa,
    /// `PHY_COMP_NEQ_SKIPN`: skip `regno` actions if `predata != data`.
    CompNeqSkipn = 0xb,
    /// `PHY_WRITE_PREVIOUS`: `write(regno, predata)`.
    WritePrevious = 0xc,
    /// `PHY_SKIPN`: skip `regno` actions.
    Skipn = 0xd,
    /// `PHY_DELAY_MS`: `msleep(data)`.
    DelayMs = 0xe,
}

impl Opcode {
    /// Decode the top nibble; `None` for 5, 6 and 15 ("Invalid action").
    #[must_use]
    pub const fn from_nibble(n: u8) -> Option<Self> {
        Some(match n {
            0x0 => Self::Read,
            0x1 => Self::DataOr,
            0x2 => Self::DataAnd,
            0x3 => Self::Bjmpn,
            0x4 => Self::MdioChg,
            0x7 => Self::ClearReadcount,
            0x8 => Self::Write,
            0x9 => Self::ReadcountEqSkip,
            0xa => Self::CompEqSkipn,
            0xb => Self::CompNeqSkipn,
            0xc => Self::WritePrevious,
            0xd => Self::Skipn,
            0xe => Self::DelayMs,
            _ => return None,
        })
    }
}

/// One decoded action word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Action {
    /// `action >> 28`.
    pub opcode: Opcode,
    /// `(action & 0x0fff0000) >> 16`.
    pub regno: u16,
    /// `action & 0xffff`.
    pub data: u16,
}

impl Action {
    /// Decode a word; `None` if the opcode is invalid.
    #[inline]
    #[must_use]
    pub const fn decode(word: u32) -> Option<Self> {
        match Opcode::from_nibble((word >> 28) as u8) {
            Some(opcode) => Some(Self {
                opcode,
                regno: ((word & 0x0fff_0000) >> 16) as u16,
                data: (word & 0xffff) as u16,
            }),
            None => None,
        }
    }
    /// Encode back to a word.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> u32 {
        ((self.opcode as u32) << 28) | ((self.regno as u32 & 0x0fff) << 16) | self.data as u32
    }
}

/// A validated firmware blob: a borrowed array of actions plus the version
/// string Linux reports (`rtl_fw->version`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Firmware<'a> {
    code: &'a [u8],
    version: [u8; VER_SIZE],
}

impl<'a> Firmware<'a> {
    /// `rtl_fw_format_ok()` + `rtl_fw_data_ok()`. `name` stands in for the
    /// file name the old format reports as its version.
    pub fn parse(bytes: &'a [u8], name: &str) -> Result<Self, FwError> {
        if bytes.len() < OPCODE_SIZE {
            return Err(FwError::TooShort);
        }
        let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let mut version = [0u8; VER_SIZE];
        let code: &[u8] = if magic == 0 {
            if bytes.len() < INFO_SIZE {
                return Err(FwError::HeaderTruncated);
            }
            let sum = bytes.iter().fold(0u8, |a, b| a.wrapping_add(*b));
            if sum != 0 {
                return Err(FwError::Checksum);
            }
            let start = u32::from_le_bytes([bytes[36], bytes[37], bytes[38], bytes[39]]) as usize;
            if start > bytes.len() {
                return Err(FwError::StartOutOfRange);
            }
            let len = u32::from_le_bytes([bytes[40], bytes[41], bytes[42], bytes[43]]) as usize;
            if len > (bytes.len() - start) / OPCODE_SIZE {
                return Err(FwError::LengthOutOfRange);
            }
            // strscpy(): stop at the first NUL, always terminate.
            for (i, b) in bytes[4..4 + VER_SIZE].iter().enumerate() {
                if *b == 0 || i == VER_SIZE - 1 {
                    break;
                }
                version[i] = *b;
            }
            &bytes[start..start + len * OPCODE_SIZE]
        } else {
            if !bytes.len().is_multiple_of(OPCODE_SIZE) {
                return Err(FwError::Unaligned);
            }
            for (i, b) in name.bytes().take(VER_SIZE - 1).enumerate() {
                version[i] = b;
            }
            bytes
        };
        validate(code)?;
        Ok(Self { code, version })
    }

    /// Number of actions.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.code.len() / OPCODE_SIZE
    }
    /// No actions?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.code.is_empty()
    }
    /// Action word `i` (little-endian).
    #[inline]
    #[must_use]
    pub fn word(&self, i: usize) -> u32 {
        let o = i * OPCODE_SIZE;
        u32::from_le_bytes([
            self.code[o],
            self.code[o + 1],
            self.code[o + 2],
            self.code[o + 3],
        ])
    }
    /// Action `i`, decoded (always valid after [`parse`](Self::parse)).
    #[inline]
    #[must_use]
    pub fn action(&self, i: usize) -> Option<Action> {
        Action::decode(self.word(i))
    }
    /// The version string, NUL-trimmed.
    #[must_use]
    pub fn version(&self) -> &[u8] {
        let end = self
            .version
            .iter()
            .position(|b| *b == 0)
            .unwrap_or(VER_SIZE);
        &self.version[..end]
    }
    /// The raw action bytes.
    #[must_use]
    pub const fn code(&self) -> &'a [u8] {
        self.code
    }
}

/// `rtl_fw_data_ok()` over little-endian action bytes (a multiple of 4).
pub fn validate(code: &[u8]) -> Result<(), FwError> {
    let size = code.len() / OPCODE_SIZE;
    for index in 0..size {
        let o = index * OPCODE_SIZE;
        let word = u32::from_le_bytes([code[o], code[o + 1], code[o + 2], code[o + 3]]);
        let Some(a) = Action::decode(word) else {
            return Err(FwError::InvalidAction {
                index,
                action: word,
            });
        };
        let regno = usize::from(a.regno);
        let ok = match a.opcode {
            Opcode::Read
            | Opcode::DataOr
            | Opcode::DataAnd
            | Opcode::ClearReadcount
            | Opcode::Write
            | Opcode::WritePrevious
            | Opcode::DelayMs => true,
            Opcode::MdioChg => a.data <= 1,
            Opcode::Bjmpn => regno <= index,
            Opcode::ReadcountEqSkip => index + 2 < size,
            Opcode::CompEqSkipn | Opcode::CompNeqSkipn | Opcode::Skipn => index + 1 + regno < size,
        };
        if !ok {
            if a.opcode == Opcode::MdioChg {
                return Err(FwError::OutOfRange { index });
            }
            return Err(FwError::OutOfRange { index });
        }
    }
    Ok(())
}

/// Which register file an effect addresses (`PHY_MDIO_CHG`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Target {
    /// `rtl_fw->phy_write`/`phy_read` (`rtl_writephy()`/`rtl_readphy()`).
    #[default]
    Phy,
    /// `rtl_fw->mac_mcu_write`/`mac_mcu_read`.
    MacMcu,
}

/// One thing the interpreter wants done to the hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effect {
    /// Write `val` to register `reg` of `target`.
    Write {
        /// Register file.
        target: Target,
        /// Register.
        reg: u16,
        /// Value.
        val: u16,
    },
    /// Read register `reg` of `target`; feed the value to
    /// [`Interp::complete_read`] before the next step.
    Read {
        /// Register file.
        target: Target,
        /// Register.
        reg: u16,
    },
    /// `msleep(ms)`.
    DelayMs(u16),
}

/// The interpreter state of `rtl_fw_write_firmware()`: `index`, `predata`,
/// `count` and the current access functions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Interp {
    /// Next action.
    pub index: usize,
    /// The last value read, modified by `DATA_OR`/`DATA_AND`.
    pub predata: u16,
    /// Reads since the last `CLEAR_READCOUNT`.
    pub count: u16,
    /// Where writes and reads go.
    pub target: Target,
    /// The program looped without touching the hardware (see [`step`](Self::step)).
    pub stuck: bool,
}

impl Interp {
    /// At the first action, PHY selected.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            index: 0,
            predata: 0,
            count: 0,
            target: Target::Phy,
            stuck: false,
        }
    }

    /// Finished?
    #[inline]
    #[must_use]
    pub fn done(&self, fw: &Firmware<'_>) -> bool {
        self.index >= fw.len()
    }

    /// Execute actions until one needs the hardware; return that effect, or
    /// `None` when the program has ended. After an [`Effect::Read`] call
    /// [`complete_read`](Self::complete_read) with the value before stepping
    /// again. For a validated program `index` never leaves `0..=len`.
    ///
    /// A validated program can still jump back forever without an effect
    /// (`PHY_BJMPN` with `regno` 0, or a loop of `DATA_OR`s): Linux would
    /// spin in the kernel. Effect-free state settles within two passes, so
    /// after `4 * len + 4` effect-free actions the program is abandoned and
    /// [`stuck`](Self::stuck) set.
    pub fn step(&mut self, fw: &Firmware<'_>) -> Option<Effect> {
        let mut budget = 4 * fw.len() + 4;
        while self.index < fw.len() {
            if budget == 0 {
                self.stuck = true;
                self.index = fw.len();
                return None;
            }
            budget -= 1;
            let Some(a) = fw.action(self.index) else {
                // Unreachable for a validated program; skip rather than loop.
                self.index += 1;
                continue;
            };
            let regno = usize::from(a.regno);
            match a.opcode {
                Opcode::Read => {
                    self.index += 1;
                    return Some(Effect::Read {
                        target: self.target,
                        reg: a.regno,
                    });
                }
                Opcode::DataOr => self.predata |= a.data,
                Opcode::DataAnd => self.predata &= a.data,
                Opcode::Bjmpn => {
                    // index -= regno + 1; then the loop's index++.
                    self.index = self.index.saturating_sub(regno);
                    continue;
                }
                Opcode::MdioChg => {
                    self.target = if a.data != 0 {
                        Target::MacMcu
                    } else {
                        Target::Phy
                    };
                }
                Opcode::ClearReadcount => self.count = 0,
                Opcode::Write => {
                    self.index += 1;
                    return Some(Effect::Write {
                        target: self.target,
                        reg: a.regno,
                        val: a.data,
                    });
                }
                Opcode::ReadcountEqSkip => {
                    if self.count == a.data {
                        self.index += 1;
                    }
                }
                Opcode::CompEqSkipn => {
                    if self.predata == a.data {
                        self.index += regno;
                    }
                }
                Opcode::CompNeqSkipn => {
                    if self.predata != a.data {
                        self.index += regno;
                    }
                }
                Opcode::WritePrevious => {
                    self.index += 1;
                    return Some(Effect::Write {
                        target: self.target,
                        reg: a.regno,
                        val: self.predata,
                    });
                }
                Opcode::Skipn => self.index += regno,
                Opcode::DelayMs => {
                    self.index += 1;
                    return Some(Effect::DelayMs(a.data));
                }
            }
            self.index += 1;
        }
        None
    }

    /// Deliver the value of the last [`Effect::Read`]: `predata = value; count++`.
    #[inline]
    pub fn complete_read(&mut self, value: u16) {
        self.predata = value;
        self.count = self.count.wrapping_add(1);
    }
}

/// The hardware behind the interpreter (`struct rtl_fw`'s four function
/// pointers and `msleep`).
///
/// Implemented by the driver itself ([`crate::phy::PhyFw`]) and by tests;
/// the futures are never sent across threads.
#[allow(async_fn_in_trait)]
pub trait FwAccess {
    /// `rtl_fw->phy_write` (`rtl_writephy()`).
    async fn phy_write(&mut self, reg: u16, val: u16) -> Result<(), Error>;
    /// `rtl_fw->phy_read` (`rtl_readphy()`).
    async fn phy_read(&mut self, reg: u16) -> Result<u16, Error>;
    /// `rtl_fw->mac_mcu_write` (`mac_mcu_write()`).
    async fn mac_mcu_write(&mut self, reg: u16, val: u16) -> Result<(), Error>;
    /// `rtl_fw->mac_mcu_read` (`mac_mcu_read()`).
    async fn mac_mcu_read(&mut self, reg: u16) -> Result<u16, Error>;
    /// The firmware's `msleep()`: wait `d` on the caller's clock.
    async fn sleep(&mut self, d: core::time::Duration);
}

/// `rtl_fw_write_firmware()`: run `fw` to the end over `access`.
pub async fn run<A: FwAccess>(fw: &Firmware<'_>, access: &mut A) -> Result<(), Error> {
    let mut it = Interp::new();
    while let Some(e) = it.step(fw) {
        match e {
            Effect::Write { target, reg, val } => match target {
                Target::Phy => access.phy_write(reg, val).await?,
                Target::MacMcu => access.mac_mcu_write(reg, val).await?,
            },
            Effect::Read { target, reg } => {
                let v = match target {
                    Target::Phy => access.phy_read(reg).await?,
                    Target::MacMcu => access.mac_mcu_read(reg).await?,
                };
                it.complete_read(v);
            }
            Effect::DelayMs(ms) => access.sleep(hw::time::ms(u64::from(ms))).await,
        }
    }
    if it.stuck {
        return Err(FwError::OutOfRange { index: fw.len() }.into());
    }
    Ok(())
}

/// Build a new-format blob around `actions` (for tests and models):
/// header with the given version, code right after it, checksum byte fixed
/// so the whole file sums to zero.
#[cfg(test)]
pub fn build_blob(version: &str, actions: &[u32]) -> std::vec::Vec<u8> {
    let mut v = std::vec![0u8; INFO_SIZE];
    for (i, b) in version.bytes().take(VER_SIZE - 1).enumerate() {
        v[4 + i] = b;
    }
    v[36..40].copy_from_slice(&(INFO_SIZE as u32).to_le_bytes());
    v[40..44].copy_from_slice(&(actions.len() as u32).to_le_bytes());
    for a in actions {
        v.extend_from_slice(&a.to_le_bytes());
    }
    let sum = v.iter().fold(0u8, |a, b| a.wrapping_add(*b));
    v[44] = v[44].wrapping_sub(sum);
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    const fn act(op: Opcode, regno: u16, data: u16) -> u32 {
        Action {
            opcode: op,
            regno,
            data,
        }
        .encode()
    }

    #[test]
    fn formats() {
        // Old format: bare actions, version is the file name.
        let old: Vec<u8> = [
            act(Opcode::Write, 0x1f, 5),
            act(Opcode::Write, 0x05, 0x8b80),
        ]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
        let fw = Firmware::parse(&old, "rtl_nic/rtl8168e-1.fw").unwrap();
        assert_eq!(fw.len(), 2);
        assert_eq!(fw.version(), b"rtl_nic/rtl8168e-1.fw");
        assert_eq!(fw.action(1).unwrap().data, 0x8b80);
        assert_eq!(Firmware::parse(&old[..7], "x"), Err(FwError::Unaligned));
        assert_eq!(Firmware::parse(&old[..3], "x"), Err(FwError::TooShort));
        // New format.
        let blob = build_blob(
            "rtl8168h-2_0.0.2 02/26/15",
            &[act(Opcode::Write, 0x1f, 0xa43)],
        );
        let fw = Firmware::parse(&blob, "x").unwrap();
        assert_eq!(fw.version(), b"rtl8168h-2_0.0.2 02/26/15");
        assert_eq!(fw.len(), 1);
        let mut bad = blob.clone();
        bad[20] ^= 1;
        assert_eq!(Firmware::parse(&bad, "x"), Err(FwError::Checksum));
        let mut bad = blob.clone();
        bad[36] = 0xff; // start beyond the file (checksum fixed below)
        bad[44] = bad[44].wrapping_sub(bad[36].wrapping_sub(INFO_SIZE as u8));
        assert_eq!(Firmware::parse(&bad, "x"), Err(FwError::StartOutOfRange));
        let mut bad = blob.clone();
        bad[40] = 2;
        bad[44] = bad[44].wrapping_sub(1);
        assert_eq!(Firmware::parse(&bad, "x"), Err(FwError::LengthOutOfRange));
        assert_eq!(
            Firmware::parse(&[0u8; 8], "x"),
            Err(FwError::HeaderTruncated)
        );
        // An empty new-format blob is fine (no actions).
        let blob = build_blob("", &[]);
        let fw = Firmware::parse(&blob, "x").unwrap();
        assert!(fw.is_empty());
    }

    #[test]
    fn validation_follows_rtl_fw_data_ok() {
        let ok = |a: &[u32]| validate(&a.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>());
        assert_eq!(
            ok(&[0x5000_0000]),
            Err(FwError::InvalidAction {
                index: 0,
                action: 0x5000_0000
            })
        );
        assert_eq!(
            ok(&[act(Opcode::MdioChg, 0, 2)]),
            Err(FwError::OutOfRange { index: 0 })
        );
        assert!(ok(&[act(Opcode::MdioChg, 0, 1)]).is_ok());
        assert_eq!(
            ok(&[act(Opcode::Bjmpn, 1, 0)]),
            Err(FwError::OutOfRange { index: 0 })
        );
        assert!(ok(&[act(Opcode::Write, 0, 0), act(Opcode::Bjmpn, 1, 0)]).is_ok());
        // rtl_fw_data_ok(): `index + 2 >= size` is out of range.
        assert_eq!(
            ok(&[act(Opcode::ReadcountEqSkip, 0, 0), 0]),
            Err(FwError::OutOfRange { index: 0 })
        );
        assert!(ok(&[act(Opcode::ReadcountEqSkip, 0, 0), 0, 0]).is_ok());
        assert_eq!(
            ok(&[act(Opcode::Skipn, 1, 0), 0]),
            Err(FwError::OutOfRange { index: 0 })
        );
        assert!(ok(&[act(Opcode::Skipn, 1, 0), 0, 0]).is_ok());
        assert!(ok(&[act(Opcode::CompEqSkipn, 0, 0), 0]).is_ok());
    }

    struct Log {
        events: Vec<(Target, bool, u16, u16)>,
        reads: Vec<u16>,
        delays: Vec<u16>,
    }
    #[allow(clippy::unused_async_trait_impl)]
    impl FwAccess for Log {
        async fn phy_write(&mut self, reg: u16, val: u16) -> Result<(), Error> {
            self.events.push((Target::Phy, true, reg, val));
            Ok(())
        }
        async fn phy_read(&mut self, reg: u16) -> Result<u16, Error> {
            let v = self.reads.remove(0);
            self.events.push((Target::Phy, false, reg, v));
            Ok(v)
        }
        async fn mac_mcu_write(&mut self, reg: u16, val: u16) -> Result<(), Error> {
            self.events.push((Target::MacMcu, true, reg, val));
            Ok(())
        }
        async fn mac_mcu_read(&mut self, reg: u16) -> Result<u16, Error> {
            let v = self.reads.remove(0);
            self.events.push((Target::MacMcu, false, reg, v));
            Ok(v)
        }
        async fn sleep(&mut self, d: core::time::Duration) {
            self.delays.push(d.as_millis() as u16);
        }
    }

    #[test]
    fn interpreter_matches_rtl_fw_write_firmware() {
        // A typical fragment: read 0x1e, OR 0x4000, write back; count a
        // read; compare-skip; switch to the MAC MCU; delay; loop back once.
        let prog = [
            act(Opcode::ClearReadcount, 0, 0),
            act(Opcode::Read, 0x1e, 0),
            act(Opcode::DataOr, 0, 0x4000),
            act(Opcode::WritePrevious, 0x1e, 0),
            act(Opcode::ReadcountEqSkip, 0, 1), // count == 1 -> skip the next
            act(Opcode::Write, 0x00, 0xdead),   // skipped
            act(Opcode::CompNeqSkipn, 1, 0x4321), // predata (0x4321) == data -> no skip
            act(Opcode::Write, 0x01, 0x0001),
            act(Opcode::CompEqSkipn, 1, 0x4321), // equal -> skip one
            act(Opcode::Write, 0x02, 0xbeef),    // skipped
            act(Opcode::MdioChg, 0, 1),
            act(Opcode::Write, 0x10, 0x55aa),
            act(Opcode::DelayMs, 0, 20),
            act(Opcode::MdioChg, 0, 0),
            act(Opcode::Read, 0x05, 0),
            act(Opcode::DataAnd, 0, 0x00ff),
            act(Opcode::CompEqSkipn, 1, 0x0001), // first pass predata 0x0002 -> no skip; second 0x0001 -> skip the jump
            act(Opcode::Bjmpn, 3, 0),            // index -= 4, then ++: back to the read (index 14)
            act(Opcode::Skipn, 1, 0),
            act(Opcode::Write, 0x03, 0xffff), // skipped
            act(Opcode::Write, 0x04, 0x0004),
        ];
        let blob = build_blob("t", &prog);
        let fw = Firmware::parse(&blob, "t").unwrap();
        let mut log = Log {
            events: Vec::new(),
            reads: vec![0x0321, 0x0102, 0x0001],
            delays: Vec::new(),
        };
        hw::hal::block_on(run(&fw, &mut log), || {}).unwrap();
        assert_eq!(
            log.events,
            vec![
                (Target::Phy, false, 0x1e, 0x0321),
                (Target::Phy, true, 0x1e, 0x4321),
                (Target::Phy, true, 0x01, 0x0001),
                (Target::MacMcu, true, 0x10, 0x55aa),
                (Target::Phy, false, 0x05, 0x0102),
                (Target::Phy, false, 0x05, 0x0001),
                (Target::Phy, true, 0x04, 0x0004),
            ]
        );
        assert_eq!(log.delays, vec![20]);
    }

    fn arb_action() -> impl Strategy<Value = u32> {
        (0u8..16, 0u16..4096, any::<u16>()).prop_map(|(op, regno, data)| {
            (u32::from(op) << 28) | (u32::from(regno) << 16) | u32::from(data)
        })
    }

    proptest! {
        /// Decoding then encoding is the identity on valid words; a
        /// validated program never steps out of bounds, whatever the reads
        /// return.
        #[test]
        fn decode_encode_and_bounded_steps(words in prop::collection::vec(arb_action(), 1..24), reads in prop::collection::vec(any::<u16>(), 64)) {
            for w in &words {
                if let Some(a) = Action::decode(*w) {
                    prop_assert_eq!(a.encode(), *w);
                }
            }
            let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
            if validate(&bytes).is_ok() {
                let fw = Firmware::parse(&bytes, "p").unwrap();
                let mut it = Interp::new();
                let mut r = reads.iter();
                // Backward jumps can loop forever; bound the walk.
                for _ in 0..200 {
                    match it.step(&fw) {
                        None => break,
                        Some(Effect::Read { .. }) => it.complete_read(*r.next().unwrap_or(&0)),
                        Some(_) => {}
                    }
                    prop_assert!(it.index <= fw.len());
                }
            }
        }
    }
}
