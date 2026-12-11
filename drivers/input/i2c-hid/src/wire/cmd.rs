//! Commands and the register writes that carry them (HID over I2C 1.0
//! §7; Linux `i2c_hid_encode_command`, `i2c_hid_get_report`,
//! `i2c_hid_set_or_send_report`, `i2c_hid_format_report`,
//! `i2c_hid_set_power_command`, `i2c_hid_start_hwreset`).
//!
//! Every host-to-device request is one I2C write that starts with a
//! little-endian register address. A command goes to `wCommandRegister`
//! as two bytes, `[report_type << 4 | report_id, opcode]`, or three when
//! the report id does not fit the nibble (`report_id >= 15`): the nibble
//! is then `0xF` and the id follows the opcode. Commands that move report
//! data name `wDataRegister` next and the data follows with its own
//! 2-byte length; an output report written to `wOutputRegister` is just
//! that length-prefixed data.

use core::fmt;

use hid::ReportType;

/// A command opcode (`I2C_HID_OPCODE_*`). The spec reserves values 0 and
/// 9..=15; they encode and decode like any other.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Opcode(pub u8);

impl Opcode {
    /// `I2C_HID_OPCODE_RESET`.
    pub const RESET: Self = Self(0x01);
    /// `I2C_HID_OPCODE_GET_REPORT`.
    pub const GET_REPORT: Self = Self(0x02);
    /// `I2C_HID_OPCODE_SET_REPORT`.
    pub const SET_REPORT: Self = Self(0x03);
    /// `I2C_HID_OPCODE_GET_IDLE`.
    pub const GET_IDLE: Self = Self(0x04);
    /// `I2C_HID_OPCODE_SET_IDLE`.
    pub const SET_IDLE: Self = Self(0x05);
    /// `I2C_HID_OPCODE_GET_PROTOCOL`.
    pub const GET_PROTOCOL: Self = Self(0x06);
    /// `I2C_HID_OPCODE_SET_PROTOCOL`.
    pub const SET_PROTOCOL: Self = Self(0x07);
    /// `I2C_HID_OPCODE_SET_POWER`.
    pub const SET_POWER: Self = Self(0x08);

    /// The opcode that carries the HID class request `r` (HID over I2C
    /// §7.2: the same six requests as USB HID, numbered differently).
    #[must_use]
    pub const fn for_request(r: hid::Request) -> Self {
        match r {
            hid::Request::GetReport => Self::GET_REPORT,
            hid::Request::SetReport => Self::SET_REPORT,
            hid::Request::GetIdle => Self::GET_IDLE,
            hid::Request::SetIdle => Self::SET_IDLE,
            hid::Request::GetProtocol => Self::GET_PROTOCOL,
            hid::Request::SetProtocol => Self::SET_PROTOCOL,
        }
    }

    /// The Linux name, for logs.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self.0 {
            0x01 => "RESET",
            0x02 => "GET_REPORT",
            0x03 => "SET_REPORT",
            0x04 => "GET_IDLE",
            0x05 => "SET_IDLE",
            0x06 => "GET_PROTOCOL",
            0x07 => "SET_PROTOCOL",
            0x08 => "SET_POWER",
            _ => "reserved",
        }
    }
}

impl fmt::Debug for Opcode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}({:#x})", self.name(), self.0)
    }
}

/// `SET_POWER`'s argument (`I2C_HID_PWR_ON`, `I2C_HID_PWR_SLEEP`), carried
/// in the report-id nibble.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PowerState {
    /// `I2C_HID_PWR_ON`.
    On = 0,
    /// `I2C_HID_PWR_SLEEP`.
    Sleep = 1,
}

/// The longest encoded command: type/id byte, opcode, escaped id.
pub const MAX_COMMAND_LEN: usize = 3;

/// The report-id value that means "the id is in the third byte".
pub const REPORT_ID_ESCAPE: u8 = 0x0f;

/// One command as the command register receives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Command {
    /// The opcode (low nibble of the second byte; Linux writes the whole
    /// byte, and so does [`encode`](Self::encode)).
    pub opcode: Opcode,
    /// The 2-bit report type field (0 for `RESET`/`SET_POWER`).
    pub report_type: u8,
    /// The report id (for `SET_POWER`, the [`PowerState`]).
    pub report_id: u8,
}

impl Command {
    /// `RESET`.
    pub const RESET: Self = Self {
        opcode: Opcode::RESET,
        report_type: 0,
        report_id: 0,
    };

    /// `SET_POWER` to `state`.
    #[inline]
    #[must_use]
    pub const fn set_power(state: PowerState) -> Self {
        Self {
            opcode: Opcode::SET_POWER,
            report_type: 0,
            report_id: state as u8,
        }
    }

    /// A report command (`GET_REPORT`, `SET_REPORT`, ...).
    #[inline]
    #[must_use]
    pub const fn report(opcode: Opcode, ty: ReportType, report_id: u8) -> Self {
        Self {
            opcode,
            report_type: ty as u8,
            report_id,
        }
    }

    /// Encoded length: 2, or 3 when `report_id >= 15`.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> usize {
        if self.report_id < REPORT_ID_ESCAPE {
            2
        } else {
            3
        }
    }

    /// Never empty; for the `len`/`is_empty` pair.
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// `i2c_hid_encode_command`: the bytes (the first [`len`](Self::len)
    /// of them are meaningful). The report type is masked to its 2 bits.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; MAX_COMMAND_LEN] {
        let ty = (self.report_type & 3) << 4;
        if self.report_id < REPORT_ID_ESCAPE {
            [ty | self.report_id, self.opcode.0, 0]
        } else {
            [ty | REPORT_ID_ESCAPE, self.opcode.0, self.report_id]
        }
    }

    /// The device's view: a command at the front of `b`, and how many bytes
    /// it took. `None` if `b` is too short (an escaped id with no third
    /// byte). The opcode is the second byte's low nibble (bits 7:4 are
    /// reserved), the type bits 5:4 of the first byte (bits 7:6 reserved).
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8]) -> Option<(Self, usize)> {
        if b.len() < 2 {
            return None;
        }
        let report_type = (b[0] >> 4) & 3;
        let opcode = Opcode(b[1] & 0x0f);
        let nib = b[0] & 0x0f;
        if nib < REPORT_ID_ESCAPE {
            Some((
                Self {
                    opcode,
                    report_type,
                    report_id: nib,
                },
                2,
            ))
        } else if b.len() >= 3 {
            Some((
                Self {
                    opcode,
                    report_type,
                    report_id: b[2],
                },
                3,
            ))
        } else {
            None
        }
    }
}

/// Size of a register address and of a length field.
pub const WORD: usize = 2;

/// The longest fixed request: command register, a 3-byte command, data
/// register (`GET_REPORT`).
pub const MAX_FIXED_REQUEST: usize = WORD + MAX_COMMAND_LEN + WORD;

/// A short request built on the stack: the bytes and how many are used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    buf: [u8; MAX_FIXED_REQUEST],
    len: usize,
}

impl Request {
    /// The bytes to write.
    #[inline(always)]
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

/// `[command register][command]`: what `RESET` and `SET_POWER` write
/// (`i2c_hid_start_hwreset`, `i2c_hid_set_power_command`).
#[inline]
#[must_use]
pub const fn command_request(command_register: u16, cmd: &Command) -> Request {
    let r = command_register.to_le_bytes();
    let c = cmd.encode();
    Request {
        buf: [r[0], r[1], c[0], c[1], c[2], 0, 0],
        len: WORD + cmd.len(),
    }
}

/// `[command register][GET_REPORT command][data register]`: the write
/// half of `i2c_hid_get_report`, after which the host reads the
/// length-prefixed report back in the same transaction.
#[inline]
#[must_use]
pub const fn get_report_request(
    command_register: u16,
    data_register: u16,
    ty: ReportType,
    report_id: u8,
) -> Request {
    let cmd = Command::report(Opcode::GET_REPORT, ty, report_id);
    let r = command_register.to_le_bytes();
    let d = data_register.to_le_bytes();
    let c = cmd.encode();
    let n = cmd.len();
    let buf = if n == 2 {
        [r[0], r[1], c[0], c[1], d[0], d[1], 0]
    } else {
        [r[0], r[1], c[0], c[1], c[2], d[0], d[1]]
    };
    Request {
        buf,
        len: WORD + n + WORD,
    }
}

/// Bytes `i2c_hid_format_report` produces for `data_len` bytes of report
/// data: the 2-byte length, the report id when non-zero, the data. This is
/// also the value of the length field.
#[inline(always)]
#[must_use]
pub const fn report_len(report_id: u8, data_len: usize) -> usize {
    WORD + (report_id != 0) as usize + data_len
}

/// `i2c_hid_format_report`: `[length][report id if non-zero][data]` at the
/// front of `out`. Returns the bytes used, or `None` if `out` is too short
/// or the length does not fit the 16-bit field.
#[inline]
pub fn format_report(out: &mut [u8], report_id: u8, data: &[u8]) -> Option<usize> {
    let n = report_len(report_id, data.len());
    if n > usize::from(u16::MAX) || out.len() < n {
        return None;
    }
    out[..WORD].copy_from_slice(&(n as u16).to_le_bytes());
    let mut at = WORD;
    if report_id != 0 {
        out[at] = report_id;
        at += 1;
    }
    out[at..n].copy_from_slice(data);
    Some(n)
}

/// Bytes [`set_report_request`] writes.
#[inline(always)]
#[must_use]
pub const fn set_report_request_len(report_id: u8, data_len: usize) -> usize {
    let cmd_len = if report_id < REPORT_ID_ESCAPE { 2 } else { 3 };
    WORD + cmd_len + WORD + report_len(report_id, data_len)
}

/// `i2c_hid_set_or_send_report(.., do_set = true)`: `[command register]
/// [SET_REPORT command][data register][formatted report]` into `out`.
/// Returns the bytes used, or `None` if `out` is too short or the report
/// length overflows its field.
#[inline]
pub fn set_report_request(
    out: &mut [u8],
    command_register: u16,
    data_register: u16,
    ty: ReportType,
    report_id: u8,
    data: &[u8],
) -> Option<usize> {
    let cmd = Command::report(Opcode::SET_REPORT, ty, report_id);
    let head = WORD + cmd.len() + WORD;
    if out.len() < head {
        return None;
    }
    out[..WORD].copy_from_slice(&command_register.to_le_bytes());
    out[WORD..WORD + cmd.len()].copy_from_slice(&cmd.encode()[..cmd.len()]);
    out[WORD + cmd.len()..head].copy_from_slice(&data_register.to_le_bytes());
    let n = format_report(&mut out[head..], report_id, data)?;
    Some(head + n)
}

/// Bytes [`output_report_request`] writes.
#[inline(always)]
#[must_use]
pub const fn output_report_request_len(report_id: u8, data_len: usize) -> usize {
    WORD + report_len(report_id, data_len)
}

/// `i2c_hid_set_or_send_report(.., do_set = false)`: `[output register]
/// [formatted report]` into `out`.
#[inline]
pub fn output_report_request(
    out: &mut [u8],
    output_register: u16,
    report_id: u8,
    data: &[u8],
) -> Option<usize> {
    if out.len() < WORD {
        return None;
    }
    out[..WORD].copy_from_slice(&output_register.to_le_bytes());
    let n = format_report(&mut out[WORD..], report_id, data)?;
    Some(WORD + n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodings_match_linux() {
        assert_eq!(
            command_request(0x0005, &Command::RESET).as_bytes(),
            &[0x05, 0x00, 0x00, 0x01]
        );
        assert_eq!(
            command_request(0x0005, &Command::set_power(PowerState::Sleep)).as_bytes(),
            &[0x05, 0x00, 0x01, 0x08]
        );
        assert_eq!(
            get_report_request(0x0005, 0x0006, ReportType::Feature, 3).as_bytes(),
            &[0x05, 0x00, 0x33, 0x02, 0x06, 0x00]
        );
        assert_eq!(
            get_report_request(0x0005, 0x0006, ReportType::Input, 0x20).as_bytes(),
            &[0x05, 0x00, 0x1f, 0x02, 0x20, 0x06, 0x00]
        );
        let mut out = [0u8; 16];
        let n =
            set_report_request(&mut out, 5, 6, ReportType::Feature, 0x20, &[0xaa, 0xbb]).unwrap();
        assert_eq!(
            &out[..n],
            &[
                0x05, 0x00, 0x3f, 0x03, 0x20, 0x06, 0x00, 0x05, 0x00, 0x20, 0xaa, 0xbb
            ]
        );
        assert_eq!(n, set_report_request_len(0x20, 2));
        let n = output_report_request(&mut out, 4, 0, &[1, 2, 3]).unwrap();
        assert_eq!(&out[..n], &[0x04, 0x00, 0x05, 0x00, 1, 2, 3]);
        assert_eq!(n, output_report_request_len(0, 3));
        assert!(output_report_request(&mut out[..6], 4, 0, &[1, 2, 3]).is_none());
    }

    #[test]
    fn decode_reads_back() {
        let c = Command::report(Opcode::SET_REPORT, ReportType::Output, 15);
        let b = c.encode();
        assert_eq!(Command::decode(&b), Some((c, 3)));
        assert_eq!(Command::decode(&b[..2]), None);
        assert_eq!(Command::decode(&[0x00]), None);
        assert_eq!(std::format!("{:?}", Opcode::SET_POWER), "SET_POWER(0x8)");
        for r in hid::Request::ALL {
            assert_ne!(Opcode::for_request(r).name(), "reserved");
        }
        assert_eq!(Opcode::for_request(hid::Request::SetIdle), Opcode::SET_IDLE);
    }
}
