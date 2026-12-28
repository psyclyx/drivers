//! Builds tuning containers.
//!
//! linux: tfa98xx_parameters.h.
use tfa98xx::Field;

/// An entry of a list, with its data.
#[derive(Clone, Debug)]
pub struct Entry {
    kind: u8,
    data: Vec<u8>,
}
/// Set a field.
pub fn field(f: Field, value: u16) -> Entry {
    let mut data = value.to_le_bytes().to_vec();
    data.extend(f.0.to_le_bytes());
    Entry { kind: 16, data }
}
/// Replace register bits.
pub fn register(address: u8, value: u16, mask: u16) -> Entry {
    let mut data = vec![address];
    data.extend(value.to_le_bytes());
    data.extend(mask.to_le_bytes());
    Entry { kind: 2, data }
}
/// Start the defaults section.
pub const fn defaults() -> Entry {
    Entry {
        kind: 17,
        data: Vec::new(),
    }
}
/// Skip the register reset.
pub fn no_init() -> Entry {
    Entry {
        kind: 24,
        data: vec![1],
    }
}
/// A packed DSP message.
pub fn command(message: &[u8]) -> Entry {
    let mut data = (message.len() as u16).to_le_bytes().to_vec();
    data.extend(message);
    Entry { kind: 21, data }
}
/// A DSP message of 32-bit words. The command is in wire order.
pub fn words(command: [u8; 3], words: &[i32]) -> Entry {
    let mut data = vec![words.len() as u8, command[2], command[1], command[0]];
    data.extend(words.iter().flat_map(|w| w.to_le_bytes()));
    Entry { kind: 10, data }
}
/// An embedded file. `skip` bytes of header follow the common one.
pub fn file(id: [u8; 2], version: u8, skip: usize, body: &[u8]) -> Entry {
    let size = 36 + skip + body.len();
    let mut data = vec![0; 4];
    data.extend((size as u32).to_le_bytes());
    data.extend(id);
    data.extend([version, b'_', b'0', b'0']);
    data.extend((size as u16).to_le_bytes());
    data.resize(8 + 36 + skip, 0);
    data.extend(body);
    Entry { kind: 4, data }
}
/// A volume step: field settings and messages with their type.
pub type Step<'a> = (&'a [(Field, u8)], &'a [(u8, &'a [u8])]);
/// A volume file.
pub fn volume(steps: &[Step<'_>]) -> Entry {
    let mut body = Vec::new();
    for (fields, messages) in steps {
        body.push(fields.len() as u8);
        for (f, v) in *fields {
            body.extend(f.0.to_be_bytes());
            body.extend([0, *v]);
        }
        body.push(messages.len() as u8);
        for (kind, m) in *messages {
            let n = if *kind == 3 { m.len() } else { m.len() / 3 };
            body.push(*kind);
            body.extend(&(n as u32).to_be_bytes()[1..]);
            body.extend(*m);
        }
    }
    let mut with_count = vec![0, 0, 0, steps.len() as u8];
    with_count.extend(body);
    file(*b"VP", b'3', 0, &with_count)
}
/// A named profile.
#[derive(Clone, Debug)]
pub struct Profile {
    /// Name.
    pub name: &'static str,
    /// Switch group.
    pub group: u8,
    /// Entries.
    pub entries: Vec<Entry>,
}
/// A named amplifier.
#[derive(Clone, Debug)]
pub struct Device {
    /// I²C address.
    pub address: u8,
    /// Entries before the profiles.
    pub entries: Vec<Entry>,
    /// Profiles.
    pub profiles: Vec<Profile>,
}

struct Writer(Vec<u8>);
impl Writer {
    fn link(&mut self, at: usize, kind: u8, to: usize) {
        let v = (to as u32) | u32::from(kind) << 24;
        self.0[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn space(&mut self, n: usize) -> usize {
        let at = self.0.len();
        self.0.resize(at + n, 0);
        at
    }
    fn data(&mut self, d: &[u8]) -> usize {
        let at = self.0.len();
        self.0.extend(d);
        at
    }
    fn entries(&mut self, at: usize, entries: &[Entry]) {
        for (i, e) in entries.iter().enumerate() {
            let to = self.data(&e.data);
            self.link(at + i * 4, e.kind, to);
        }
    }
}
/// Assemble a container.
pub fn build(devices: &[Device]) -> Vec<u8> {
    let mut w = Writer(Vec::new());
    w.data(b"PM1_01");
    w.space(40);
    w.0[40] = devices.len() as u8;
    let index = w.space(devices.len() * 4);
    for (i, d) in devices.iter().enumerate() {
        let n = d.entries.len() + d.profiles.len();
        let at = w.space(12 + n * 4);
        w.link(index + i * 4, 0, at);
        w.0[at] = n as u8;
        w.0[at + 2] = d.address;
        let to = w.data(b"amplifier\0");
        w.link(at + 8, 3, to);
        w.entries(at + 12, &d.entries);
        for (j, p) in d.profiles.iter().enumerate() {
            let list = w.space(8 + p.entries.len() * 4);
            w.link(at + 12 + (d.entries.len() + j) * 4, 1, list);
            w.0[list] = p.entries.len() as u8 + 1;
            w.0[list + 1] = p.group;
            w.0[list + 2..list + 4].copy_from_slice(&0x1234u16.to_le_bytes());
            let name = w.data(p.name.as_bytes());
            w.data(&[0]);
            w.link(list + 4, 3, name);
            w.entries(list + 8, &p.entries);
        }
    }
    seal(&mut w.0);
    w.0
}
/// Fix the size and the checksum after an edit.
pub fn seal(b: &mut [u8]) {
    let n = b.len() as u32;
    b[6..10].copy_from_slice(&n.to_le_bytes());
    let crc = !hw::crc32::le(!0, &b[14..]);
    b[10..14].copy_from_slice(&crc.to_le_bytes());
}
/// Digital gain, a field the example profiles change.
pub const GAIN: Field = Field(0x5257);
/// The speaker's DSP message of the example container.
pub const MODEL: [u8; 6] = [0x00, 0x81, 0x06, 0x11, 0x22, 0x33];
/// Two amplifiers with music and voice at 48 kHz, a second music profile
/// at 44.1 kHz and a receiver profile in the group of voice.
pub fn example() -> Vec<u8> {
    use tfa98xx::regs::AUDFS;
    let device = |address, slot| Device {
        address,
        entries: vec![
            field(Field(0x2183), slot),
            register(0x20, 0x0001, 0x0001),
            file(*b"SP", b'3', 40, &MODEL),
        ],
        profiles: vec![
            Profile {
                name: "music.48",
                group: 0,
                entries: vec![
                    field(AUDFS, 8),
                    field(GAIN, 0x40),
                    volume(&[
                        (
                            &[(GAIN, 0x44)],
                            &[(0, &[0, 0x81, 2, 1, 2, 3]), (3, b"note")],
                        ),
                        (&[(GAIN, 0x33)], &[(2, &[0, 0x81, 8, 4, 5, 6])]),
                    ]),
                    defaults(),
                    field(GAIN, 0x10),
                ],
            },
            Profile {
                name: "music.44",
                group: 0,
                entries: vec![field(AUDFS, 7), field(GAIN, 0x41), defaults()],
            },
            Profile {
                name: "voice",
                group: 2,
                entries: vec![
                    field(Field(0x5f54), 9),
                    words([0, 0x80, 0x0a], &[1, -2]),
                    field(GAIN, 0x55),
                    defaults(),
                    field(Field(0x5f54), 0),
                ],
            },
            Profile {
                name: "receiver",
                group: 2,
                entries: vec![field(GAIN, 0x22), command(&[0, 0x81, 1])],
            },
        ],
    };
    build(&[device(0x34, 0), device(0x35, 1)])
}
