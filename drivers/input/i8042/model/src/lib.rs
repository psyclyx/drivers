//! # halos-i8042-model
//!
//! A software i8042 keyboard controller with a PS/2 keyboard and a PS/2
//! mouse behind it, implementing [`sim::Device`], for exercising
//! `halos-i8042` against something that behaves like silicon:
//!
//! * the two registers at the caller's offsets (data, command/status), the
//!   status byte with `OBF`/`IBF`/`SYSFLAG`/`CMDDAT`/`KEYLOCK`/`AUXDATA`
//!   and, in multiplexed mode, the MUX port in bits 7:6; `IBF` is held for
//!   a configurable latency after every write so the driver's
//!   `i8042_wait_write` path is exercised;
//! * the controller commands Linux uses: read/write CTR (`0x20`/`0x60`),
//!   self test (`0xaa` → `0x55`), keyboard and AUX interface tests
//!   (`0xab`/`0xa9`), keyboard and AUX enable/disable (`0xae`/`0xad`,
//!   `0xa8`/`0xa7`), keyboard and AUX loopback (`0xd2`/`0xd3`), AUX send
//!   (`0xd4`), the active-multiplexing prefixes (`0x90..0x93`) and the
//!   `0xf0 0x56 0xa4` MUX handshake, pulse output (`0xfe`);
//! * a PS/2 keyboard answering reset (BAT after a delay), get id (`0xab
//!   0x83`, or `0xab 0x41` when the controller translates, as QEMU does),
//!   scancode set select/query, LEDs, typematic, enable/disable/defaults,
//!   echo, resend; `press`/`release` injection producing scancode set 2
//!   bytes that the controller translates to set 1 when `CTR.XLATE` is set;
//! * a PS/2 mouse answering reset (`0xaa 0x00`), get id, sample rate with
//!   the IntelliMouse (200, 100, 80 → id 3) and Explorer (then 200, 200, 80
//!   → id 4) detection sequences, resolution, scaling, stream/remote mode,
//!   enable/disable/defaults, status request, poll; `move` injection
//!   producing 3- or 4-byte packets;
//! * fault injection: the self test failing or never answering, `IBF`
//!   stuck, `OBF` stuck (no controller), an AUX loopback that answers with
//!   the inverted byte or on the keyboard interface, a keyboard that NAKs
//!   or stays silent, a mouse that does not ACK, a stray AUX byte for
//!   sync-loss tests, a controller that vanishes from the bus.
//!
//! The model decodes command words, scancode tables and mouse packets with
//! `i8042::wire`; everything about *behaviour* is written here
//! independently (from the i8042 and PS/2 protocol descriptions and from
//! QEMU's `hw/input/pckbd.c` / `ps2.c` where they are silent), so the two
//! check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use i8042::regs::{Ctr, I8042_COMMAND, I8042_DATA, I8042_RET_CTL_TEST, Status};
use i8042::synaptics::query;
use i8042::wire::mouse::{MouseEvent, MouseProtocol, encode_packet};
use i8042::wire::set2::xlate;
use sim::{Ctx, Device, Presence, Width};

/// Scancode set 2 bytes the model understands as prefixes.
const RELEASE: u8 = 0xf0;
const EMUL0: u8 = 0xe0;
const ACK: u8 = 0xfa;
const NAK: u8 = 0xfe;
const BAT: u8 = 0xaa;

/// The keyboard behind the controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KbdDesc {
    /// The second id byte when the controller does not translate (QEMU:
    /// `0x83`, an MF2 keyboard; a translating controller answers `0x41`).
    pub id_raw: u8,
    /// Time from `0xff` to the BAT byte.
    pub reset_delay: Duration,
}

impl Default for KbdDesc {
    fn default() -> Self {
        Self {
            id_raw: 0x83,
            reset_delay: Duration::from_micros(500),
        }
    }
}

/// The mouse behind the controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MouseDesc {
    /// Answers the IntelliMouse rate sequence with id 3.
    pub intellimouse: bool,
    /// Answers the Explorer rate sequence with id 4 (implies IntelliMouse).
    pub explorer: bool,
    /// It is a Synaptics touchpad that answers these queries.
    pub synaptics: Option<SynapticsDesc>,
    /// It is a pointing stick: the two bytes that `0xe1` is answered with.
    pub trackpoint: Option<[u8; 2]>,
    /// Time from `0xff` to the `0xaa 0x00` announcement.
    pub reset_delay: Duration,
}

impl Default for MouseDesc {
    fn default() -> Self {
        Self {
            intellimouse: true,
            explorer: true,
            synaptics: None,
            trackpoint: None,
            reset_delay: Duration::from_micros(500),
        }
    }
}

/// A Synaptics touchpad: a query is four resolutions of two bits each, and
/// the status request after them gets its answer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SynapticsDesc {
    /// The answers by query. Others get the status of a mouse.
    pub answers: Vec<(u8, [u8; 3])>,
}

impl SynapticsDesc {
    /// A clickpad with a pointing stick behind it, whose buttons are wired
    /// to the pad, and with an SMBus.
    #[must_use]
    pub fn intertouch() -> Self {
        Self {
            answers: vec![
                (query::IDENTIFY, [0x01, 0x47, 0x08]),
                (query::MODEL, [0x01, 0xe2, 0xb1]),
                (query::FIRMWARE_ID, [0x12, 0x34, 0x56]),
                // Board 3157, and there is a query 0x10.
                (query::MODES, [0x32, 0x55, 0x00]),
                (query::CAPABILITIES, [0xf0, 0x00, 0xa3]),
                (query::EXT_CAPAB, [0x94, 0x33, 0x00]),
                (query::EXT_CAPAB_0C, [0x12, 0x6e, 0x00]),
                (query::MEXT_CAPAB_10, [0x01, 0x00, 0x00]),
            ],
        }
    }
}

/// Static controller properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Byte offset of the data register.
    pub data_off: usize,
    /// Byte offset of the command/status register.
    pub cmd_off: usize,
    /// The controller has an AUX interface (a PS/2, not an AT, controller).
    pub has_aux: bool,
    /// Active multiplexing: the `0xf0 0x56 0xa4` handshake answers with
    /// `mux_version` and bytes carry their port in the status register.
    pub has_mux: bool,
    /// The version byte a MUX controller answers.
    pub mux_version: u8,
    /// CTR at power-on (what the BIOS left): QEMU/SeaBIOS leave
    /// `KBDINT | SYSFLAG | XLATE` (`0x45`) with both ports enabled.
    pub initial_ctr: u8,
    /// The self test answers `0x55`.
    pub selftest_ok: bool,
    /// The keyboard lock switch is active (`I8042_STR_KEYLOCK` clear).
    pub keylock_active: bool,
    /// How long `IBF` stays set after a write.
    pub ibf_latency: Duration,
    /// How long a device takes to answer a byte.
    pub device_latency: Duration,
    /// The keyboard, if plugged in.
    pub keyboard: Option<KbdDesc>,
    /// The mouse, if plugged in (on MUX port 0 when multiplexing).
    pub mouse: Option<MouseDesc>,
}

impl Default for ModelConfig {
    /// QEMU's q35 i8042: AUX, no MUX, translating, a keyboard and an
    /// IntelliMouse-Explorer-capable mouse.
    fn default() -> Self {
        Self {
            data_off: I8042_DATA.offset,
            cmd_off: I8042_COMMAND.offset,
            has_aux: true,
            has_mux: false,
            mux_version: 0x51,
            initial_ctr: 0x45,
            selftest_ok: true,
            keylock_active: false,
            ibf_latency: Duration::from_micros(10),
            device_latency: Duration::from_micros(20),
            keyboard: Some(KbdDesc::default()),
            mouse: Some(MouseDesc::default()),
        }
    }
}

/// Misbehaviour to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The self test answers `0xfc` instead of `0x55`.
    SelftestFails,
    /// The controller never consumes a write: `IBF` stays set.
    IbfStuck,
    /// `OBF` stays set with a byte that never goes away (no controller).
    ObfStuck,
    /// `AUX_LOOP` answers the inverted byte (loop broken, interface fine).
    AuxLoopInverted,
    /// `AUX_LOOP` answers on the keyboard interface (an AT controller).
    AuxLoopOnKbd,
    /// The keyboard NAKs the next `n` bytes it is sent.
    KbdNak {
        /// How many bytes.
        n: u8,
    },
    /// The keyboard answers nothing.
    KbdSilent,
    /// The mouse answers nothing.
    MouseSilent,
    /// The next byte the mouse is sent is answered with `0xfc` after a NAK.
    MouseError,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Controller commands written to the command register.
    pub commands: u64,
    /// Bytes written to the data register.
    pub data_writes: u64,
    /// Bytes the driver read from the data register.
    pub data_reads: u64,
    /// Bytes sent to the keyboard.
    pub kbd_bytes: u64,
    /// Bytes sent to the mouse.
    pub aux_bytes: u64,
    /// Register accesses of a width other than 8 bits.
    pub bad_width: u64,
    /// Accesses to an offset that is neither register.
    pub bad_offset: u64,
    /// Data written while the controller expected nothing (dropped by the
    /// keyboard being absent or disabled).
    pub dropped: u64,
}

/// One byte waiting in the controller's output buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OutByte {
    data: u8,
    aux: bool,
    mux_port: u8,
}

/// A write the controller has not consumed yet (`IBF` set meanwhile).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Pending {
    value: u8,
    command: bool,
    ready_at: Instant,
}

/// A PS/2 keyboard.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KbdModel {
    desc: KbdDesc,
    /// Scanning enabled (`0xf4`).
    pub scanning: bool,
    /// Scancode set in use (1..=3).
    pub set: u8,
    /// LED byte from the last `0xed`.
    pub leds: u8,
    /// Typematic byte from the last `0xf3`.
    pub typematic: u8,
    /// Keys currently pressed (set-2 codes), for `release` sanity.
    pending_cmd: Option<u8>,
    out: VecDeque<(u8, Instant)>,
    last_sent: u8,
    nak_left: u8,
    silent: bool,
}

impl KbdModel {
    fn new(desc: KbdDesc) -> Self {
        Self {
            desc,
            scanning: true,
            set: 2,
            leds: 0,
            typematic: 0x2b,
            pending_cmd: None,
            out: VecDeque::new(),
            last_sent: 0,
            nak_left: 0,
            silent: false,
        }
    }

    fn defaults(&mut self) {
        self.set = 2;
        self.typematic = 0x2b;
        self.leds = 0;
        self.pending_cmd = None;
    }

    fn queue(&mut self, at: Instant, bytes: &[u8]) {
        for &b in bytes {
            self.out.push_back((b, at));
            self.last_sent = b;
        }
    }

    /// A byte from the host (`ps2_write_keyboard`).
    fn write(&mut self, now: Instant, latency: Duration, translate: bool, byte: u8) {
        if self.silent {
            return;
        }
        let at = now + latency;
        if self.nak_left > 0 {
            self.nak_left -= 1;
            self.pending_cmd = None;
            self.queue(at, &[NAK]);
            return;
        }
        if let Some(cmd) = self.pending_cmd.take() {
            match cmd {
                0xed => {
                    self.leds = byte & 7;
                    self.queue(at, &[ACK]);
                }
                0xf0 => {
                    if byte == 0 {
                        // Answer the set in use; a translating controller
                        // reports the set-1-looking value as QEMU does (0x43/0x41/0x3f).
                        let v = if translate {
                            [0, 0x43, 0x41, 0x3f][usize::from(self.set)]
                        } else {
                            self.set
                        };
                        self.queue(at, &[ACK, v]);
                    } else if (1..=3).contains(&byte) {
                        self.set = byte;
                        self.queue(at, &[ACK]);
                    } else {
                        self.queue(at, &[NAK]);
                    }
                }
                0xf3 => {
                    self.typematic = byte & 0x7f;
                    self.queue(at, &[ACK]);
                }
                _ => self.queue(at, &[NAK]),
            }
            return;
        }
        match byte {
            0xff => {
                self.defaults();
                self.scanning = true;
                self.out.clear();
                self.queue(at, &[ACK]);
                let bat_at = now + self.desc.reset_delay;
                self.out.push_back((BAT, bat_at));
            }
            0xf2 => {
                let id1 = if translate { 0x41 } else { self.desc.id_raw };
                self.queue(at, &[ACK, 0xab, id1]);
            }
            0xed | 0xf0 | 0xf3 => {
                self.pending_cmd = Some(byte);
                self.queue(at, &[ACK]);
            }
            0xf4 => {
                self.scanning = true;
                self.queue(at, &[ACK]);
            }
            0xf5 => {
                self.defaults();
                self.scanning = false;
                self.queue(at, &[ACK]);
            }
            0xf6 => {
                self.defaults();
                self.queue(at, &[ACK]);
            }
            0xee => self.queue(at, &[0xee]),
            0xfe => {
                let last = self.last_sent;
                self.queue(at, &[last]);
            }
            // Set-3 make/break/repeat modes (0xf7..=0xfd) and the IBM
            // extra-key enable (0xea, 0xeb) are accepted by real MF2
            // keyboards only partly; a NAK is what a plain keyboard does for
            // those and for any unknown command.
            _ => self.queue(at, &[NAK]),
        }
    }

    /// Scancode set 2 make code for `code`, with an `0xe0` prefix when
    /// `extended`, as the keyboard would send it (before translation).
    fn press_bytes(extended: bool, code: u8, release: bool) -> Vec<u8> {
        let mut v = Vec::with_capacity(3);
        if extended {
            v.push(EMUL0);
        }
        if release {
            v.push(RELEASE);
        }
        v.push(code);
        v
    }
}

/// A PS/2 mouse.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MouseModel {
    desc: MouseDesc,
    /// Id as `0xf2` answers it (0, 3 or 4).
    pub id: u8,
    /// Sample rate (Hz).
    pub rate: u8,
    /// Resolution code 0..=3.
    pub resolution: u8,
    /// 2:1 scaling.
    pub scale21: bool,
    /// Reporting enabled (`0xf4`).
    pub reporting: bool,
    /// Remote (polled) mode rather than stream mode.
    pub remote: bool,
    rates: [u8; 3],
    /// The last four resolutions, and how many came without anything else.
    slices: (u8, u8),
    pending_cmd: Option<u8>,
    out: VecDeque<(u8, Instant)>,
    /// Last injected motion, for `0xeb` poll answers.
    last: MouseEvent,
    silent: bool,
    error_next: bool,
}

impl MouseModel {
    fn new(desc: MouseDesc) -> Self {
        Self {
            desc,
            id: 0,
            rate: 100,
            resolution: 2,
            scale21: false,
            reporting: false,
            remote: false,
            rates: [0; 3],
            slices: (0, 0),
            pending_cmd: None,
            out: VecDeque::new(),
            last: MouseEvent::default(),
            silent: false,
            error_next: false,
        }
    }

    fn defaults(&mut self) {
        self.rate = 100;
        self.resolution = 2;
        self.scale21 = false;
        self.reporting = false;
        self.remote = false;
        self.pending_cmd = None;
    }

    /// Packet format for the current id.
    #[must_use]
    pub fn protocol(&self) -> MouseProtocol {
        match self.id {
            3 => MouseProtocol::IntelliMouse,
            4 => MouseProtocol::Explorer,
            _ => MouseProtocol::Ps2,
        }
    }

    fn queue(&mut self, at: Instant, bytes: &[u8]) {
        for &b in bytes {
            self.out.push_back((b, at));
        }
    }

    /// `intellimouse_detect` / `im_explorer_detect` as the mouse sees them:
    /// the last three sample rates (`psmouse-base.c` sends them with
    /// `SETRATE`), checked after each `0xf3`.
    fn note_rate(&mut self, rate: u8) {
        self.rates = [self.rates[1], self.rates[2], rate];
        if self.rates == [200, 100, 80] && self.desc.intellimouse && self.id == 0 {
            self.id = 3;
        } else if self.rates == [200, 200, 80] && self.desc.explorer && self.id == 3 {
            self.id = 4;
        }
    }

    /// What a touchpad answers to a status request now.
    fn synaptics_answer(&self) -> Option<[u8; 3]> {
        let (query, 4) = self.slices else { return None };
        let all = &self.desc.synaptics.as_ref()?.answers;
        all.iter().find(|a| a.0 == query).map(|a| a.1)
    }

    /// A byte from the host (`ps2_write_mouse`).
    fn write(&mut self, now: Instant, latency: Duration, byte: u8) {
        if self.silent {
            return;
        }
        let at = now + latency;
        if self.error_next {
            self.error_next = false;
            self.pending_cmd = None;
            // NAK, then 0xfc to the resend.
            self.queue(at, &[NAK]);
            self.out.push_back((0xfc, at + latency));
            return;
        }
        if let Some(cmd) = self.pending_cmd.take() {
            match cmd {
                0xf3 => {
                    self.rate = byte;
                    self.note_rate(byte);
                    self.queue(at, &[ACK]);
                }
                0xe8 => {
                    self.resolution = byte & 3;
                    let (all, n) = self.slices;
                    self.slices = (all << 2 | byte & 3, (n + 1).min(4));
                    self.queue(at, &[ACK]);
                }
                _ => self.queue(at, &[NAK]),
            }
            return;
        }
        if !matches!(byte, 0xe8 | 0xe9) {
            self.slices.1 = 0;
        }
        match byte {
            0xff => {
                self.defaults();
                self.id = 0;
                self.out.clear();
                self.queue(at, &[ACK]);
                let bat_at = now + self.desc.reset_delay;
                self.out.push_back((BAT, bat_at));
                self.out.push_back((0x00, bat_at));
            }
            0xf2 => {
                let id = self.id;
                self.queue(at, &[ACK, id]);
            }
            0xf3 | 0xe8 => {
                self.pending_cmd = Some(byte);
                self.queue(at, &[ACK]);
            }
            0xe6 => {
                self.scale21 = false;
                self.queue(at, &[ACK]);
            }
            0xe7 => {
                self.scale21 = true;
                self.queue(at, &[ACK]);
            }
            0xf4 => {
                self.reporting = true;
                self.queue(at, &[ACK]);
            }
            0xf5 => {
                self.reporting = false;
                self.queue(at, &[ACK]);
            }
            0xf6 => {
                self.defaults();
                self.queue(at, &[ACK]);
            }
            0xea => {
                self.remote = false;
                self.queue(at, &[ACK]);
            }
            0xf0 => {
                self.remote = true;
                self.queue(at, &[ACK]);
            }
            0xec => self.queue(at, &[ACK]),
            0xe1 if self.desc.trackpoint.is_some() => {
                let id = self.desc.trackpoint.unwrap_or_default();
                self.queue(at, &[ACK]);
                self.queue(at, &id);
            }
            0xe9 => {
                let status = (u8::from(self.remote) << 6)
                    | (u8::from(self.reporting) << 5)
                    | (u8::from(self.scale21) << 4)
                    | (self.last.buttons & 7);
                let plain = [status, self.resolution, self.rate];
                let answer = self.synaptics_answer().unwrap_or(plain);
                self.queue(at, &[ACK]);
                self.queue(at, &answer);
            }
            0xeb => {
                let p = encode_packet(self.protocol(), self.last);
                let n = self.protocol().packet_size();
                self.queue(at, &[ACK]);
                self.queue(at, &p[..n]);
                self.last = MouseEvent {
                    buttons: self.last.buttons,
                    ..MouseEvent::default()
                };
            }
            _ => self.queue(at, &[NAK]),
        }
    }
}

/// The controller.
#[derive(Debug)]
pub struct I8042Model {
    cfg: ModelConfig,
    now: Instant,
    ctr: u8,
    /// Status bit 3: last write was to the command register.
    cmddat: bool,
    pending: Option<Pending>,
    /// A controller command waiting for its data byte (`0x60`, `0xd1`..`0xd4`, `0x90+n` data).
    expect_data: Option<u8>,
    /// `0x90..0x93` prefix in effect for the next command.
    mux_sel: Option<u8>,
    mux_mode: bool,
    mux_step: u8,
    obuf: VecDeque<OutByte>,
    kbd: Option<KbdModel>,
    mouse: Option<MouseModel>,
    faults: Vec<Fault>,
    presence: Presence,
    /// Counters.
    pub stats: Stats,
}

impl I8042Model {
    /// A controller as `cfg` describes it, at power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let kbd = cfg.keyboard.clone().map(KbdModel::new);
        let mouse = cfg.mouse.clone().map(MouseModel::new);
        let window = cfg.data_off.max(cfg.cmd_off) + 1;
        Self {
            ctr: cfg.initial_ctr,
            cfg,
            now: Instant::ZERO,
            cmddat: false,
            pending: None,
            expect_data: None,
            mux_sel: None,
            mux_mode: false,
            mux_step: 0,
            obuf: VecDeque::new(),
            kbd,
            mouse,
            faults: Vec::new(),
            presence: Presence::new(window),
            stats: Stats::default(),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::KbdNak { n } => {
                if let Some(k) = &mut self.kbd {
                    k.nak_left = n;
                }
            }
            Fault::KbdSilent => {
                if let Some(k) = &mut self.kbd {
                    k.silent = true;
                }
            }
            Fault::MouseSilent => {
                if let Some(m) = &mut self.mouse {
                    m.silent = true;
                }
            }
            Fault::MouseError => {
                if let Some(m) = &mut self.mouse {
                    m.error_next = true;
                }
            }
            Fault::ObfStuck => self.obuf.push_front(OutByte {
                data: 0xff,
                aux: false,
                mux_port: 0,
            }),
            _ => {}
        }
        self.faults.push(f);
    }
    /// Forget every injected fault (devices made silent stay silent until reset).
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        if let Some(k) = &mut self.kbd {
            k.silent = false;
            k.nak_left = 0;
        }
        if let Some(m) = &mut self.mouse {
            m.silent = false;
            m.error_next = false;
        }
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    /// Leave the bus: every read answers all ones, writes vanish.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// The command byte as the controller holds it.
    #[must_use]
    pub fn ctr(&self) -> Ctr {
        Ctr(self.ctr)
    }
    /// Multiplexed mode active.
    #[must_use]
    pub fn mux_mode(&self) -> bool {
        self.mux_mode
    }
    /// The keyboard.
    #[must_use]
    pub fn keyboard(&self) -> Option<&KbdModel> {
        self.kbd.as_ref()
    }
    /// The mouse.
    #[must_use]
    pub fn mouse(&self) -> Option<&MouseModel> {
        self.mouse.as_ref()
    }
    /// Unplug or plug a keyboard.
    pub fn set_keyboard(&mut self, desc: Option<KbdDesc>) {
        self.kbd = desc.map(KbdModel::new);
    }
    /// Unplug or plug a mouse.
    pub fn set_mouse(&mut self, desc: Option<MouseDesc>) {
        self.mouse = desc.map(MouseModel::new);
    }
    /// Bytes waiting in the controller's output buffer.
    #[must_use]
    pub fn output_pending(&self) -> usize {
        self.obuf.len()
    }

    /// Press (`release == false`) or release a key: `code` is its scancode
    /// set 2 make code, `extended` adds the `0xe0` prefix. Nothing is sent
    /// without a keyboard or while its scanning is disabled.
    pub fn key(&mut self, code: u8, extended: bool, release: bool) {
        let now = self.now;
        if let Some(k) = &mut self.kbd
            && k.scanning
        {
            let bytes = KbdModel::press_bytes(extended, code, release);
            k.queue(now, &bytes);
        }
    }
    /// Press then release `code`.
    pub fn tap(&mut self, code: u8, extended: bool) {
        self.key(code, extended, false);
        self.key(code, extended, true);
    }
    /// Move the mouse / change its buttons: queues one packet in the
    /// mouse's current format if reporting is on in stream mode.
    pub fn mouse_move(&mut self, ev: MouseEvent) {
        let now = self.now;
        if let Some(m) = &mut self.mouse {
            m.last = ev;
            if m.reporting && !m.remote {
                let p = encode_packet(m.protocol(), ev);
                let n = m.protocol().packet_size();
                m.queue(now, &p[..n]);
            }
        }
    }
    /// Put a raw byte on the AUX interface, as a mouse out of sync would.
    pub fn stray_aux_byte(&mut self, byte: u8) {
        let now = self.now;
        if let Some(m) = &mut self.mouse {
            m.queue(now, &[byte]);
        }
    }

    // --- internals -----------------------------------------------------------

    fn kbd_enabled(&self) -> bool {
        self.ctr & 0x10 == 0
    }
    fn aux_enabled(&self) -> bool {
        self.ctr & 0x20 == 0
    }
    fn translate(&self) -> bool {
        self.ctr & 0x40 != 0
    }

    fn push_out(&mut self, data: u8, aux: bool, mux_port: u8) {
        self.obuf.push_back(OutByte {
            data,
            aux,
            mux_port,
        });
    }

    /// Move device bytes whose time has come into the output buffer (one
    /// at a time: the real part has a one-byte buffer, and the driver's
    /// flush loop must see `OBF` drop between bytes).
    fn pump(&mut self) {
        if !self.obuf.is_empty() {
            return;
        }
        let now = self.now;
        let translate = self.translate();
        if self.kbd_enabled()
            && let Some(k) = &mut self.kbd
            && let Some(&(b, at)) = k.out.front()
            && at <= now
        {
            k.out.pop_front();
            // The controller translates scancodes, not command replies;
            // a release prefix becomes bit 7 of the next byte.
            let data = if translate && Self::is_scancode(b) {
                if b == RELEASE {
                    // Fold into the next byte when it arrives.
                    if let Some(&(nb, nat)) = k.out.front()
                        && nat <= now
                    {
                        k.out.pop_front();
                        xlate(nb) | 0x80
                    } else {
                        // Keep the prefix for the next pump.
                        k.out.push_front((b, at));
                        return;
                    }
                } else {
                    xlate(b)
                }
            } else {
                b
            };
            self.push_out(data, false, 0);
            return;
        }
        if self.aux_enabled()
            && let Some(m) = &mut self.mouse
            && let Some(&(b, at)) = m.out.front()
            && at <= now
        {
            m.out.pop_front();
            self.push_out(b, true, 0);
        }
    }

    /// Is `b` a scancode (translated) rather than a protocol reply?
    fn is_scancode(b: u8) -> bool {
        !matches!(b, ACK | NAK | BAT | 0xee | 0xfc | 0xff | 0xe0 | 0xe1 | 0x00)
            && b != 0xab
            && b != 0x83
            && b != 0x41
    }

    fn status(&self) -> u8 {
        let mut s = 0u8;
        if let Some(front) = self.obuf.front() {
            s |= Status::OBF.mask();
            if front.aux {
                s |= Status::AUXDATA.mask();
                if self.mux_mode {
                    s |= front.mux_port << 6;
                }
            }
        }
        if self.pending.is_some() || self.has(Fault::IbfStuck) {
            s |= Status::IBF.mask();
        }
        // Bit 2 is the system flag on a legacy controller and MUXERR in
        // multiplexed mode (no MUX errors are modelled).
        if self.ctr & 0x04 != 0 && !self.mux_mode {
            s |= Status::MUXERR.mask();
        }
        if self.cmddat {
            s |= Status::CMDDAT.mask();
        }
        if !self.cfg.keylock_active {
            s |= Status::KEYLOCK.mask();
        }
        s
    }

    /// Consume the pending write once its latency has passed.
    fn consume(&mut self) {
        let Some(p) = self.pending else {
            return;
        };
        if p.ready_at > self.now || self.has(Fault::IbfStuck) {
            return;
        }
        self.pending = None;
        if p.command {
            self.command(p.value);
        } else {
            self.data(p.value, p.ready_at);
        }
    }

    fn command(&mut self, cmd: u8) {
        self.stats.commands += 1;
        // A MUX prefix applies to the command that follows.
        let sel = self.mux_sel.take();
        match cmd {
            0x20 => {
                let c = self.ctr;
                self.push_out(c, false, 0);
            }
            0x60 | 0xd1 | 0xd2 | 0xd3 | 0xd4 => self.expect_data = Some(cmd),
            0xaa => {
                let ok = self.cfg.selftest_ok && !self.has(Fault::SelftestFails);
                // The self test resets the controller: ports disabled is
                // what some chips do; QEMU leaves CTR alone. Set SYSFLAG.
                self.ctr |= 0x04;
                self.push_out(if ok { I8042_RET_CTL_TEST } else { 0xfc }, false, 0);
            }
            0xab => self.push_out(0x00, false, 0),
            0xa9 => {
                let v = if self.cfg.has_aux { 0x00 } else { 0xff };
                self.push_out(v, false, 0);
            }
            0xa7 => {
                if self.cfg.has_aux && (sel.is_none() || !self.mux_mode) {
                    self.ctr |= 0x20;
                }
            }
            0xa8 => {
                if self.cfg.has_aux && (sel.is_none() || !self.mux_mode) {
                    self.ctr &= !0x20;
                }
            }
            0xad => self.ctr |= 0x10,
            0xae => self.ctr &= !0x10,
            0xd0 => self.push_out(0x03, false, 0),
            0x90..=0x93 if self.cfg.has_mux => {
                self.mux_sel = Some(cmd & 3);
                self.expect_data = Some(cmd);
            }
            // 0xfe (pulse reset line) and anything else: ignored.
            _ => {}
        }
    }

    /// A data byte the controller consumed at `now` (its `ready_at`, not the
    /// later tick that noticed it, so device latencies run from the write).
    fn data(&mut self, v: u8, now: Instant) {
        self.stats.data_writes += 1;
        let lat = self.cfg.device_latency;
        match self.expect_data.take() {
            Some(0x60) => self.ctr = v,
            Some(0xd1) => {}
            Some(0xd2) => self.push_out(v, false, 0),
            Some(0xd3) => {
                if self.has(Fault::AuxLoopOnKbd) || !self.cfg.has_aux {
                    self.push_out(v, false, 0);
                } else {
                    let data = if self.has(Fault::AuxLoopInverted) {
                        !v
                    } else {
                        v
                    };
                    // The MUX handshake rides on AUX_LOOP.
                    if self.cfg.has_mux {
                        let step = self.mux_step;
                        self.mux_step = match (step, v) {
                            (0, 0xf0) => 1,
                            (1, 0x56) => 2,
                            (1, 0xf6) => 3,
                            _ => 0,
                        };
                        if step == 2 && v == 0xa4 {
                            self.mux_mode = true;
                            self.mux_step = 0;
                            self.push_out(self.cfg.mux_version, true, 0);
                            return;
                        }
                        if step == 3 && v == 0xa5 {
                            self.mux_mode = false;
                            self.mux_step = 0;
                            self.push_out(self.cfg.mux_version, true, 0);
                            return;
                        }
                    }
                    self.push_out(data, true, 0);
                }
            }
            Some(0xd4) => {
                self.stats.aux_bytes += 1;
                if let Some(m) = &mut self.mouse {
                    m.write(now, lat, v);
                } else {
                    // No device: the controller reports a timeout; Linux
                    // sees 0xfe with SERIO_TIMEOUT. Model: nothing comes back.
                    self.stats.dropped += 1;
                }
            }
            Some(0x90..=0x93) => {
                let port = self.mux_sel.take().unwrap_or(0);
                self.stats.aux_bytes += 1;
                if port == 0
                    && let Some(m) = &mut self.mouse
                {
                    m.write(now, lat, v);
                } else {
                    self.stats.dropped += 1;
                }
            }
            _ => {
                // Plain data goes to the keyboard.
                self.stats.kbd_bytes += 1;
                let translate = self.translate();
                if let Some(k) = &mut self.kbd {
                    k.write(now, lat, translate, v);
                } else {
                    self.stats.dropped += 1;
                }
            }
        }
    }

    fn write(&mut self, command: bool, value: u8) {
        self.cmddat = command;
        self.pending = Some(Pending {
            value,
            command,
            ready_at: self.now + self.cfg.ibf_latency,
        });
        if self.cfg.ibf_latency.is_zero() {
            self.consume();
        }
    }

    /// Earliest time something queued becomes due.
    fn next_due(&self) -> Option<Instant> {
        let mut t: Option<Instant> = self.pending.map(|p| p.ready_at);
        let mut note = |at: Instant| t = Some(t.map_or(at, |x| x.min(at)));
        if let Some(k) = &self.kbd
            && let Some(&(_, at)) = k.out.front()
        {
            note(at);
        }
        if let Some(m) = &self.mouse
            && let Some(&(_, at)) = m.out.front()
        {
            note(at);
        }
        t
    }
}

impl Device for I8042Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        self.now = self.now.max(cx.now());
        if !self.presence.is_present() {
            return width.mask();
        }
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        self.consume();
        self.pump();
        if offset == self.cfg.cmd_off {
            u64::from(self.status())
        } else if offset == self.cfg.data_off {
            self.stats.data_reads += 1;
            let b = if self.has(Fault::ObfStuck) {
                self.obuf.front().copied()
            } else {
                self.obuf.pop_front()
            };
            let v = b.map_or(0, |b| b.data);
            self.pump();
            u64::from(v)
        } else {
            self.stats.bad_offset += 1;
            0xff
        }
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        self.now = self.now.max(cx.now());
        if !self.presence.is_present() {
            return;
        }
        if width != Width::W8 {
            self.stats.bad_width += 1;
        }
        self.consume();
        if offset == self.cfg.cmd_off {
            self.write(true, value as u8);
        } else if offset == self.cfg.data_off {
            self.write(false, value as u8);
        } else {
            self.stats.bad_offset += 1;
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now;
        self.consume();
        self.pump();
        self.next_due().filter(|t| *t > now)
    }

    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }

    /// IRQ1 for keyboard data with `KBDINT`, IRQ12 for AUX data with `AUXINT`.
    fn asserted_vectors(&self) -> Vec<u16> {
        let mut v = Vec::new();
        if let Some(front) = self.obuf.front() {
            if front.aux && self.ctr & 0x02 != 0 {
                v.push(12);
            }
            if !front.aux && self.ctr & 0x01 != 0 {
                v.push(1);
            }
        }
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    fn bus() -> Ctx {
        Ctx::new(BusAddr(0))
    }

    fn step(m: &mut I8042Model, b: &mut Ctx, us: u64) {
        let t = m.now + Duration::from_micros(us);
        m.tick(b.at(t));
    }

    #[test]
    fn selftest_and_ctr() {
        let mut b = bus();
        let mut m = I8042Model::new(ModelConfig::default());
        m.mmio_write(&mut b, 4, Width::W8, 0xaa);
        assert_eq!(
            m.mmio_read(&mut b, 4, Width::W8) & 0x02,
            0x02,
            "IBF while pending"
        );
        step(&mut m, &mut b, 20);
        let s = m.mmio_read(&mut b, 4, Width::W8);
        assert_eq!(s & 0x03, 0x01, "OBF, IBF clear: {s:#x}");
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0x55);
        m.mmio_write(&mut b, 4, Width::W8, 0x20);
        step(&mut m, &mut b, 20);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0x45);
        m.mmio_write(&mut b, 4, Width::W8, 0x60);
        step(&mut m, &mut b, 20);
        m.mmio_write(&mut b, 0, Width::W8, 0x74);
        step(&mut m, &mut b, 20);
        assert_eq!(m.ctr().0, 0x74);
        assert_eq!(m.stats.commands, 3);
    }

    #[test]
    fn keyboard_id_and_translation() {
        let mut b = bus();
        let mut m = I8042Model::new(ModelConfig::default());
        m.mmio_write(&mut b, 0, Width::W8, 0xf2);
        step(&mut m, &mut b, 100);
        let mut got = Vec::new();
        for _ in 0..3 {
            step(&mut m, &mut b, 10);
            assert_eq!(m.mmio_read(&mut b, 4, Width::W8) & 0x21, 0x01);
            got.push(m.mmio_read(&mut b, 0, Width::W8) as u8);
        }
        assert_eq!(got, [0xfa, 0xab, 0x41]);
        assert_eq!(m.asserted_vectors(), Vec::<u16>::new());
        // 'A' make/break: set-2 0x1c -> set-1 0x1e / 0x9e.
        m.tap(0x1c, false);
        step(&mut m, &mut b, 1);
        assert_eq!(m.asserted_vectors(), vec![1]);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0x1e);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0x9e);
        assert_eq!(m.mmio_read(&mut b, 4, Width::W8) & 1, 0);
    }

    #[test]
    fn mouse_detection_sequence() {
        let mut b = bus();
        let mut m = I8042Model::new(ModelConfig::default());
        let send = |m: &mut I8042Model, b: &mut Ctx, byte: u8| -> Vec<u8> {
            m.mmio_write(b, 4, Width::W8, 0xd4);
            step(m, b, 20);
            m.mmio_write(b, 0, Width::W8, u64::from(byte));
            step(m, b, 100);
            let mut out = Vec::new();
            while m.mmio_read(b, 4, Width::W8) & 1 != 0 {
                assert_eq!(m.mmio_read(b, 4, Width::W8) & 0x20, 0x20, "aux data");
                out.push(m.mmio_read(b, 0, Width::W8) as u8);
                step(m, b, 10);
            }
            out
        };
        // Reset: the ACK now, the BAT announcement after `reset_delay`.
        assert_eq!(send(&mut m, &mut b, 0xff), vec![0xfa]);
        step(&mut m, &mut b, 600);
        let mut bat = Vec::new();
        while m.mmio_read(&mut b, 4, Width::W8) & 1 != 0 {
            bat.push(m.mmio_read(&mut b, 0, Width::W8) as u8);
            step(&mut m, &mut b, 10);
        }
        assert_eq!(bat, vec![0xaa, 0x00]);
        assert_eq!(send(&mut m, &mut b, 0xf2), vec![0xfa, 0x00]);
        for r in [200u8, 100, 80] {
            assert_eq!(send(&mut m, &mut b, 0xf3), vec![0xfa]);
            assert_eq!(send(&mut m, &mut b, r), vec![0xfa]);
        }
        assert_eq!(send(&mut m, &mut b, 0xf2), vec![0xfa, 0x03]);
        for r in [200u8, 200, 80] {
            send(&mut m, &mut b, 0xf3);
            send(&mut m, &mut b, r);
        }
        assert_eq!(send(&mut m, &mut b, 0xf2), vec![0xfa, 0x04]);
        assert_eq!(send(&mut m, &mut b, 0xf4), vec![0xfa]);
        m.mouse_move(MouseEvent {
            dx: 3,
            dy: -2,
            dz: 1,
            dh: 0,
            buttons: 1,
        });
        step(&mut m, &mut b, 1);
        assert_eq!(
            m.asserted_vectors(),
            Vec::<u16>::new(),
            "AUXINT off in 0x45"
        );
        assert_eq!(m.output_pending(), 1);
    }

    #[test]
    fn faults_and_vanish() {
        let mut b = bus();
        let mut m = I8042Model::new(ModelConfig::default());
        m.inject(Fault::SelftestFails);
        m.mmio_write(&mut b, 4, Width::W8, 0xaa);
        step(&mut m, &mut b, 20);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0xfc);
        m.inject(Fault::AuxLoopInverted);
        m.mmio_write(&mut b, 4, Width::W8, 0xd3);
        step(&mut m, &mut b, 20);
        m.mmio_write(&mut b, 0, Width::W8, 0x5a);
        step(&mut m, &mut b, 20);
        assert_eq!(m.mmio_read(&mut b, 4, Width::W8) & 0x21, 0x21);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W8), 0xa5);
        m.vanish();
        assert_eq!(m.mmio_read(&mut b, 4, Width::W8), 0xff);
        assert_eq!(m.mmio_read(&mut b, 0, Width::W16), 0xffff);
    }

    #[test]
    fn mux_handshake() {
        let mut b = bus();
        let mut m = I8042Model::new(ModelConfig {
            has_mux: true,
            ..ModelConfig::default()
        });
        let loopback = |m: &mut I8042Model, b: &mut Ctx, v: u8| -> u8 {
            m.mmio_write(b, 4, Width::W8, 0xd3);
            step(m, b, 20);
            m.mmio_write(b, 0, Width::W8, u64::from(v));
            step(m, b, 20);
            m.mmio_read(b, 0, Width::W8) as u8
        };
        assert_eq!(loopback(&mut m, &mut b, 0xf0), 0xf0);
        assert_eq!(loopback(&mut m, &mut b, 0x56), 0x56);
        assert_eq!(loopback(&mut m, &mut b, 0xa4), 0x51);
        assert!(m.mux_mode());
        // A plain controller echoes the third byte.
        let mut p = I8042Model::new(ModelConfig::default());
        assert_eq!(loopback(&mut p, &mut b, 0xf0), 0xf0);
        assert_eq!(loopback(&mut p, &mut b, 0x56), 0x56);
        assert_eq!(loopback(&mut p, &mut b, 0xa4), 0xa4);
        assert!(!p.mux_mode());
    }
}
