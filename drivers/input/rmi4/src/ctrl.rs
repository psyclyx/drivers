//! The pad: `struct rmi_driver_data` as a value, with the sequences of
//! `rmi_driver.c` and its functions as `async fn`s over any
//! [`Smbus`] adapter.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Rmi4::start`] | `rmi_smb_reset`, `rmi_probe_interrupts`, `rmi_init_functions`, `rmi_enable_sensor` |
//! | [`Rmi4::attention`] | `rmi_process_interrupt_requests` and each function's `attention` |
//! | [`Rmi4::look`] | the same without asking which function has something |
//! | [`Rmi4::pass_open`], [`pass_close`](Rmi4::pass_close), [`pass_write`](Rmi4::pass_write) | `rmi_f03_pt_open`, `_close`, `_write` |
//! | [`Rmi4::suspend`], [`resume`](Rmi4::resume) | `rmi_f01_suspend`, `rmi_smb_resume` |

use core::time::Duration;

use hw::lifecycle;
use hw::time::ms;
use hw::{Diag, Sleep, log};
use i2c::{Addr, Client, Smbus};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::link::Link;
use crate::wire::f01::{self, Properties, Status};
use crate::wire::f03::{self, Byte};
use crate::wire::gpio::{self, Buttons, Keys};
use crate::wire::pdt::{self, Function, MAX_FUNCTIONS};
use crate::wire::{MAX_CONTACTS, Sensor, Touches, bytes_for, f11, f12, le16};

/// Where every such pad is (`synaptics_create_intertouch`).
pub const ADDR: Addr = Addr::new(0x2c);

/// Most bytes of an F12's data up to the end of its contacts.
const F12_DATA: usize = 32 + MAX_CONTACTS * f12::CONTACT;

/// Every fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// From a reset (which the caller does over PS/2) to the first transfer
    /// (`reset_delay_ms` of `synaptics_create_intertouch`).
    pub reset_delay: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        reset_delay: ms(30),
    };
}

/// What the PS/2 side knows about the pad (`struct rmi_device_platform_data`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The pad counts Y from its near edge; turn that round
    /// (`axis_align.flip_y`).
    pub flip_y: bool,
    /// The pad itself is the button (`gpio_data.buttonpad`).
    pub buttonpad: bool,
    /// The pointing stick's buttons are wired to the pad
    /// (`gpio_data.trackstick_buttons`). Without an F03 they are the pad's.
    pub stick_buttons: bool,
    /// The fixed delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// What `synaptics_create_intertouch` says about every pad.
    pub const SYNAPTICS: Self = Self {
        flip_y: true,
        buttonpad: false,
        stick_buttons: false,
        timeouts: Timeouts::LINUX,
    };
    /// Is the pad itself the button?
    #[must_use]
    pub const fn with_buttonpad(self, buttonpad: bool) -> Self {
        Self { buttonpad, ..self }
    }
    /// Are a pointing stick's buttons wired to it?
    #[must_use]
    pub const fn with_stick_buttons(self, stick_buttons: bool) -> Self {
        Self {
            stick_buttons,
            ..self
        }
    }
}

/// Where the pad stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// [`Rmi4::new`]: nothing on the bus yet.
    Attached,
    /// It speaks SMBus; its functions are being read.
    Starting,
    /// It reports.
    Running,
    /// Its sensor sleeps.
    Asleep,
}

hw::staged! {
    State {
        Attached => Attached,
        Starting => Reset,
        Running => Running,
        Asleep => Stopped,
    }
}

/// What the pad is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Its name and maker.
    pub properties: Properties,
    /// Its firmware, 0 if it does not say.
    pub firmware: u32,
    /// The 2D sensor.
    pub sensor: Option<Sensor>,
    /// The pad itself is the button: configured so, or there is only one.
    pub clickpad: bool,
    /// How many buttons the pad has.
    pub buttons: u8,
    /// How many of a pointing stick's buttons are wired to it.
    pub stick_buttons: u8,
    /// Only its bootloader runs: it has no usable firmware.
    pub bootloader: bool,
}

/// What came from the device behind the pad.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Passed {
    bytes: [Byte; f03::MAX_QUEUE],
    n: u8,
}

impl Passed {
    /// In the order in which they came.
    #[must_use]
    pub fn bytes(&self) -> &[Byte] {
        &self.bytes[..usize::from(self.n)]
    }
    fn push(&mut self, b: Byte) {
        if let Some(slot) = self.bytes.get_mut(usize::from(self.n)) {
            *slot = b;
            self.n += 1;
        }
    }
}

/// What the pad had to say.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Report {
    /// Everything on it now, if it said so.
    pub touches: Option<Touches>,
    /// All buttons that are down now, if it said so.
    pub buttons: Option<Buttons>,
    /// What the device behind it sent.
    pub passed: Passed,
    /// It had restarted and has been configured again.
    pub restarted: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Layout {
    F11 {
        /// Written back unchanged on every configuration.
        controls: [u8; f11::CONTROLS],
        relative: bool,
    },
    F12 {
        /// Where the contacts are in the data.
        at: u16,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Sensor2d {
    f: Function,
    is: Sensor,
    absolute: bool,
    layout: Layout,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Pins {
    f: Function,
    keys: Keys,
    /// Bytes of the data.
    data: u8,
    /// F30's controls, written back unchanged on every configuration.
    controls: [u8; gpio::F30_CONTROLS],
    n: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Port {
    f: Function,
    queue: u8,
    open: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Control {
    f: Function,
    ctrl0: u8,
    /// Interval and threshold.
    doze: Option<(u16, [u8; 2])>,
    holdoff: Option<(u16, u8)>,
    properties: Properties,
    firmware: u32,
}

/// What the scan found.
struct Found {
    functions: [Function; MAX_FUNCTIONS],
    n: usize,
    sources: u8,
    bootloader: bool,
}

/// One pad. Holds no reference to the bus; every operation is handed the
/// adapter by `&mut`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rmi4 {
    link: Link,
    cfg: Config,
    state: State,
    control: Option<Control>,
    sensor: Option<Sensor2d>,
    pins: Option<Pins>,
    port: Option<Port>,
    /// Bytes of the interrupt status and mask.
    irq_bytes: u8,
    /// The mask in the pad (`current_irq_mask`).
    enabled: u64,
    /// The part of it that is ours (`fn_irq_bits`).
    ours: u64,
    bootloader: bool,
}

impl Rmi4 {
    /// Attach to the pad at `client.addr`: validate, touch nothing.
    pub fn new(client: Client, cfg: Config) -> core::result::Result<Self, Invalid> {
        if !client.addr.is_valid() {
            return Err(Invalid::Address);
        }
        Ok(Self {
            link: Link::new(client),
            cfg,
            state: State::Attached,
            control: None,
            sensor: None,
            pins: None,
            port: None,
            irq_bytes: 0,
            enabled: 0,
            ours: 0,
            bootloader: false,
        })
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Where it stands.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Is there a port for a device behind it?
    #[must_use]
    pub const fn has_pass(&self) -> bool {
        self.port.is_some()
    }
    /// What it is, once started.
    #[must_use]
    pub fn info(&self) -> Option<Info> {
        let c = self.control.as_ref()?;
        let keys = self.pins.as_ref().map(|p| p.keys).unwrap_or_default();
        Some(Info {
            properties: c.properties,
            firmware: c.firmware,
            sensor: self.sensor.filter(|s| s.absolute).map(|s| s.is),
            clickpad: self.cfg.buttonpad || keys.pad() == 1,
            buttons: keys.pad() as u8,
            stick_buttons: keys.stick() as u8,
            bootloader: self.bootloader,
        })
    }

    /// From a pad that has just been reset and silenced over PS/2 to one
    /// that reports: speak SMBus, find its functions, read and configure
    /// each. Any earlier state of this value is forgotten.
    pub async fn start<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Info, B::Error> {
        lifecycle::enter(hal, &mut self.state, State::Starting);
        (self.control, self.sensor) = (None, None);
        (self.pins, self.port) = (None, None);
        (self.enabled, self.ours) = (0, 0);
        self.link.forget();
        // linux: rmi_smb_enable_smbus_mode()
        hal.sleep(self.cfg.timeouts.reset_delay).await;
        self.link.version(bus, hal).await?;
        // linux: rmi_driver_probe() reads these only to log them
        let r = self.link.read8(bus, hal, pdt::PROPERTIES).await;
        hw::ignore(hal, Wait::PdtProperties, r);
        let found = self.scan(bus, hal).await?;
        let all = &found.functions[..found.n];
        let Some(control) = all.iter().find(|f| f.number == 0x01) else {
            return Err(Error::Device(Fault::NoDeviceControl));
        };
        self.bootloader = found.bootloader;
        self.irq_bytes = bytes_for(found.sources) as u8;
        self.control = Some(self.read_control(bus, hal, control).await?);
        for f in all {
            match f.number {
                0x03 if self.port.is_none() => {
                    self.port = Some(self.read_port(bus, hal, f).await?);
                }
                0x11 if self.sensor.is_none() => {
                    self.sensor = Some(self.read_f11(bus, hal, f).await?);
                }
                0x12 if self.sensor.is_none() => {
                    self.sensor = Some(self.read_f12(bus, hal, f).await?);
                }
                _ => {}
            }
        }
        // The stick's buttons are the stick's only if it is there, so these
        // come last.
        for f in all {
            match f.number {
                0x30 if self.pins.is_none() => {
                    self.pins = Some(self.read_f30(bus, hal, f).await?);
                }
                0x3a if self.pins.is_none() => {
                    self.pins = Some(self.read_f3a(bus, hal, f).await?);
                }
                _ => {}
            }
        }
        self.configure(bus, hal).await?;
        let Some(info) = self.info() else {
            return Err(Invalid::NotStarted.into());
        };
        log!(
            hal,
            Info,
            "{} firmware {}, manufacturer {}",
            info.properties.name(),
            info.firmware,
            info.properties.manufacturer
        );
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(info)
    }

    /// Every function of every page. (linux: `rmi_scan_pdt` with
    /// `rmi_count_irqs` and `rmi_create_function`, in one go)
    async fn scan<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Found, B::Error> {
        let mut out = Found {
            functions: [Function::default(); MAX_FUNCTIONS],
            n: 0,
            sources: 0,
            bootloader: false,
        };
        let mut empty = 0;
        for page in 0..=pdt::MAX_PAGE {
            let before = out.n;
            for i in 0.. {
                let Some(at) = pdt::address(page, i) else {
                    break;
                };
                let mut b = [0; pdt::ENTRY];
                self.link.read(bus, hal, at, &mut b).await?;
                let Some(mut f) = Function::decode(page, b) else {
                    break;
                };
                f.first = out.sources;
                out.sources = out.sources.saturating_add(f.sources);
                if out.sources > 64 {
                    return Err(Unsupported::Interrupts(out.sources).into());
                }
                let Some(slot) = out.functions.get_mut(out.n) else {
                    return Err(Unsupported::Functions.into());
                };
                *slot = f;
                out.n += 1;
                log!(
                    hal,
                    Debug,
                    "F{:02X} version {} on page {page}, {} interrupts",
                    f.number,
                    f.version,
                    f.sources
                );
                // linux: rmi_check_bootloader_mode()
                let bit = match (f.number, f.version) {
                    (0x34, 2..) => 7,
                    (0x01, _) => 6,
                    _ => continue,
                };
                let status = self.link.read8(bus, hal, f.data).await?;
                out.bootloader |= status & (1 << bit) != 0;
            }
            // linux: rmi_initial_reset() fails if page 0 has no F01
            let first = &out.functions[..out.n];
            if page == 0 && !first.iter().any(|f| f.number == 0x01) {
                return Err(Error::Device(Fault::NoDeviceControl));
            }
            empty = if out.n == before { empty + 1 } else { 0 };
            if out.bootloader || empty >= pdt::EMPTY_PAGES {
                break;
            }
        }
        Ok(out)
    }

    /// (linux: `rmi_f01_probe`)
    async fn read_control<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Control, B::Error> {
        let mut mask = [0; 8];
        let n = usize::from(self.irq_bytes);
        // linux: rmi_probe_interrupts() / rmi_init_functions()
        let link = &mut self.link;
        link.read(bus, hal, f.control + 1, &mut mask[..n]).await?;
        self.enabled = u64::from_le_bytes(mask);

        let mut ctrl0 = link.read8(bus, hal, f.control).await?;
        if ctrl0 & f01::SLEEP_MODE != 0 {
            log!(hal, Warn, "it was left asleep");
            ctrl0 &= !f01::SLEEP_MODE;
        }
        ctrl0 |= f01::CONFIGURED;
        link.write(bus, hal, f.control, &[ctrl0]).await?;
        // Reading it clears it.
        link.read8(bus, hal, f.data + 1).await?;

        // linux: rmi_f01_read_properties()
        let mut b = [0; f01::BASIC_QUERIES];
        link.read(bus, hal, f.query, &mut b).await?;
        let properties = Properties::decode(&b);
        let mut at = f.query + f01::BASIC_QUERIES as u16 + u16::from(properties.sensor_id());
        let mut more = false;
        if properties.query42() {
            more = link.read8(bus, hal, at).await? & 1 != 0;
            at += 1;
        }
        let mut firmware = 0;
        if more {
            let len = link.read8(bus, hal, at).await?;
            let has = if len > 0 {
                link.read8(bus, hal, at + 1).await?
            } else {
                0
            };
            if has & 0b10 != 0 {
                let mut b = [0; 4];
                // The package's id is one register in front of it.
                let at = f.query + f01::PRODUCT_INFO + u16::from(has & 1);
                link.read(bus, hal, at, &mut b[..3]).await?;
                firmware = u32::from_le_bytes(b);
            }
        }

        let (doze, holdoff) = properties.doze_offsets(n);
        let doze = match doze {
            Some(at) => {
                let at = f.control + at;
                let interval = link.read8(bus, hal, at).await?;
                let threshold = link.read8(bus, hal, at + 1).await?;
                Some((at, [interval, threshold]))
            }
            None => None,
        };
        let holdoff = match holdoff {
            Some(at) => {
                let at = f.control + at;
                Some((at, link.read8(bus, hal, at).await?))
            }
            None => None,
        };
        let status = Status(link.read8(bus, hal, f.data).await?);
        if status.unconfigured() {
            return Err(Error::Device(Fault::Restarted(status.0)));
        }
        Ok(Control {
            f: *f,
            ctrl0,
            doze,
            holdoff,
            properties,
            firmware,
        })
    }

    /// (linux: `rmi_f03_initialize`)
    async fn read_port<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Port, B::Error> {
        let port = f03::Port::decode(self.link.read8(bus, hal, f.query).await?);
        let mut b = [0; f03::MAX_QUERY2];
        let n = usize::from(port.query2);
        let r = self.link.read(bus, hal, f.query + 1, &mut b[..n]);
        r.await?;
        Ok(Port {
            f: *f,
            queue: port.queue(b[0]),
            open: false,
        })
    }

    /// (linux: `rmi_f11_initialize`)
    async fn read_f11<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Sensor2d, B::Error> {
        let link = &mut self.link;
        let mut q = f11::Queries::new(link.read8(bus, hal, f.query).await?);
        while let Some((at, n)) = q.next() {
            let mut b = [0; 4];
            link.read(bus, hal, f.query + at, &mut b[..n]).await?;
            q.take(&b[..n]);
        }
        let mut controls = [0; f11::CONTROLS];
        link.read(bus, hal, f.control, &mut controls).await?;
        let c = &controls[f11::MAX_POSITION..];
        let [x_mm, y_mm] = q.found.size.unwrap_or_default().map(|n| n / 10);
        // linux: written once here, and again by every configuration
        link.write(bus, hal, f.control, &controls).await?;
        Ok(Sensor2d {
            f: *f,
            is: Sensor {
                max_x: le16(c[0], c[1]),
                max_y: le16(c[2], c[3]),
                x_mm,
                y_mm,
                contacts: q.found.contacts,
            },
            absolute: q.found.absolute,
            layout: Layout::F11 {
                controls,
                // linux: only if it cannot say where the fingers are
                relative: q.found.relative && !q.found.absolute,
            },
        })
    }

    /// One register descriptor of an F12, and of its registers the ones in
    /// `want`. (linux: `rmi_read_register_desc`)
    async fn describe<const N: usize, B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        address: u16,
        want: [u8; N],
    ) -> Result<[Option<f12::Item>; N], B::Error> {
        let n = usize::from(self.link.read8(bus, hal, address).await?);
        let mut b = [0; f12::MAX_PRESENCE];
        let Some(b) = b.get_mut(..n).filter(|b| !b.is_empty()) else {
            return Err(Error::Device(Fault::Descriptor));
        };
        self.link.read(bus, hal, address + 1, b).await?;
        let Some(presence) = f12::Presence::decode(b) else {
            return Err(Error::Device(Fault::Descriptor));
        };
        let mut out = [None; N];
        let mut s = f12::Structure::new(presence);
        let mut at = 0;
        while at < presence.size {
            let mut b = [0; 32];
            let n = (presence.size - at).min(32);
            let b = &mut b[..usize::from(n)];
            self.link.read(bus, hal, address + 2 + at, b).await?;
            at += n;
            for item in b.iter().filter_map(|b| s.push(*b)) {
                for (slot, _) in out.iter_mut().zip(want).filter(|w| w.1 == item.register) {
                    *slot = Some(item);
                }
            }
        }
        Ok(out)
    }

    /// (linux: `rmi_f12_probe`)
    async fn read_f12<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Sensor2d, B::Error> {
        if self.link.read8(bus, hal, f.query).await? & 1 == 0 {
            return Err(Unsupported::Descriptors.into());
        }
        // Each descriptor has three registers.
        let at = f.query + 1;
        let [resolution] = self.describe(bus, hal, at, [f12::RESOLUTION]).await?;
        let [tuning] = self.describe(bus, hal, at + 3, [f12::TUNING]).await?;
        let [contacts] = self.describe(bus, hal, at + 6, [f12::CONTACTS]).await?;
        let in_reach = |i: &f12::Item, base: u16| {
            let at = u16::try_from(i.offset).ok()?;
            base.checked_add(at)
        };
        // linux: rmi_f12_read_sensor_tuning()
        let Some((item, at)) = tuning
            .filter(|t| t.size as usize <= f12::MAX_TUNING)
            .and_then(|t| Some((t, in_reach(&t, f.control)?)))
        else {
            return Err(Unsupported::Descriptors.into());
        };
        let mut b = [0; f12::MAX_TUNING];
        let n = item.size as usize;
        self.link.read(bus, hal, at, &mut b[..n]).await?;
        let resolution = match resolution.and_then(|r| in_reach(&r, f.query)) {
            Some(at) => Some(self.link.read8(bus, hal, at).await?),
            None => None,
        };
        let mut is = f12::sensor(&item, &b, resolution);
        let mut first = 0;
        if let Some(c) = contacts {
            is.contacts = c.count.min(MAX_CONTACTS as u16) as u8;
            let end = c.offset as usize + usize::from(is.contacts) * f12::CONTACT;
            if end > F12_DATA {
                return Err(Unsupported::Descriptors.into());
            }
            first = c.offset as u16;
        }
        Ok(Sensor2d {
            f: *f,
            is,
            absolute: contacts.is_some(),
            layout: Layout::F12 { at: first },
        })
    }

    fn keys(&self, valid: u8) -> Keys {
        let stick = self.cfg.stick_buttons && self.port.is_some();
        Keys::new(valid, self.cfg.buttonpad, stick)
    }

    /// (linux: `rmi_f30_initialize`)
    async fn read_f30<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Pins, B::Error> {
        let mut b = [0; 2];
        self.link.read(bus, hal, f.query, &mut b).await?;
        let is = gpio::F30::decode(b);
        let mut controls = [0; gpio::F30_CONTROLS];
        let n = is.controls();
        self.link
            .read(bus, hal, f.control, &mut controls[..n])
            .await?;
        Ok(Pins {
            f: *f,
            keys: self.keys(is.valid(&controls)),
            data: bytes_for(is.pins) as u8,
            controls,
            n: n as u8,
        })
    }

    /// (linux: `rmi_f3a_initialize`)
    async fn read_f3a<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        f: &Function,
    ) -> Result<Pins, B::Error> {
        let pins = self.link.read8(bus, hal, f.query).await? & 0x7f;
        let n = bytes_for(pins);
        let (mut exist, mut output) = ([0; gpio::F3A_BYTES], [0; gpio::F3A_BYTES]);
        let link = &mut self.link;
        link.read(bus, hal, f.query + 1, &mut exist[..n]).await?;
        link.read(bus, hal, f.control + 1, &mut output[..n]).await?;
        Ok(Pins {
            f: *f,
            keys: self.keys(gpio::f3a_valid(pins, exist[0], output[0])),
            data: n as u8,
            controls: [0; gpio::F30_CONTROLS],
            n: 0,
        })
    }

    /// Put every function's settings into the pad and let it report.
    /// (linux: `rmi_driver_process_config_requests`)
    async fn configure<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        let (mut set, mut clear) = (0, 0);
        let link = &mut self.link;
        // linux: rmi_f01_config(). Its interrupt is enabled by the pad.
        link.write(bus, hal, c.f.control, &[c.ctrl0]).await?;
        if let Some((at, [interval, threshold])) = c.doze {
            link.write(bus, hal, at, &[interval]).await?;
            link.write(bus, hal, at + 1, &[threshold]).await?;
        }
        if let Some((at, holdoff)) = c.holdoff {
            link.write(bus, hal, at, &[holdoff]).await?;
        }
        if let Some(s) = &self.sensor {
            let first = s.f.first_mask();
            let (absolute, relative) = (first, (first << 1) & s.f.mask());
            let on = match s.layout {
                Layout::F11 { controls, relative } => {
                    // linux: rmi_f11_config() writes them to the queries,
                    // which has no effect there
                    link.write(bus, hal, s.f.control, &controls).await?;
                    relative
                }
                Layout::F12 { .. } => false,
            };
            *(if s.absolute { &mut set } else { &mut clear }) |= absolute;
            *(if on { &mut set } else { &mut clear }) |= relative;
        }
        if let Some(p) = &self.pins {
            let n = usize::from(p.n);
            link.write(bus, hal, p.f.control, &p.controls[..n]).await?;
            set |= p.f.mask();
        }
        if let Some(p) = self.port.as_ref().filter(|p| p.open) {
            set |= p.f.mask();
        }
        self.change(bus, hal, set, clear).await?;
        // The pad enables those of F01 itself. linux: nothing adds them to
        // `fn_irq_bits`, so a restart goes unseen there
        self.ours |= c.f.mask() & self.enabled;
        Ok(())
    }

    /// Change which interrupts the pad reports.
    /// (linux: `rmi_driver_set_irq_bits`, `rmi_driver_clear_irq_bits`)
    async fn change<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        set: u64,
        clear: u64,
    ) -> Result<(), B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        let new = self.enabled & !clear | set;
        let n = usize::from(self.irq_bytes);
        let bytes = new.to_le_bytes();
        let r = self.link.write(bus, hal, c.f.control + 1, &bytes[..n]);
        r.await?;
        self.enabled = new;
        self.ours = self.ours & !clear | set;
        Ok(())
    }

    /// After a Host Notify from the pad: what has happened. Reading the
    /// interrupt status clears it, so after an error use
    /// [`look`](Self::look).
    pub async fn attention<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Report, B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        let mut b = [0; 8];
        let n = usize::from(self.irq_bytes);
        self.link.read(bus, hal, c.f.data + 1, &mut b[..n]).await?;
        let status = u64::from_le_bytes(b);
        self.report(bus, hal, status & self.ours).await
    }

    /// The same, whatever the interrupt status says: the state of
    /// everything, for after an error. What the pad has in its
    /// mapping table is written again, in case that was the error.
    pub async fn look<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Report, B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        self.link.forget();
        let mut b = [0; 8];
        let n = usize::from(self.irq_bytes);
        self.link.read(bus, hal, c.f.data + 1, &mut b[..n]).await?;
        self.report(bus, hal, self.ours | c.f.mask()).await
    }

    async fn report<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        mut status: u64,
    ) -> Result<Report, B::Error> {
        let mut out = Report::default();
        // linux: rmi_f01_attention()
        if let Some(c) = self.control.filter(|c| status & c.f.mask() != 0) {
            let now = Status(self.link.read8(bus, hal, c.f.data).await?);
            if now.bootloader() {
                log!(hal, Warn, "only its bootloader runs");
            }
            if now.unconfigured() {
                log!(hal, Warn, "it has restarted");
                self.recover(bus, hal).await?;
                out.restarted = true;
                // What was down may not be down any more.
                status = self.ours;
            }
        }
        if let Some(s) = self
            .sensor
            .filter(|s| s.absolute && status & s.f.mask() != 0)
        {
            out.touches = Some(self.touches(bus, hal, &s).await?);
        }
        if let Some(p) = self.pins.filter(|p| status & p.f.mask() != 0) {
            let mut b = [0; gpio::F3A_BYTES];
            let n = usize::from(p.data);
            self.link.read(bus, hal, p.f.data, &mut b[..n]).await?;
            if n > 0 {
                out.buttons = Some(p.keys.down(b[0]));
            }
        }
        if let Some(p) = self.port.filter(|p| p.open && status & p.f.mask() != 0) {
            out.passed = self.passed(bus, hal, &p).await?;
        }
        Ok(out)
    }

    /// (linux: `rmi_f11_attention`, `rmi_f12_attention`)
    async fn touches<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        s: &Sensor2d,
    ) -> Result<Touches, B::Error> {
        let flip = self.cfg.flip_y.then_some(s.is.max_y);
        let n = s.is.contacts;
        let mut b = [0; F12_DATA];
        match s.layout {
            Layout::F11 { .. } => {
                let found = f11::Found {
                    contacts: n,
                    ..f11::Found::default()
                };
                let b = &mut b[..found.data_len()];
                self.link.read(bus, hal, s.f.data, b).await?;
                Ok(f11::touches(b, n, flip))
            }
            Layout::F12 { at } => {
                let at = usize::from(at);
                // `read_f12` has checked that it fits.
                let end = (at + usize::from(n) * f12::CONTACT).min(F12_DATA);
                let b = &mut b[..end];
                // linux: reads all data registers, also those after them
                self.link.read(bus, hal, s.f.data, b).await?;
                Ok(f12::touches(b.get(at..).unwrap_or_default(), flip))
            }
        }
    }

    /// (linux: `rmi_f03_attention`)
    async fn passed<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        p: &Port,
    ) -> Result<Passed, B::Error> {
        let mut b = [0; f03::MAX_QUEUE * f03::PLACE];
        let b = &mut b[..usize::from(p.queue) * f03::PLACE];
        let at = p.f.data + f03::QUEUE;
        self.link.read(bus, hal, at, b).await?;
        let mut out = Passed::default();
        for b in b.as_chunks::<{ f03::PLACE }>().0 {
            if let Some(b) = f03::place(b[0], b[1]) {
                out.push(b);
            }
        }
        Ok(out)
    }

    /// The pad has restarted by itself. Its mapping table went with the
    /// rest. (linux: `rmi_driver_reset_handler`, which leaves the table)
    async fn recover<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        self.link.forget();
        let mut b = [0; 8];
        let n = usize::from(self.irq_bytes);
        let r = self.link.read(bus, hal, c.f.control + 1, &mut b[..n]);
        r.await?;
        self.enabled = u64::from_le_bytes(b);
        self.configure(bus, hal).await
    }

    /// Let the device behind the pad speak. What it has said so far is
    /// dropped: some say `0xaa 0x00` again and again until somebody asks.
    /// (linux: `rmi_f03_pt_open`)
    pub async fn pass_open<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let Some(mut p) = self.port else {
            return Err(Unsupported::PassThrough.into());
        };
        let r = self.passed(bus, hal, &p).await;
        hw::ignore(hal, Wait::PassDrain, r);
        self.change(bus, hal, p.f.mask(), 0).await?;
        p.open = true;
        self.port = Some(p);
        Ok(())
    }

    /// Do not hear from it any more. (linux: `rmi_f03_pt_close`)
    pub async fn pass_close<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let Some(mut p) = self.port else {
            return Err(Unsupported::PassThrough.into());
        };
        p.open = false;
        self.port = Some(p);
        self.change(bus, hal, 0, p.f.mask()).await
    }

    /// Send it a byte. (linux: `rmi_f03_pt_write`)
    pub async fn pass_write<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        byte: u8,
    ) -> Result<(), B::Error> {
        let Some(p) = self.port else {
            return Err(Unsupported::PassThrough.into());
        };
        self.link.write(bus, hal, p.f.data, &[byte]).await
    }

    /// The sensor sleeps. (linux: `rmi_f01_suspend` without wake-up)
    pub async fn suspend<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        let asleep = c.ctrl0 & !(f01::NO_SLEEP | f01::SLEEP_MODE) | f01::SENSOR_SLEEP;
        self.link.write(bus, hal, c.f.control, &[asleep]).await?;
        lifecycle::enter(hal, &mut self.state, State::Asleep);
        Ok(())
    }

    /// The sensor works again. `reset`: the whole pad has been without
    /// power, and the caller has reset it over PS/2, so that it speaks SMBus
    /// only after a new beginning. (linux: `rmi_smb_runtime_resume`, and
    /// with `reset` `rmi_smb_resume`)
    pub async fn resume<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        reset: bool,
    ) -> Result<(), B::Error> {
        let Some(c) = self.control else {
            return Err(Invalid::NotStarted.into());
        };
        if reset {
            self.link.forget();
            hal.sleep(self.cfg.timeouts.reset_delay).await;
            self.link.version(bus, hal).await?;
            self.recover(bus, hal).await?;
        }
        self.link.write(bus, hal, c.f.control, &[c.ctrl0]).await?;
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }
}
