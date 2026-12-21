//! Two-function SLIMbus radio. The manager checks that port registers
//! have been programmed before accepting a connection. Clear registers
//! remove only the indicated interrupt bits.
#![forbid(unsafe_code)]
use btfm_slim::{Config, Dai, Interrupts, Port, Variant};
use hw::{Hal, Kind, wait};
use slimbus::{Access, Bus, Command, Elemental, Flow, Framer, Logical, Manager};
use slimbus_model::{Model as Link, ModelConfig as LinkConfig};

/// Simulated peripheral and bus addresses.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Host-visible routing.
    pub radio: Config,
    /// Assigned PGD address.
    pub pgd: Logical,
    /// Assigned IFD address.
    pub ifd: Logical,
    /// Hardware revision bytes.
    pub revision: [u8; 2],
    /// Manager timings.
    pub link: LinkConfig,
}
impl ModelConfig {
    /// Revision 2.1, stepping 4.
    #[must_use]
    pub fn new(radio: Config, pgd: Logical, ifd: Logical) -> Self {
        Self {
            radio,
            pgd,
            ifd,
            revision: [0x21, 4],
            link: LinkConfig::default(),
        }
    }
}
/// Faults specific to the peripheral.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Return no port address for a number of requests.
    Pgd(usize),
    /// Return no interface address for a number of requests.
    Ifd(usize),
    /// Return the same address for both functions.
    Alias,
    /// Forward a bus fault.
    Link(slimbus_model::Fault),
}
/// SLIMbus controller model carrying one Bluetooth/FM peripheral.
pub struct Model {
    config: ModelConfig,
    /// Message history and peripheral value elements.
    pub bus: Link,
    absent: [usize; 2],
    alias: bool,
}
impl Model {
    /// Attach both functions to the configured manager.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        let mut bus = Link::new(config.link);
        bus.attach(config.radio.addresses.pgd, config.pgd);
        let ifd = bus.attach(config.radio.addresses.ifd, config.ifd);
        ifd.values.insert(0x801, config.revision[0]);
        ifd.values.insert(0x802, config.revision[1]);
        Self {
            config,
            bus,
            absent: [0; 2],
            alias: false,
        }
    }
    /// Fixture parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.config
    }
    /// Schedule a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Pgd(n) => self.absent[0] = n,
            Fault::Ifd(n) => self.absent[1] = n,
            Fault::Alias => self.alias = true,
            Fault::Link(fault) => self.bus.inject(fault),
        }
    }
    /// Permanent transport removal.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Inspect one vendor register.
    #[must_use]
    pub fn register(&self, offset: u16) -> u8 {
        self.bus
            .device(self.config.ifd)
            .unwrap()
            .values
            .get(&offset)
            .copied()
            .unwrap_or(0)
    }
    /// Live port enable.
    #[must_use]
    pub fn enabled(&self, port: Port) -> bool {
        self.register(config_offset(port as u8)) & 1 != 0
    }
    /// Inject an interrupt snapshot, merging with existing events.
    pub fn raise(&mut self, events: Interrupts) {
        let [rx0, rx1] = events.rx.to_le_bytes();
        let [tx0, tx1] = events.tx.to_le_bytes();
        let map = &mut self.bus.device_mut(self.config.ifd).unwrap().values;
        for (reg, flags) in [
            (0x811, events.interface),
            (0x816, events.framer),
            (0x823, events.pgd),
            (0x834, rx0),
            (0x835, rx1),
            (0x836, tx0),
            (0x837, tx1),
        ] {
            *map.entry(reg).or_default() |= flags;
        }
    }
    fn clear(&mut self) {
        let map = &mut self.bus.device_mut(self.config.ifd).unwrap().values;
        for (clear, status) in [
            (0x812, 0x811),
            (0x817, 0x816),
            (0x824, 0x823),
            (0x838, 0x834),
            (0x839, 0x835),
            (0x83a, 0x836),
            (0x83b, 0x837),
        ] {
            if let Some(mask) = map.remove(&clear) {
                *map.entry(status).or_default() &= !mask;
            }
        }
    }
    fn check(&self, port: u8, flow: Flow, channel: u8) -> bool {
        let cfg = self.config.radio;
        let channels = cfg.channels;
        let (expected, multi, enabled) = match port {
            0 => (channels.tx[0], 1, 3),
            1 | 2 if cfg.variant != Variant::Cherokee3 => (channels.tx[usize::from(port)], 6, 17),
            4 if cfg.variant == Variant::Cherokee3 => (channels.tx[2], 16, 17),
            5 if cfg.variant == Variant::Cherokee3 => (channels.tx[1], 32, 17),
            16 | 17 => (channels.rx[usize::from(port - 16)], 0, 23),
            _ => return false,
        };
        if expected != channel || self.register(config_offset(port)) != enabled {
            return false;
        }
        if port >= 16 {
            return flow == Flow::Sink;
        }
        flow == Flow::Source
            && self.register(0x900 + u16::from(port) * 4) == multi
            && self.register(0x9f0 + u16::from(port)) == 3
    }
}
fn config_offset(port: u8) -> u16 {
    let n = u16::from(port);
    if n >= 16 { 0x840 + n - 16 } else { 0x850 + n }
}
impl Bus for Model {
    type Error = Kind;
    async fn resolve<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        address: Elemental,
    ) -> Result<Option<Logical>, Kind> {
        let result = self.bus.lookup(address)?;
        let ifd = address == self.config.radio.addresses.ifd;
        let count = &mut self.absent[usize::from(ifd)];
        let value = if *count != 0 {
            *count -= 1;
            None
        } else if ifd && self.alias {
            Some(self.config.pgd)
        } else {
            result
        };
        wait::delay(h, self.config.link.latency).await;
        Ok(value)
    }
    async fn transfer<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        access: Access<'_>,
    ) -> Result<(), Kind> {
        let result = self.bus.request(device, access);
        self.clear();
        wait::delay(h, self.config.link.latency).await;
        result
    }
}
impl Manager for Model {
    fn framer(&self) -> Framer {
        self.config.link.framer
    }
    async fn command<H: Hal + ?Sized>(&mut self, h: &H, command: Command<'_>) -> Result<(), Kind> {
        if let Command::Connect { port, channel } = command
            && (port.device != self.config.pgd || !self.check(port.number, port.flow, channel))
        {
            return Err(Kind::Device);
        }
        if let Command::Define {
            owner,
            channels,
            schedule,
            ..
        } = command
            && owner == self.config.pgd
            && channels == self.config.radio.channels.for_dai(Dai::SplitA2dpRx)
            && schedule.format().rate != 48_000
        {
            return Err(Kind::Device);
        }
        self.bus.command(h, command).await
    }
}
