//! SPI paired with an executable PL330 on the same simulated DMA bus.
//! The controller is at [SPI]. PL330 windows start at offset zero.
pub mod fixture;
use super::{Fault, UsiModel};
use dma::Peripheral;
use exynos_usi::{
    Protocol,
    regs::{
        S3C64XX_SPI_CH_CFG, S3C64XX_SPI_MODE_CFG, S3C64XX_SPI_PACKET_CNT, S3C64XX_SPI_RX_DATA,
        S3C64XX_SPI_STATUS, S3C64XX_SPI_TX_DATA,
    },
};
use hw::{BusAddr, Instant, time::us};
use pl330_model::Pl330Model;
use sim::{Ctx, Device, Width};
/// Synthetic register window after the PL330 and its address extensions.
pub const SPI: usize = 0x2000;
/// DMA request routing in the simulation.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Bus address of the USI register file.
    pub base: BusAddr,
    /// Transmit request line.
    pub tx: u8,
    /// Receive request line.
    pub rx: u8,
}
/// An observed channel enable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// TX request enabled.
    pub tx: bool,
    /// RX request enabled.
    pub rx: bool,
    /// Bytes per beat.
    pub width: u8,
    /// Beats per request.
    pub burst: u8,
    /// Programmed receive packet words, zero on TX-only traffic.
    pub words: u16,
}
struct Flow {
    packet: Packet,
    transferred: usize,
    draining: Option<Instant>,
    stuck: bool,
}
/// Combined simulation. Ordinary PIO still goes through the USI model.
pub struct Model {
    /// SPI targets and the IP's register file.
    pub port: UsiModel,
    /// Interpreter, FIFOs and DMA address extension.
    pub dma: Pl330Model,
    /// Fully decoded DMA enables.
    pub packets: Vec<Packet>,
    cfg: ModelConfig,
    current: Option<Flow>,
}
impl Model {
    /// Connect two distinct request lines on the same DMA engine.
    #[must_use]
    pub fn new(port: UsiModel, dma: Pl330Model, cfg: ModelConfig) -> Self {
        assert!(cfg.tx < 32 && cfg.rx < 32 && cfg.tx != cfg.rx);
        assert!(matches!(port.cfg.protocol, Protocol::Spi { .. }));
        Self {
            port,
            dma,
            cfg,
            packets: Vec::new(),
            current: None,
        }
    }
    /// Request line wiring.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject the next SPI response. Use the DMA model for engine faults.
    pub fn inject(&mut self, fault: Fault) {
        self.port.inject(fault);
    }
    /// Remove both components.
    pub fn vanish(&mut self) {
        self.port.vanish();
        self.dma.vanish();
    }
    fn channels(&mut self) {
        self.current = None;
        self.dma.withdraw(self.cfg.tx);
        self.dma.withdraw(self.cfg.rx);
        let ch = self.port.reg(S3C64XX_SPI_CH_CFG) & 3;
        let mode = self.port.reg(S3C64XX_SPI_MODE_CFG);
        if ch == 0 || mode & 6 == 0 {
            return;
        }
        let pc = self.port.reg(S3C64XX_SPI_PACKET_CNT);
        let packet = Packet {
            tx: mode & 2 != 0,
            rx: mode & 4 != 0,
            width: self.port.spi_width() as u8,
            burst: if mode & 1 != 0 { 4 } else { 1 },
            words: pc as u16,
        };
        let valid = ch == ((mode >> 1) & 3)
            && ((mode >> 17) & 3) == ((mode >> 29) & 3)
            && self.port.valid_cs()
            && if packet.rx {
                pc >> 16 == 1
                    && packet.words != 0
                    && packet.words.is_multiple_of(u16::from(packet.burst))
            } else {
                pc == 0
            };
        if !valid {
            self.port.set(S3C64XX_SPI_STATUS, 8);
            return;
        }
        let fault = self.port.fault.take();
        self.port.set(S3C64XX_SPI_STATUS, 0);
        let endpoint = |off: usize| Peripheral {
            addr: self.cfg.base.offset(off as u64),
            width: packet.width,
            burst: packet.burst,
        };
        self.dma
            .connect(self.cfg.tx, endpoint(S3C64XX_SPI_TX_DATA.offset), &[]);
        self.dma
            .connect(self.cfg.rx, endpoint(S3C64XX_SPI_RX_DATA.offset), &[]);
        self.packets.push(packet);
        match fault {
            Some(Fault::Stall) => return,
            Some(Fault::Overrun) => {
                self.port.set(S3C64XX_SPI_STATUS, 32);
                return;
            }
            _ => {}
        }
        if packet.tx {
            let credits = if packet.rx {
                u32::from(packet.words) / u32::from(packet.burst)
            } else {
                u32::MAX
            };
            self.dma.request(self.cfg.tx, credits);
        }
        self.current = Some(Flow {
            packet,
            transferred: 0,
            draining: None,
            stuck: fault == Some(Fault::Trailing),
        });
    }
    fn clock(&mut self, now: Instant) -> Option<Instant> {
        let flow = self.current.as_mut()?;
        let packet = flow.packet;
        let width = usize::from(packet.width);
        let mut bytes = if packet.tx {
            self.dma.output(self.cfg.tx)[flow.transferred..].to_vec()
        } else {
            vec![0; usize::from(packet.words) * width - flow.transferred]
        };
        if !bytes.is_empty() {
            for word in bytes.chunks_exact_mut(width) {
                if !self.port.swap(false) {
                    word.reverse();
                }
                for b in &mut *word {
                    *b = self.port.spi.exchange(*b);
                }
                if !self.port.swap(true) {
                    word.reverse();
                }
            }
            let unit = width * usize::from(packet.burst);
            let next = flow.transferred + bytes.len();
            if packet.rx {
                self.dma.feed(self.cfg.rx, &bytes);
                let ready = next / unit - flow.transferred / unit;
                self.dma.request(self.cfg.rx, ready as u32);
            } else {
                self.port.set(S3C64XX_SPI_STATUS, 1 << 6);
                flow.draining = Some(now + us(1));
            }
            flow.transferred = next;
        }
        if flow.draining.is_some_and(|t| t <= now) {
            if !flow.stuck {
                self.port.set(S3C64XX_SPI_STATUS, 1 << 25);
            }
            flow.draining = None;
        }
        flow.draining
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        sim::catch_up(self, cx);
        if o >= SPI {
            self.port.mmio_read(cx, o - SPI, w)
        } else {
            self.dma.mmio_read(cx, o, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        sim::catch_up(self, cx);
        if o >= SPI {
            self.port.mmio_write(cx, o - SPI, w, v);
            if self.port.presence.is_present() && o - SPI == S3C64XX_SPI_CH_CFG.offset {
                self.channels();
                sim::catch_up(self, cx);
            }
        } else {
            self.dma.mmio_write(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let next = self.dma.tick(cx);
        if !self.port.presence.is_present() {
            return next;
        }
        match (next, self.clock(cx.now())) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
    fn irq_asserted(&self) -> bool {
        self.dma.irq_asserted() || self.port.irq_asserted()
    }
}
