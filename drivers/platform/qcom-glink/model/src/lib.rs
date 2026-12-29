//! GLINK host fixture. TCSR is at offset zero, IPCC at its native
//! offsets, and a separate word-only RPM aperture at [RPM_BASE].
#![forbid(unsafe_code)]
pub mod fixture;
mod peer;
pub mod shared;
use hw::BusAddr;
use peer::Ring;
pub use peer::{Message, ModelConfig, Peer};
use qcom_ipcc::{Route, regs::SEND_ID};
use qcom_smem::Item;
pub use qcom_smem_model::firmware;
pub use shared::Shared;
use sim::{Ctx, DMA_BASE, Device, Presence, Width};
/// Fixture offset of the RPM aperture.
pub const RPM_BASE: usize = 4096;
/// Fixture offset of the location registers of a secure processor.
pub const SPSS_BASE: usize = 0x8_0000;
/// Injected transport behavior.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Stall the peer's receive FIFO.
    Pause,
    /// Consume packets without replies.
    Silent,
    /// Reject intent requests.
    Deny,
}
/// Both transports use the same peer and IPCC interrupt model.
pub struct Model {
    /// Remote emulator.
    pub peer: Peer,
    /// Interprocessor interrupt controller.
    pub ipcc: qcom_ipcc_model::Model,
    /// Shared heap hardware lock.
    pub lock: qcom_smem_model::Model,
    /// RPM message RAM image.
    pub rpm: Vec<u8>,
    presence: Presence,
    rings: Option<(Ring, Ring)>,
    shared: Option<BusAddr>,
    route: Option<Route>,
    location: u64,
}
impl Model {
    /// Construct without a bound mapping.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            peer: Peer::new(cfg),
            ipcc: qcom_ipcc_model::Model::default(),
            lock: qcom_smem_model::Model::default(),
            rpm: vec![],
            presence: Presence::new(0x10_0000),
            rings: None,
            shared: None,
            route: None,
            location: 0,
        }
    }
    /// Reset behavior.
    pub const fn config(&self) -> ModelConfig {
        self.peer.config()
    }
    /// Inject a transport fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Pause => self.peer.paused = true,
            Fault::Silent => self.peer.silent = true,
            Fault::Deny => self.peer.deny = true,
        }
    }
    /// Use existing SMEM allocations.
    pub fn bind_smem(&mut self, base: BusAddr, desc: Item, tx: Item, rx: Item) {
        self.rings = Some((
            Ring {
                tail: desc.offset(),
                data: tx.offset(),
                len: tx.len(),
            },
            Ring {
                tail: desc.offset() + 8,
                data: rx.offset(),
                len: rx.len(),
            },
        ));
        self.shared = Some(base);
    }
    /// A secure processor finds both rings through its registers, and their
    /// sizes in front of them.
    fn bind_spss(&mut self, cx: &mut Ctx, size: usize) {
        let start = (self.location - DMA_BASE.0) as usize;
        let ram = cx.bus().region(DMA_BASE);
        let word = |i| u32::from_le_bytes(ram[start + i..start + i + 4].try_into().unwrap());
        assert_eq!([0, 4, 12, 16].map(word), [0; 4]);
        let (tx, rx) = (word(8) as usize, word(20) as usize);
        assert_eq!(size, 24 + tx + rx);
        self.rings = Some((
            Ring {
                tail: start,
                data: start + 24,
                len: tx,
            },
            Ring {
                tail: start + 12,
                data: start + 24 + tx,
                len: rx,
            },
        ));
        self.shared = Some(DMA_BASE);
    }
    /// Create an RPM directory in the last 256 bytes of the window.
    pub fn bind_rpm(&mut self, capacity: usize) -> usize {
        let t = capacity + 8;
        let toc = 2 * t;
        let mut ram = vec![0; toc + 256];
        for (i, word) in [
            0x6772_7430u32,
            2,
            0x6170_3272,
            0,
            capacity as u32,
            0x7232_6170,
            t as u32,
            capacity as u32,
        ]
        .into_iter()
        .enumerate()
        {
            ram[toc + i * 4..toc + i * 4 + 4].copy_from_slice(&word.to_le_bytes());
        }
        self.rings = Some((
            Ring {
                tail: 0,
                data: 8,
                len: capacity,
            },
            Ring {
                tail: t,
                data: t + 8,
                len: capacity,
            },
        ));
        self.shared = None;
        self.rpm = ram;
        self.rpm.len()
    }
    /// Remove all register windows simultaneously.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.ipcc.vanish();
        self.lock.vanish();
    }
    /// Run the remote until the input is exhausted or its output FIFO fills.
    pub fn service(&mut self, cx: &mut Ctx) {
        let Some((tx, rx)) = self.rings else { return };
        let pending = self.peer.service(cx, self.shared, &mut self.rpm, tx, rx);
        if pending && let Some(route) = self.route {
            self.ipcc.raise(route);
        }
    }
    /// Send a message from the remote side.
    pub fn post(&mut self, cx: &mut Ctx, packet: &Message) {
        self.peer.queue(packet);
        self.service(cx);
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(o, w) {
            return v;
        }
        if o == 0 {
            return self.lock.mmio_read(cx, o, w);
        }
        if o < RPM_BASE {
            return self.ipcc.mmio_read(cx, o, w);
        }
        assert_eq!(w, Width::W32);
        let i = o - RPM_BASE;
        u64::from(u32::from_le_bytes(self.rpm[i..i + 4].try_into().unwrap()))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if !self.presence.accepts(o, w) {
            return;
        }
        if o == 0 {
            self.lock.mmio_write(cx, o, w, v);
            return;
        }
        if o < RPM_BASE {
            self.ipcc.mmio_write(cx, o, w, v);
            if o == SEND_ID.offset {
                self.route = Route::decode(v as u32);
                self.service(cx);
            }
            return;
        }
        match (o, w) {
            (SPSS_BASE, Width::W64) => return self.location = v,
            (o, Width::W32) if o == SPSS_BASE + 8 => return self.bind_spss(cx, v as usize),
            _ => (),
        }
        assert_eq!(w, Width::W32);
        let i = o - RPM_BASE;
        self.rpm[i..i + 4].copy_from_slice(&(v as u32).to_le_bytes());
    }
    fn irq_asserted(&self) -> bool {
        self.ipcc.irq_asserted()
    }
}
