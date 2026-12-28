//! The memory of an SM8850, and the monitor with the dump mode register.
#![forbid(unsafe_code)]
use hw::{Hal, Kind};
use scm::{Mode, Reply, Request, Scm, service};
use sim::{Ctx, Device, Presence, Width};

/// Nodes of the SM8850, as offset and size.
pub mod node {
    /// Download target.
    pub const DOWNLOAD: (usize, usize) = (0x1c, 4);
    /// USB identity.
    pub const USB: (usize, usize) = (0xc8, 0xc8);
    /// Boot times.
    pub const BOOT: (usize, usize) = (0x6b0, 0x20);
    /// Kernel slide.
    pub const KASLR: (usize, usize) = (0x6d0, 0xc);
    /// Timeout switch.
    pub const PIL: (usize, usize) = (0x6dc, 4);
    /// Modem partitions.
    pub const MODEM: (usize, usize) = (0xc98, 0x10);
}
/// Address of the dump mode register of the SM8850.
pub const DUMP_MODE: u64 = 0x1fc_0000 + 0x1_9000;

/// Plain memory.
pub struct Model {
    presence: Presence,
    /// All words.
    pub words: [u32; 1024],
    /// A byte offset whose word cannot be changed.
    pub stuck: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            presence: Presence::new(4096),
            words: [0; 1024],
            stuck: None,
        }
    }
}
impl Model {
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Words of a node.
    pub fn node(&mut self, (at, bytes): (usize, usize)) -> &mut [u32] {
        &mut self.words[at / 4..(at + bytes) / 4]
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| u64::from(self.words[o / 4]))
    }
    fn mmio_write(&mut self, _: &mut Ctx, o: usize, w: Width, v: u64) {
        assert_eq!((w, o % 4), (Width::W32, 0), "words only");
        if self.presence.accepts(o, w) && self.stuck != Some(o) {
            self.words[o / 4] = v as u32;
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// The secure monitor.
#[derive(Default)]
pub struct Monitor {
    /// The dump mode register.
    pub mode: u32,
    /// Fail the next call. The flag says whether it takes effect anyway.
    pub fail: Option<(Kind, bool)>,
    /// Never answer the next call, but do it.
    pub hang: bool,
}
impl Scm for Monitor {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, _: &H, r: &Request) -> Result<Reply, Kind> {
        assert_eq!((r.mode, r.words()[0]), (Mode::Fast, DUMP_MODE));
        let failure = self.fail.take();
        if let Some((kind, false)) = failure {
            return Err(kind);
        }
        if r.command == service::IO_WRITE {
            self.mode = r.words()[1] as u32;
        } else {
            assert_eq!(r.command, service::IO_READ);
        }
        if core::mem::take(&mut self.hang) {
            core::future::pending::<()>().await;
        }
        failure.map_or(Ok(Reply([u64::from(self.mode), 0, 0])), |f| Err(f.0))
    }
}
