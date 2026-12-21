//! Clock-backed cooling model. A request can fail before acknowledgement
//! or remain visible across a lost acknowledgement.
#![forbid(unsafe_code)]
use clock::{Ceiling, Provider};
use core::time::Duration;
use hw::{Diag, Kind, Sleep};
use sim::Presence;

/// Simulated clock transition.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Default)]
pub struct ModelConfig {
    /// Acknowledgement latency.
    pub delay: Duration,
}

/// Fault at the indexed request, including unsuccessful attempts.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Injection {
    /// Failure before the change.
    Reject(usize),
    /// Change delivered but no reply.
    Lost(usize),
}
/// Three independent simulated clocks numbered 0 to 2.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    provider: clock_model::Model<u8, Ceiling>,
    lose: Option<usize>,
    caps: [Ceiling; 3],
}
impl Model {
    /// Begin with all clocks unrestricted.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0),
            cfg,
            provider: clock_model::Model {
                delay: cfg.delay,
                ..Default::default()
            },
            lose: None,
            caps: [Ceiling::Unbounded; 3],
        }
    }
    /// Immutable setup.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Limits currently installed.
    #[must_use]
    pub const fn caps(&self) -> [Ceiling; 3] {
        self.caps
    }
    /// Requests in order, including failed requests.
    #[must_use]
    pub fn attempts(&self) -> &[(u8, Ceiling)] {
        &self.provider.attempts
    }
    /// Fail a single operation.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Reject(i) => self.provider.fail = Some((i, Kind::Device)),
            Injection::Lost(i) => self.lose = Some(i),
        }
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Provider<(), Ceiling> for Model {
    type Id = u8;
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut (),
        h: &H,
        id: u8,
        d: Ceiling,
    ) -> Result<(), Kind> {
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        let target = self.caps.get_mut(usize::from(id)).ok_or(Kind::Invalid)?;
        let i = self.provider.attempts.len();
        self.provider.request(b, h, id, d).await?;
        *target = d;
        if self.lose == Some(i) {
            return Err(Kind::Timeout);
        }
        Ok(())
    }
}

/// Synthetic two-row bus and cache limits for model tests.
pub const LINKS: [gs_cooling::Constraint; 2] = [
    gs_cooling::Constraint {
        cpu: 1_000_000,
        dsu: 900_000,
        bci: 750_000,
    },
    gs_cooling::Constraint {
        cpu: 500_000,
        dsu: 650_000,
        bci: 400_000,
    },
];
/// Three clock points for a four-core policy.
pub const POINTS: [clock::OperatingPoint; 3] = [
    clock::OperatingPoint {
        khz: 1_500_000,
        uv: 950_000,
    },
    clock::OperatingPoint {
        khz: 1_000_000,
        uv: 800_000,
    },
    clock::OperatingPoint {
        khz: 500_000,
        uv: 700_000,
    },
];
/// Complete CPU, shared cache and bus bindings.
#[must_use]
pub fn config() -> gs_cooling::Config<'static, u8> {
    gs_cooling::Config {
        cpu: 0,
        levels: gs_cooling::Levels::new(&POINTS).unwrap(),
        link: Some(gs_cooling::Link {
            dsu: 1,
            bci: 2,
            rows: &LINKS,
        }),
    }
}
