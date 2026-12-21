//! Protected CPU stall monitors behind Qualcomm SCM fast calls.
#![forbid(unsafe_code)]
use hw::{Hal, Kind};
use qcom_core_hang::{Registers, Settings, regs::Control};
use scm::{Mode, Reply, Request, Scm, service};

/// Register bank for one core.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank {
    /// Independently addressed pair.
    pub regs: Registers,
    /// Raw control including fields with other owners.
    pub control: u32,
    /// Raw threshold.
    pub threshold: u32,
}
impl Bank {
    /// Current monitor image.
    #[must_use]
    pub const fn settings(&self) -> Settings {
        Settings::decode(Control(self.control), self.threshold)
    }
}
/// Firmware handoff.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// CPU banks in any order.
    pub banks: Vec<Bank>,
}
/// Fault on the selected call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// No firmware request accepted.
    Reject(Kind),
    /// Complete the operation but lose its reply.
    Lost,
    /// Report success without updating a register.
    Ignore,
}

/// Validates request shape, unowned fields and arm ordering.
pub struct Model {
    cfg: ModelConfig,
    /// Live register words.
    pub banks: Vec<Bank>,
    /// Every attempted access.
    pub calls: Vec<Request>,
    /// False after an illegal access.
    pub valid: bool,
    fault: Option<(usize, Injection)>,
    gone: bool,
}
impl Model {
    /// Instantiate independent CPU words.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            banks: cfg.banks.clone(),
            cfg,
            calls: Vec::new(),
            valid: true,
            fault: None,
            gone: false,
        }
    }
    /// Initial firmware state.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Fail after the given number of further requests.
    pub fn inject(&mut self, skip: usize, f: Injection) {
        self.fault = Some((self.calls.len().saturating_add(skip), f));
    }
    /// Permanently revoke access.
    pub const fn vanish(&mut self) {
        self.gone = true;
    }
    fn access(&mut self, r: &Request, ignore: bool) -> Option<Reply> {
        let write = match r.command {
            service::IO_WRITE if r.arginfo() == 2 => true,
            service::IO_READ if r.arginfo() == 1 => false,
            _ => return None,
        };
        if r.mode != Mode::Fast {
            return None;
        }
        let base = r.words()[0];
        let val = u32::try_from(r.words()[1]).ok()?;
        let b = self
            .banks
            .iter_mut()
            .find(|b| b.regs.config == base || b.regs.threshold == base)?;
        let ctrl = base == b.regs.config;
        if !write {
            let value = if ctrl { b.control } else { b.threshold };
            return Some(Reply([u64::from(value), 0, 0]));
        }
        if ctrl {
            if (b.control ^ val) & !0xf2 != 0
                || b.control & 2 != 0 && val & 2 != 0 && (b.control ^ val) & 0xf0 != 0
            {
                return None;
            }
            if !ignore {
                b.control = val;
            }
        } else {
            if b.control & 2 != 0 {
                return None;
            }
            if !ignore {
                b.threshold = val;
            }
        }
        Some(Reply::default())
    }
    /// Serve a request decoded by an SCM transport or its model.
    pub fn respond(&mut self, r: &Request) -> Result<Reply, Kind> {
        let pos = self.calls.len();
        self.calls.push(*r);
        if self.gone {
            return Err(Kind::Gone);
        }
        let fault = if self.fault.is_some_and(|(p, _)| p == pos) {
            self.fault.take().map(|(_, f)| f)
        } else {
            None
        };
        if let Some(Injection::Reject(k)) = fault {
            return Err(k);
        }
        let Some(reply) = self.access(r, fault == Some(Injection::Ignore)) else {
            self.valid = false;
            return Err(Kind::Invalid);
        };
        if fault == Some(Injection::Lost) {
            return Err(Kind::Timeout);
        }
        Ok(reply)
    }
}
impl Scm for Model {
    type Error = Kind;
    fn call<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        r: &Request,
    ) -> impl core::future::Future<Output = Result<Reply, Kind>> {
        core::future::ready(self.respond(r))
    }
}
