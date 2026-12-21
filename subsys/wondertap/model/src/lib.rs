//! Deterministic Wondertap provider and virtual IBSS peer.
//!
//! The model commits one command before delivering its completion.
//! A lost response can be resumed without issuing a duplicate command.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Diag, Hal, Instant, Kind, wait};
use std::collections::VecDeque;
use wondertap::{Binding, Capabilities, Profile, Provider, Reply, Request, Tx};

/// Device behavior.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Interface allocated to the next open.
    pub interface: u8,
    /// Published capabilities.
    pub caps: Capabilities,
    /// Completion latency after applying a command.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            interface: 2,
            caps: Capabilities {
                version: 4,
                layout: 0,
                bits: 0x41,
                switch_us: 0,
            },
            latency: Duration::ZERO,
        }
    }
}
/// One failure at the next operation.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Fail before staging anything.
    Before(Kind),
    /// Lose the first reply after committing.
    After(Kind),
    /// Reject cleanly with a status and retry flag.
    Reject(i32, bool),
    /// Supply a malformed definitive reply.
    Protocol,
    /// Remove at completion.
    Gone,
}
#[derive(Debug, Clone, Copy)]
struct Pending {
    request: Request,
    applied: Option<(Reply, Instant)>,
    fault: Option<Fault>,
}
/// One simulated physical radio.
#[derive(Debug, Default)]
pub struct Model {
    cfg: ModelConfig,
    generation: u32,
    active: Option<(Binding, Profile)>,
    pending: Option<Pending>,
    gone: bool,
    requests: Vec<Request>,
    faults: VecDeque<Fault>,
}
impl Model {
    /// Idle physical interface.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            ..Self::default()
        }
    }
    /// Configuration snapshot.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Commands accepted for staging.
    #[must_use]
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// Committed state independent of notification delivery.
    #[must_use]
    pub const fn active(&self) -> Option<(Binding, Profile)> {
        self.active
    }
    /// Queue a failure.
    pub fn inject(&mut self, fault: Fault) {
        self.faults.push_back(fault);
    }
    /// Remove the provider.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Complete an external reset.
    pub fn reset(&mut self) {
        self.gone = false;
        self.pending = None;
        self.active = None;
        self.faults.clear();
    }
    fn commit(&mut self, request: Request) -> Result<Reply, Kind> {
        match request {
            Request::Open(profile) => {
                self.generation = self.generation.wrapping_add(1);
                let binding = Binding {
                    interface: self.cfg.interface,
                    generation: self.generation,
                };
                self.active = Some((binding, profile));
                Ok(Reply::Opened(binding))
            }
            Request::Update(binding, change) => {
                let prior = self.active.ok_or(Kind::Invalid)?.1;
                let selected = change.apply(self.cfg.caps, prior).map_err(|e| e.kind())?;
                self.active = Some((binding, selected));
                Ok(Reply::Done)
            }
            Request::Close(_) => {
                self.active = None;
                Ok(Reply::Done)
            }
        }
    }
    /// Form an independent receive packet for another provider, with
    /// TSF, signal, channel metadata and trailing FCS.
    pub fn on_air(&self, tx: &Tx<'_>, tsf: u64, signal: i8) -> Result<Vec<u8>, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let (active, profile) = self.active.ok_or(Kind::Invalid)?;
        let header = tx.header();
        if tx.binding() != active
            || header[10..16] != profile.mac.0
            || header[16..22] != profile.bssid.0
        {
            return Err(Kind::Invalid);
        }
        let mut packet = vec![0; 23];
        packet[2] = 23;
        packet[4] = 0x2b;
        packet[8..16].copy_from_slice(&tsf.to_le_bytes());
        packet[16] = 0x10;
        let channel = profile.channel.primary();
        packet[18..20].copy_from_slice(&channel.mhz().to_le_bytes());
        packet[20..22].copy_from_slice(
            &(if channel.band() == wlan::Band::Ghz5 {
                0x140u16
            } else {
                0xc0
            })
            .to_le_bytes(),
        );
        packet[22] = signal.cast_unsigned();
        packet.extend_from_slice(header);
        packet.extend_from_slice(tx.body());
        let fcs = eth::crc::fcs(&packet[23..]);
        packet.extend_from_slice(&fcs.to_le_bytes());
        Ok(packet)
    }
}
impl Provider for Model {
    type Error = Kind;
    fn capabilities(&self) -> Capabilities {
        self.cfg.caps
    }
    fn pending(&self) -> Option<Request> {
        self.pending.map(|p| p.request)
    }
    fn begin(&mut self, _: &(impl Diag + ?Sized), request: Request) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.pending.is_some() {
            return Err(Kind::Invalid);
        }
        match request {
            Request::Open(profile) => {
                if self.active.is_some() || self.cfg.caps.select(profile) != Ok(profile) {
                    return Err(Kind::Invalid);
                }
            }
            Request::Update(binding, change) => {
                let (active, profile) = self.active.ok_or(Kind::Invalid)?;
                if active != binding {
                    return Err(Kind::Invalid);
                }
                change.apply(self.cfg.caps, profile).map_err(|e| e.kind())?;
            }
            Request::Close(binding) => {
                if self.active.map(|a| a.0) != Some(binding) {
                    return Err(Kind::Invalid);
                }
            }
        }
        let fault = self.faults.pop_front();
        if let Some(Fault::Before(kind)) = fault {
            return Err(kind);
        }
        self.requests.push(request);
        self.pending = Some(Pending {
            request,
            fault,
            applied: None,
        });
        Ok(())
    }
    async fn finish(&mut self, h: &(impl Hal + ?Sized)) -> Result<Reply, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let mut pending = self.pending.ok_or(Kind::Invalid)?;
        let (reply, deadline) = if let Some(done) = pending.applied {
            done
        } else {
            let reply = match pending.fault {
                Some(Fault::Reject(status, retry)) => Reply::Rejected { status, retry },
                Some(Fault::Protocol) => {
                    if matches!(pending.request, Request::Open(_)) {
                        Reply::Done
                    } else {
                        Reply::Opened(Binding {
                            interface: 1,
                            generation: 0,
                        })
                    }
                }
                _ => self.commit(pending.request)?,
            };
            let ready = (reply, h.now().saturating_add(self.cfg.latency));
            pending.applied = Some(ready);
            self.pending = Some(pending);
            ready
        };
        wait::delay(h, deadline.since(h.now())).await;
        self.pending = None;
        match pending.fault {
            Some(Fault::After(kind)) => {
                pending.fault = None;
                self.pending = Some(pending);
                Err(kind)
            }
            Some(Fault::Gone) => {
                self.pending = Some(pending);
                self.vanish();
                Err(Kind::Gone)
            }
            _ => Ok(reply),
        }
    }
}
