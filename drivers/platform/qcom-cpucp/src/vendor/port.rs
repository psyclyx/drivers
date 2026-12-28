//! One algorithm as the [`Firmware`] port that other drivers take.
use super::{Algorithm, GET, Param, SET, START, STOP, Vendor, WORDS};
use crate::{Error, Fault, Invalid, Result};
use hw::{Diag, Mmio, Sleep};
use scmi::{Firmware, Refusal};

/// [`Vendor`] bound to an algorithm. It is the channel while it lives, so
/// make a new one for each use.
pub struct Port<'a, H: ?Sized, M, T> {
    hal: &'a H,
    vendor: &'a mut Vendor<M, T>,
    algorithm: Algorithm,
}
impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// The port of an algorithm that this crate has no functions for.
    pub const fn port<'a, H: ?Sized>(
        &'a mut self,
        hal: &'a H,
        algorithm: Algorithm,
    ) -> Port<'a, H, M, T> {
        Port {
            hal,
            vendor: self,
            algorithm,
        }
    }
}
impl<H: Sleep + Diag, M: Mmio, T: Mmio> Port<'_, H, M, T> {
    // Requests are whole words, as every algorithm of the phone has them.
    async fn send(&mut self, message: u8, id: u32, value: &[u8], reply: &mut [u8]) -> Result<()> {
        let (words, rest) = value.as_chunks::<4>();
        if words.len() > WORDS || !rest.is_empty() {
            return Err(Invalid::Value(value.len()).into());
        }
        let mut p = Param::new(self.algorithm, id, []);
        for (to, b) in p.words.iter_mut().zip(words) {
            *to = u32::from_le_bytes(*b);
        }
        p.len = words.len();
        let mut msg = [0; WORDS + 4];
        let to = (super::PROTOCOL, message);
        let msg = p.message(&mut msg);
        let agent = &mut self.vendor.agent;
        if agent.call_bytes(self.hal, to, msg, reply).await? < reply.len() {
            return Err(Fault::Reply.into());
        }
        Ok(())
    }
}
// Of all refusals only this one says that nothing ran.
fn kind(e: Error) -> hw::Kind {
    match e {
        Error::Device(Fault::Refused(Refusal::NotSupported)) => hw::Kind::Unsupported,
        e => e.kind(),
    }
}
impl<H: Sleep + Diag, M: Mmio, T: Mmio> Firmware for Port<'_, H, M, T> {
    async fn get(&mut self, id: u32, request: &[u8], reply: &mut [u8]) -> Result<(), hw::Kind> {
        self.send(GET, id, request, reply).await.map_err(kind)
    }
    async fn set(&mut self, id: u32, value: &[u8]) -> Result<(), hw::Kind> {
        self.send(SET, id, value, &mut []).await.map_err(kind)
    }
    async fn start(&mut self, id: u32, value: &[u8]) -> Result<(), hw::Kind> {
        self.send(START, id, value, &mut []).await.map_err(kind)
    }
    async fn stop(&mut self, id: u32, value: &[u8]) -> Result<(), hw::Kind> {
        self.send(STOP, id, value, &mut []).await.map_err(kind)
    }
}
