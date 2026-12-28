//! Protocol 0x80 of Qualcomm: named parameters of the algorithms that run
//! in CPUCP. linux: qcom_scmi_vendor.c.
use crate::{Agent, Fault, Result};
use hw::{Diag, Mmio, Sleep};
use scmi::{Name, base};

pub mod memlat;
pub mod misc;
pub mod mpam;
mod port;
pub use port::Port;

/// Protocol number.
pub const PROTOCOL: u8 = 0x80;
const SET: u8 = 0x10;
const GET: u8 = 0x11;
const START: u8 = 0x12;
const STOP: u8 = 0x13;
/// Longest parameter of this driver, in words.
pub const WORDS: usize = 18;

/// An algorithm, named by up to eight characters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Algorithm(pub u64);

/// The value of a parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Param {
    /// Algorithm.
    pub algorithm: Algorithm,
    /// Parameter number.
    pub id: u32,
    words: [u32; WORDS],
    len: usize,
}
impl Param {
    /// A parameter of `N` words, at most [`WORDS`].
    pub const fn new<const N: usize>(algorithm: Algorithm, id: u32, value: [u32; N]) -> Self {
        const { assert!(N <= WORDS) };
        let mut words = [0; WORDS];
        let mut i = 0;
        while i < N {
            words[i] = value[i];
            i += 1;
        }
        Self {
            algorithm,
            id,
            words,
            len: N,
        }
    }
    /// The value.
    pub fn words(&self) -> &[u32] {
        &self.words[..self.len]
    }
    // The payload of a request.
    fn message<'a>(&self, msg: &'a mut [u32; WORDS + 4]) -> &'a [u32] {
        // Word 0 is the extended message id, always zero.
        msg[1] = self.algorithm.0 as u32;
        msg[2] = (self.algorithm.0 >> 32) as u32;
        msg[3] = self.id;
        msg[4..4 + self.len].copy_from_slice(self.words());
        &msg[..4 + self.len]
    }
}

/// The vendor protocol of one processor.
#[derive(Debug)]
pub struct Vendor<M, T> {
    agent: Agent<M, T>,
}
impl<M: Mmio, T: Mmio> Vendor<M, T> {
    /// Nothing is sent yet.
    pub const fn new(agent: Agent<M, T>) -> Self {
        Self { agent }
    }
    /// The channel, for other protocols of the same processor.
    pub const fn agent(&mut self) -> &mut Agent<M, T> {
        &mut self.agent
    }
    /// Which processor answers, such as `CPUCP` or `PDP0`.
    /// linux: `scmi_client_probe()` in dcvs/qcom_scmi_client.c.
    pub async fn identify<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Name> {
        let mut r = [0; 4];
        let to = (base::PROTOCOL, base::DISCOVER_SUB_VENDOR);
        self.agent.call(hal, to, &[], &mut r).await?;
        Ok(Name::from_words(r))
    }
    async fn send<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        message: u8,
        p: &Param,
        reply: &mut [u32],
    ) -> Result<usize> {
        let mut msg = [0; WORDS + 4];
        let msg = p.message(&mut msg);
        self.agent.call(hal, (PROTOCOL, message), msg, reply).await
    }
    /// Set a parameter.
    pub async fn set<H: Sleep + Diag>(&mut self, hal: &H, p: &Param) -> Result<()> {
        self.send(hal, SET, p, &mut []).await.map(drop)
    }
    /// Read a parameter of `N` words. The value of `p` goes with the
    /// request, for parameters that need it.
    pub async fn get<H: Sleep + Diag, const N: usize>(
        &mut self,
        hal: &H,
        p: &Param,
    ) -> Result<[u32; N]> {
        let mut reply = [0; N];
        if self.send(hal, GET, p, &mut reply).await? < N {
            return Err(Fault::Reply.into());
        }
        Ok(reply)
    }
    /// Start an activity.
    pub async fn start<H: Sleep + Diag>(&mut self, hal: &H, p: &Param) -> Result<()> {
        self.send(hal, START, p, &mut []).await.map(drop)
    }
    /// Stop an activity.
    pub async fn stop<H: Sleep + Diag>(&mut self, hal: &H, p: &Param) -> Result<()> {
        self.send(hal, STOP, p, &mut []).await.map(drop)
    }
}
