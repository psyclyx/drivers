//! Firmware residency histogram snapshot protocol.
use crate::{
    Error, Fault, Invalid, Result, Zone,
    wire::{Op, Reply, Request},
};
use core::time::Duration;
use hw::{Diag, Sleep};
use ipc::Rpc;

/// Observed temperature and associated timestamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Extreme {
    /// Whole degrees Celsius.
    pub celsius: u8,
    /// Firmware ticks.
    pub timestamp: u64,
}

impl From<Reply> for Extreme {
    fn from(r: Reply) -> Self {
        Self {
            celsius: r.temperature,
            timestamp: r.data,
        }
    }
}
/// One latched histogram in firmware ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Residency {
    /// Time spent in each interval, zero padded.
    pub ticks: [u64; 9],
    /// Number of valid entries.
    pub buckets: u8,
    /// Hottest observed sample.
    pub maximum: Extreme,
    /// Coldest observed sample.
    pub minimum: Extreme,
}

/// Convert with the ACPM Linux time base approximation, 20 and 1/3 ns.
/// Split the high seconds to retain all 64 bits of uptime.
pub fn duration(ticks: u64) -> Duration {
    let ns = u128::from(ticks) * 20 + u128::from(ticks / 3);
    Duration::new((ns / 1_000_000_000) as u64, (ns % 1_000_000_000) as u32)
}
impl<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized> Zone<'_, B, H> {
    /// Clear time-in-state counters and request a fresh measurement.
    pub async fn reset_residency(&mut self) -> Result<()> {
        self.set(Op::ResetResidency, 0).await?;
        self.temperature().await.map(|_| ())
    }
    /// Apply thresholds in increasing whole degrees Celsius.
    pub async fn set_buckets(&mut self, limits: &[u8]) -> Result<()> {
        if limits.len() > 8 || limits.windows(2).any(|p| p[0] >= p[1]) {
            return Err(Error::Invalid(Invalid::Buckets));
        }
        let mut data = [0; 8];
        data[..limits.len()].copy_from_slice(limits);
        self.set(Op::SetCount, limits.len() as u64).await?;
        if !limits.is_empty() {
            self.set(Op::SetBuckets, u64::from_le_bytes(data)).await?;
        }
        self.temperature().await.map(|_| ())
    }
    async fn count(&mut self) -> Result<u8> {
        let n = self.send(Op::Count, 0, 0).await?.data as u32;
        if n > 8 {
            return Err(Error::Device(Fault::Count(n)));
        }
        Ok(n as u8)
    }
    /// Return threshold count and write that many limits to the caller.
    pub async fn buckets(&mut self, limits: &mut [u8; 8]) -> Result<usize> {
        let n = usize::from(self.count().await?);
        if n != 0 {
            let bytes = self.send(Op::Buckets, 0, 0).await?.data.to_le_bytes();
            limits[..n].copy_from_slice(&bytes[..n]);
        }
        Ok(n)
    }
    async fn stats(&mut self, index: u8, sub: u8) -> Result<Reply> {
        Request {
            index,
            sub,
            ..Request::new(Op::Stats, self.id)
        }
        .issue(self.b, self.h)
        .await
    }
    async fn latched(&mut self, buckets: u8) -> Result<Residency> {
        self.stats(0, 3).await?;
        let mut ticks = [0; 9];
        for i in 0..buckets {
            ticks[usize::from(i)] = self.stats(i, 0).await?.data;
        }
        let maximum = self.stats(0, 1).await?.into();
        let minimum = self.stats(0, 2).await?.into();
        Ok(Residency {
            ticks,
            buckets,
            maximum,
            minimum,
        })
    }
    /// Read one coherent residency snapshot. Always attempt to close
    /// the latch, even on firmware error. A failed close or a cancelled
    /// future blocks new zone operations until [`crate::Controller::thaw`].
    pub async fn residency(&mut self) -> Result<Residency> {
        let buckets = self.count().await? + 1;
        self.temperature().await?;
        self.owner.frozen = Some(self.id);
        let result = self.latched(buckets).await;
        let release = self.owner.thaw(self.b, self.h).await;
        let data = result?;
        release?;
        Ok(data)
    }
}
