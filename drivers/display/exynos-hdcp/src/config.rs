//! Linux service deadlines and protocol policy.
use crate::{Invalid, Result, Unsupported};
use core::time::Duration;
use dp::hdcp::Version;
use hw::{Bound, time::ms};

/// Minimum protocol allowed by the content owner. A trusted demand
/// can always make this more restrictive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Policy {
    /// Only a modern receiver is acceptable.
    Require22,
    /// Use a legacy receiver only if modern support is absent.
    Prefer22,
    /// The transmitter is limited to legacy operation.
    LegacyOnly,
}
impl Policy {
    // linux: auth-control.c hdcp_worker uses zero as no demand. Treat
    // any service demand above HDCP_V1 as requiring modern protection.
    pub(crate) fn effective(self, demand: u32) -> Result<Self> {
        match demand {
            0 | 1 => Ok(self),
            2..=5 if self != Self::LegacyOnly => Ok(Self::Require22),
            2..=5 => Err(Unsupported::Version.into()),
            _ => Err(Unsupported::Demand(demand).into()),
        }
    }
    pub(crate) fn permits(self, v: Version) -> bool {
        !matches!(
            (self, v),
            (Self::Require22, Version::V13) | (Self::LegacyOnly, Version::V22)
        )
    }
}
/// Deadlines, status polling and mandatory wire delays. Use
/// [`Self::LINUX`] on hardware unless platform timing is specified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Independent send and response deadlines.
    pub packet: Bound,
    /// Start of authentication relative to connection.
    pub settle: Duration,
    /// Certificate availability after AKE init.
    pub certificate: Duration,
    /// Wait for H prime.
    pub hash: Bound,
    /// Wait for pairing information.
    pub pairing: Bound,
    /// Delay before retrieving the locality response.
    pub locality: Duration,
    /// Wait for receiver IDs.
    pub receivers: Bound,
    /// Stream management response delay.
    pub stream: Duration,
    /// Delay before enabling the modern link cipher.
    pub encryption: Duration,
    /// Legacy link response spacing.
    pub response: Duration,
    /// Wait for legacy repeater selectors.
    pub selectors: Bound,
}
impl Timeouts {
    /// linux: teeif.c TZ_BUF_TIMEOUT, TZ_MSG_TIMEOUT, auth-control.h
    /// HDCP_SCHEDULE_DELAY_MSEC, auth13.c and auth22-*.c waits,
    /// auth-state.c hdcp_tee_enable_enc_22.
    pub const LINUX: Self = Self {
        packet: Bound::new(ms(10_000), ms(1)),
        settle: ms(5000),
        certificate: ms(110),
        hash: Bound::new(ms(1100), ms(110)),
        pairing: Bound::new(ms(220), ms(110)),
        locality: ms(16),
        receivers: Bound::new(ms(3300), ms(110)),
        stream: ms(220),
        encryption: ms(200),
        response: ms(100),
        selectors: Bound::new(ms(5000), ms(2)),
    };
}
/// Bounded number of attempts, including the first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Complete handshakes before physical removal.
    pub connection: u8,
    /// AKE retries on transient receiver errors.
    pub modern: u8,
    /// Fresh challenges during a locality check.
    pub locality: u8,
    /// Legacy link verification attempts.
    pub link: u8,
    /// Legacy repeater verification attempts.
    pub repeater: u8,
}
impl Retries {
    /// linux: auth-control.c max_retry_count, auth22.c run_hdcp2_auth,
    /// auth22-lc.c MAX_LC_RETRY, auth13.c *_READ_RETRY_CNT.
    pub const LINUX: Self = Self {
        connection: 5,
        modern: 3,
        locality: 10,
        link: 3,
        repeater: 3,
    };
}
/// Host capabilities and timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Protocol restriction imposed by the source.
    pub policy: Policy,
    /// Use stored pairings if the service supports that operation.
    /// The reference firmware path disables lookup.
    pub reuse_pairing: bool,
    /// Wait policy.
    pub timeouts: Timeouts,
    /// Attempt counts.
    pub retries: Retries,
}
impl Config {
    /// linux: auth-control.c max_ver=2, auth22-ake.c DISABLE_PAIRING.
    pub const LINUX: Self = Self {
        policy: Policy::Prefer22,
        reuse_pairing: false,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
    pub(crate) fn validate(self) -> Result<()> {
        let t = self.timeouts;
        let r = self.retries;
        if [t.packet, t.hash, t.pairing, t.receivers, t.selectors]
            .iter()
            .any(|b| b.poll.is_zero())
            || [r.connection, r.modern, r.locality, r.link, r.repeater].contains(&0)
        {
            return Err(Invalid::Timing.into());
        }
        Ok(())
    }
}
