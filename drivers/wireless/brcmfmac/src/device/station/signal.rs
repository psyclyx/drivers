//! Interface-scoped station power and signal monitoring.
//! linux: `wl_cfg80211.c` wl_cfg80211_set_suspend_bcn_li_dtim and
//! `dhd_linux.c` dhd_dev_set_rssi_monitor_cfg.
use super::{Completion, Session};
use crate::{
    Error, Fault, Result,
    wire::wl::{
        Request, code,
        signal::{Listen, Timing, Window},
    },
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

/// Firmware support for the optional low-power scanning control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lpas {
    /// The firmware accepted the requested setting.
    Applied,
    /// The firmware reports BCME_UNSUPPORTED for this control.
    Unsupported,
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Start or replace the associated station's RSSI thresholds, or
    /// pass `None` to stop. Subscribe to `Kind::RSSI_LQM` and post
    /// sufficient event buffers before starting. Stop at disconnect.
    pub async fn rssi_monitor(&mut self, window: Option<Window>) -> Result<()> {
        let cfg = if let Some(window) = window {
            let data = window.encode()?;
            self.radio.require_event(4)?;
            data
        } else {
            Window::STOP
        };
        self.set(Request::set("rssi_monitor", &cfg)).await
    }

    /// Read current beacon timing using the two station ioctls. Discard
    /// the result if an association change occurs between the queries.
    /// A single `Session::bss` reply can also supply both fields.
    pub async fn beacon_timing(&mut self) -> Result<Timing> {
        let period = u32::from_le_bytes(
            self.read(Request::direct(code::GET_BEACON, &[0; 4]))
                .await?,
        );
        if !(1..=u32::from(u16::MAX)).contains(&period) {
            return Err(Fault::Response {
                code: code::GET_BEACON,
            }
            .into());
        }
        let dtim = u32::from_le_bytes(self.read(Request::direct(code::GET_DTIM, &[0; 4])).await?);
        if !(1..=u32::from(u8::MAX)).contains(&dtim) {
            return Err(Fault::Response {
                code: code::GET_DTIM,
            }
            .into());
        }
        Ok(Timing {
            period: period as u16,
            dtim: dtim as u8,
        })
    }

    /// Program this interface before suspending the transport. Apply
    /// `Listen::awake` after resume. Failure may leave a prefix active.
    /// Drain any interrupted command with [`Self::finish`], then reapply
    /// the entire desired profile before entering sleep.
    pub async fn listen(&mut self, settings: Listen) -> Result<Lpas> {
        self.set_u32("bcn_li_dtim", settings.dtims()).await?;
        let extended = u32::from(settings.extended());
        let lpas = match self.set_u32("lpas", extended).await {
            Ok(()) => Lpas::Applied,
            Err(Error::Device(Fault::Command {
                code: code::SET_VAR,
                status: -23,
            })) => Lpas::Unsupported,
            Err(e) => return Err(e),
        };
        self.set_u32("bcn_to_dly", extended).await?;
        if let Some(every) = settings.every_beacon() {
            self.set_u32("bcn_li_bcn", u32::from(every)).await?;
        }
        Ok(lpas)
    }
}
