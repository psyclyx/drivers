//! Clock of the debug subsystem. linux: qmp_qdss_clk_ops.
use crate::{Error, Invalid, Result, error::fault};
use ::clock::{Demand, Provider};
use hw::{Diag, Sleep};
use rpmh::aoss::Aoss;

/// The `qdss` clock, the only one of the node. Trace components need it.
/// The bus argument of a request is any [`Aoss`].
#[derive(Debug, Default)]
pub struct DebugClock {
    // `None` while the state is unknown.
    on: Option<bool>,
}
impl DebugClock {
    /// State unknown until the first request.
    #[must_use]
    pub const fn new() -> Self {
        Self { on: None }
    }
}
impl<A: Aoss + ?Sized> Provider<A> for DebugClock {
    type Id = ();
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        aoss: &mut A,
        h: &H,
        (): (),
        demand: Demand,
    ) -> Result<()> {
        let on = match demand {
            Demand::Off => false,
            Demand::Gate => true,
            Demand::Rate(_) => return Err(Invalid::Rate.into()),
        };
        if self.on != Some(on) {
            self.on = None;
            let text: &[u8] = if on {
                b"{class: clock, res: qdss, val: 1}"
            } else {
                b"{class: clock, res: qdss, val: 0}"
            };
            aoss.send(h, text).await.map_err(fault)?;
            self.on = Some(on);
        }
        Ok(())
    }
}
