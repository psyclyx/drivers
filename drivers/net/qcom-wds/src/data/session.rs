//! WDS setup and service helpers.
use crate::{
    Binding, Controller, Data, Event, Network, Result, State,
    controller::accepted,
    error::{STATE, channel},
};
use hw::{Diag, Sleep};
use ipc::{Packet, qmi::State as Phase};
use qmi::{
    Header,
    radio::{Bind, Method, Transaction},
    wds::{self, runtime},
};

impl<T: AsMut<[u8]>, R: AsMut<[u8]>> Controller<Data, T, R> {
    /// Bind a subscription and data endpoint if requested, then select
    /// the IP family. After interruption finish the pending operation
    /// first. This helper skips previously completed setup stages.
    pub async fn configure<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<()> {
        self.checked(p, h)?;
        if self.pending().is_some() || self.side().is_some() {
            return Err(STATE);
        }
        let cfg = self.device.config();
        if let Some(subscription) = cfg.subscription
            && self.state() == State::Attached
        {
            accepted(
                self.execute(p, h, wds::BindSubscription, Bind { subscription }, notice)
                    .await?,
            )?;
        }
        if self.device.selected() {
            match cfg.binding {
                Binding::Implicit => (),
                Binding::Port(port) => {
                    accepted(
                        self.execute(p, h, wds::BindPort, wds::Port { port }, notice)
                            .await?,
                    )?;
                }
                Binding::Mux(link, client) => {
                    let input = wds::Mux {
                        endpoint: Some(link.endpoint),
                        mux: Some(link.mux),
                        client,
                    };
                    accepted(self.execute(p, h, wds::BindMux, input, notice).await?)?;
                }
            }
        }
        if self.state() != State::Ready {
            let family = wds::Family {
                family: cfg.family.code(),
            };
            accepted(self.execute(p, h, wds::SetFamily, family, notice).await?)?;
        }
        Ok(())
    }
    /// Request activation on the configured family. The returned handle
    /// remains owned by this client. Call [`Self::refresh`] for IP settings.
    pub async fn activate<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        mut input: wds::StartSettings<'_>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<u32> {
        let cfg = self.device.config();
        input.family.get_or_insert(cfg.family.code());
        Ok(accepted(self.execute(p, h, wds::Start, input, notice).await?)?.handle)
    }
    /// Try a side abort for an already published activation. Continue
    /// processing both responses even after the abort is acknowledged.
    pub fn try_abort<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<Option<Header>> {
        self.checked(p, h)?;
        let req = self.pending().ok_or(STATE)?;
        if req.id != wds::Start::ID || self.wire.state() != Phase::Waiting {
            return Err(STATE);
        }
        let result = self.wire.try_side(
            p,
            h,
            wds::Abort,
            Transaction {
                id: req.transaction,
            },
            &mut [0; 12],
        );
        if self.wire.state() == Phase::Failed {
            self.lost(h);
        }
        result.map_err(channel)
    }
    /// Request a complete IP configuration. A concurrent settings change
    /// invalidates the snapshot. Query again after processing that event.
    /// Suspended service keeps the snapshot gated until resumption.
    pub async fn refresh<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<Option<Network>> {
        let input = runtime::Requested {
            mask: Some(runtime::mask::IP),
        };
        accepted(self.execute(p, h, wds::GetSettings, input, notice).await?)?;
        Ok(self.device.network())
    }
    /// Deactivate only the session owned by this service client.
    pub async fn deactivate<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        disable_autoconnect: Option<bool>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> Result<()> {
        let handle = self.checked(p, h)?.handle().ok_or(STATE)?;
        let input = wds::StopSettings {
            handle,
            disable_autoconnect,
        };
        accepted(self.execute(p, h, wds::Stop, input, notice).await?)?;
        Ok(())
    }
}
