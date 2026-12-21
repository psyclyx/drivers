//! USB tethering uses AP-owned GSI rings with modem-owned IPA setup.
//! linux: ipa_client.c, ipa3_request_gsi_channel, ipa3_enable_data_path,
//! ipa3_xdci_connect and ipa3_stop_ul_chan_with_data_drain.
use super::{
    Controller, Delay, External, Fault, HOLB_TIMEOUT, Remote, RemoteOp, RemoteReply, Result,
    engine, gsi,
};
use crate::{
    Direction, Owner,
    endpoint::{Sequence, program},
    regs::{ENDP_INIT_CFG, ENDP_INIT_RSRC_GRP, ENDP_INIT_SEQ, STRIDE},
};
use hw::{Hal, Mmio};

impl External {
    pub(super) fn delay<M, S>(&self, c: &Controller<'_, M, S>) -> bool {
        self.pipe.transmit()
            && (c.config.delay == Delay::Endpoint
                || !self.pipe.bridged() && c.config.delay == Delay::Flow)
    }
    pub(super) fn assign<M: Mmio, S: Mmio>(&self, c: &Controller<'_, M, S>) -> Result<()> {
        let id = self.pipe.id;
        if let Owner::Bridge { group, transmit } = self.pipe.owner {
            let index = usize::from(id);
            if transmit {
                program(
                    &c.m,
                    ENDP_INIT_SEQ.at(index, STRIDE),
                    0xffff,
                    Sequence::TwoSkip as u32,
                )?;
            } else {
                // QMB DDR, no checksum or fragment offload on this consumer.
                program(&c.m, ENDP_INIT_CFG.at(index, STRIDE), 0x17f, 0)?;
            }
            program(
                &c.m,
                ENDP_INIT_RSRC_GRP.at(index, STRIDE),
                3,
                u32::from(group),
            )?;
        }
        if self.delay(c) {
            c.delay(id, true)?;
        } else if !self.pipe.transmit() {
            let timed = self.pipe.bridged() || matches!(self.peer(), super::Peer::Wifi(_));
            c.drop_after(id, Some(if timed { HOLB_TIMEOUT } else { 0 }))?;
        }
        Ok(())
    }
    pub(super) fn prepare<M: Mmio, S: Mmio>(&self, c: &Controller<'_, M, S>) -> Result<()> {
        if self.pipe.transmit() {
            if self.delay(c) {
                // Modem owns release for a tethering bridge. Re-arm the
                // delay on restart. Local producers release before START.
                c.delay(self.pipe.id, self.pipe.bridged())?;
            }
        } else {
            let timeout = if self.pipe.bridged() {
                Some(HOLB_TIMEOUT)
            } else {
                let Direction::Receive(rx) = self.pipe.local()?.direction else {
                    return Err(crate::Invalid::Direction.into());
                };
                rx.drop
            };
            c.drop_after(self.pipe.id, timeout)?;
        }
        Ok(())
    }
    fn request(&self) -> Remote {
        Remote::new(0, self.pipe.channel, RemoteOp::EnableFlow)
    }
    pub(super) async fn hold<G: Mmio>(
        &self,
        h: &impl Hal,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        match g.remote(h, self.request()).await.map_err(engine)? {
            RemoteReply::Done if g.flow_controlled(self.pipe.channel).map_err(engine)? => Ok(()),
            RemoteReply::NotRunning => Err(Fault::Gsi(gsi::Fault::Remote(2)).into()),
            RemoteReply::Retry => Err(Fault::Gsi(gsi::Fault::Remote(6)).into()),
            _ => Err(Fault::Flow(self.pipe.channel).into()),
        }
    }
    // Never start a hold just to stop the channel. Drain only an existing
    // transaction before issuing STOP. No descriptors have been published.
    pub(super) async fn drain_hold<G: Mmio>(
        &mut self,
        h: &impl Hal,
        g: &mut gsi::Controller<G>,
    ) -> Result<()> {
        if self.flow_pending {
            if g.pending_remote().is_some() {
                g.remote(h, self.request()).await.map_err(engine)?;
            }
            self.flow_pending = false;
        }
        Ok(())
    }
}
