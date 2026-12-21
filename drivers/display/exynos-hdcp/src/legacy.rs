//! HDCP 1.3 over native AUX. linux: hdcp/samsung/auth13.c.
use crate::{
    Controller, Error, Fault, Result, Session, Unsupported, Wait, sink,
    wire::{Command, Operation as Op, put},
};
use dp::hdcp::{Capabilities, Topology, Version, legacy as d};
use dp_aux::Aux;
use hw::{Diag, Sleep, wait};
use ipc::Packet;

impl<P: Packet> Controller<'_, P> {
    pub(crate) async fn legacy(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Session> {
        let mut byte = [0];
        sink::read(a, h, d::BCAPS, &mut byte).await?;
        let caps = Capabilities::legacy(byte[0]);
        if !caps.capable {
            return Err(Unsupported::Version.into());
        }
        let mut selector = [0; 5];
        sink::read(a, h, d::BKSV, &mut selector).await?;
        if !d::well_formed(selector) {
            return Err(Fault::Selector.into());
        }
        // linux: teeif.h hci_ksvexchange_t. BKSV, An and AKSV occupy
        // aligned 64-bit words. The repeater flag retains BCAPS bit 1.
        let body = self.channel.scratch.prepare(Op::Selectors);
        body[8..13].copy_from_slice(&selector);
        put(body, 32, u32::from(byte[0] & 2));
        let reply = self.channel.protocol(h, Op::Selectors).await?;
        selector.copy_from_slice(&reply[24..29]);
        if !d::well_formed(selector) {
            return Err(Fault::Output(Op::Selectors).into());
        }
        sink::write(a, h, d::AN, &reply[16..24]).await?;
        sink::write(a, h, d::AKSV, &selector).await?;
        self.verify_link(h, a).await?;
        // Do not advertise a protected session before the trusted
        // service accepts the entire downstream list.
        let topology = if caps.repeater {
            Some(self.legacy_list(h, a).await?)
        } else {
            None
        };
        Ok(Session {
            version: Version::V13,
            topology,
        })
    }
    async fn verify_link(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<()> {
        let delay = self.cfg.timeouts.response;
        wait::delay(h, delay).await;
        let st = sink::status(a, h, Version::V13).await?;
        if !st.r_prime() || st.reauthenticate() || st.failed() {
            return Err(Fault::Sink(st).into());
        }
        let mut left = self.cfg.retries.link;
        loop {
            let body = self.channel.scratch.prepare(Op::VerifyR);
            let result = match sink::read(a, h, d::RI_PRIME, &mut body[4..6]).await {
                Ok(()) => self.channel.protocol(h, Op::VerifyR).await.map(|_| ()),
                Err(e) => Err(e),
            };
            left -= 1;
            if !retry(result, left, Op::VerifyR) {
                return result;
            }
            wait::delay(h, delay).await;
        }
    }
    async fn legacy_list(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Topology> {
        sink::ready(a, h, Wait::Selectors, self.cfg.timeouts.selectors).await?;
        let mut info = [0; 2];
        sink::read(a, h, d::BINFO, &mut info).await?;
        let topology = Topology::parse(Version::V13, info);
        if topology.overflow() {
            return Err(Fault::Topology(topology.raw()).into());
        }
        let size = topology.bytes();
        if size != 0 {
            let list = &mut self.channel.scratch.selectors[..size];
            sink::fifo(a, h, list).await?;
            for &selector in list.as_chunks::<5>().0 {
                if !d::well_formed(selector) {
                    return Err(Fault::Selector.into());
                }
            }
        }
        let mut left = self.cfg.retries.repeater;
        loop {
            let mut v = [0; 20];
            let result = match sink::read(a, h, d::V_PRIME, &mut v).await {
                Ok(()) => {
                    // linux: teeif.h hci_verifyvprime_t, fixed V prime
                    // position after the complete 635-byte KSV array.
                    self.channel.scratch.prepare_legacy(info, size, v);
                    self.channel.protocol(h, Op::VerifyV).await.map(|_| ())
                }
                Err(e) => Err(e),
            };
            left -= 1;
            if !retry(result, left, Op::VerifyV) {
                return result.map(|()| topology);
            }
        }
    }
}
// linux: compare_rprime and hdcp13_dplink_repeater_auth reread the
// rolling response, preserving the same selector list.
fn retry(result: Result<()>, left: u8, op: Op) -> bool {
    let Err(e) = result else { return false };
    left != 0
        && (sink::transient(e)
            || matches!(e,Error::Device(Fault::Status{command:Command::Protocol(v),..}) if v==op))
}
