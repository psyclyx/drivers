//! HDCP 2.2 receiver authentication and one SST stream.
//! linux: hdcp/samsung/auth22*.c and teeif.h.
use crate::{
    Controller, Error, Fault, Result, Session, Wait, sink,
    wire::{Command, Operation as Op, get, put},
};
use dp::hdcp::{Capabilities, Topology, Version, modern as d};
use dp_aux::Aux;
use hw::{Diag, Sleep, wait};
use ipc::Packet;

// linux: auth22-internal.h HDCP_LINK_TYPE_DP.
const LINK: u32 = 1;

impl<P: Packet> Controller<'_, P> {
    pub(crate) async fn modern(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        caps: [u8; 3],
    ) -> Result<Session> {
        let mut left = self.cfg.retries.modern;
        loop {
            let r = self.modern_once(h, a, caps).await;
            left -= 1;
            if left == 0 || !matches!(r,Err(e) if sink::transient(e)) {
                return r;
            }
        }
    }
    async fn modern_once(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        caps: [u8; 3],
    ) -> Result<Session> {
        let repeater = Capabilities::modern(caps).repeater;
        self.exchange(h, a, caps).await?;
        self.locality(h, a).await?;
        self.establish(h, a, repeater).await?;
        let topology = if repeater {
            Some(self.repeater(h, a).await?)
        } else {
            None
        };
        Ok(Session {
            version: Version::V22,
            topology,
        })
    }

    // linux: auth22-ake.c auth22_exchange_master_key.
    async fn exchange(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        caps: [u8; 3],
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let body = self.channel.scratch.prepare(Op::Transmitter);
        put(body, 4, 8);
        put(body, 8, LINK);
        let out = self.channel.protocol(h, Op::Transmitter).await?;
        if get(out, 4) != 8 {
            return Err(Fault::Output(Op::Transmitter).into());
        }
        sink::write(a, h, d::RTX, &out[12..20]).await?;
        sink::write(a, h, d::TX_CAPS, &out[20..23]).await?;
        wait::delay(h, t.certificate).await;

        // Certificate, Rrx and RxCaps are adjacent in both representations.
        let body = self.channel.scratch.prepare(Op::Certificate);
        put(body, 4, 522);
        sink::read(a, h, d::CERT_RX, &mut body[8..541]).await?;
        if body[538..541] != caps {
            return Err(Fault::Changed.into());
        }
        self.channel.protocol(h, Op::Certificate).await?;
        let stored = self.pairing(h, a).await?;
        sink::ready(a, h, Wait::Hash, t.hash).await?;
        let body = self.channel.scratch.prepare(Op::VerifyH);
        put(body, 4, 32);
        sink::read(a, h, d::H_PRIME, &mut body[8..40]).await?;
        self.channel.protocol(h, Op::VerifyH).await?;
        if !stored {
            sink::ready(a, h, Wait::Pair, t.pairing).await?;
            let body = self.channel.scratch.prepare(Op::Pair);
            sink::read(a, h, d::EKH_KM_RD, &mut body[4..20]).await?;
            self.channel.protocol(h, Op::Pair).await?;
        }
        Ok(())
    }
    async fn pairing(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<bool> {
        if self.cfg.reuse_pairing {
            self.channel.scratch.prepare(Op::Lookup);
            let out = self.channel.protocol(h, Op::Lookup).await?;
            match out[36] {
                0 => {}
                1 => {
                    sink::write(a, h, d::EKH_KM_WR, &out[4..20]).await?;
                    sink::write(a, h, d::M, &out[20..36]).await?;
                    return Ok(true);
                }
                _ => return Err(Fault::Output(Op::Lookup).into()),
            }
        }
        let body = self.channel.scratch.prepare(Op::Fresh);
        put(body, 4, LINK);
        put(body, 8, 128);
        let out = self.channel.protocol(h, Op::Fresh).await?;
        if get(out, 8) != 128 {
            return Err(Fault::Output(Op::Fresh).into());
        }
        sink::write(a, h, d::EKPUB_KM, &out[12..140]).await?;
        Ok(false)
    }
    // linux: auth22-lc.c auth22_locality_check. A retry requires an
    // entirely new service-generated challenge and comparison.
    async fn locality(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<()> {
        let mut left = self.cfg.retries.locality;
        loop {
            let body = self.channel.scratch.prepare(Op::Challenge);
            put(body, 4, 8);
            let out = self.channel.protocol(h, Op::Challenge).await?;
            if get(out, 4) != 8 {
                return Err(Fault::Output(Op::Challenge).into());
            }
            sink::write(a, h, d::RN, &out[8..16]).await?;
            wait::delay(h, self.cfg.timeouts.locality).await;
            let body = self.channel.scratch.prepare(Op::VerifyL);
            put(body, 4, 32);
            let r = match sink::read(a, h, d::L_PRIME, &mut body[8..40]).await {
                Ok(()) => self.channel.protocol(h, Op::VerifyL).await.map(|_| ()),
                Err(e) => Err(e),
            };
            left -= 1;
            let Err(e) = r else { return Ok(()) };
            let rejected = matches!(
                e,
                Error::Device(Fault::Status {
                    command: Command::Protocol(Op::VerifyL),
                    ..
                })
            );
            if left == 0 || !(rejected || sink::transient(e)) {
                return Err(e);
            }
        }
    }
    // linux: auth22-ske.c do_send_ske_send_eks.
    async fn establish(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
        repeater: bool,
    ) -> Result<()> {
        let body = self.channel.scratch.prepare(Op::Vector);
        put(body, 4, 8);
        let out = self.channel.protocol(h, Op::Vector).await?;
        if get(out, 4) != 8 {
            return Err(Fault::Output(Op::Vector).into());
        }
        let mut riv = [0; 8];
        riv.copy_from_slice(&out[8..16]);
        let body = self.channel.scratch.prepare(Op::Session);
        put(body, 4, LINK);
        put(body, 24, 16);
        let out = self.channel.protocol(h, Op::Session).await?;
        if get(out, 24) != 16 {
            return Err(Fault::Output(Op::Session).into());
        }
        sink::write(a, h, d::EDKEY_KS, &out[8..24]).await?;
        sink::write(a, h, d::RIV, &riv).await?;
        if !repeater {
            sink::write(a, h, d::STREAM_TYPE, &[0]).await?;
        }
        Ok(())
    }
    // linux: auth22-repeater.c auth22_verify_receiver_id_list.
    pub(crate) async fn repeater(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<Topology> {
        sink::ready(a, h, Wait::Receivers, self.cfg.timeouts.receivers).await?;
        let body = self.channel.scratch.prepare(Op::Receivers);
        sink::read(a, h, d::RX_INFO, &mut body[4..6]).await?;
        let topology = Topology::parse(Version::V22, [body[4], body[5]]);
        if topology.overflow() || topology.older_downstream() {
            return Err(Fault::Topology(topology.raw()).into());
        }
        sink::read(a, h, d::SEQ_NUM_V, &mut body[6..9]).await?;
        sink::read(a, h, d::V_PRIME, &mut body[9..25]).await?;
        let n = topology.bytes();
        if n != 0 {
            sink::read(a, h, d::RECEIVER_ID_LIST, &mut body[25..25 + n]).await?;
        }
        let out = self.channel.protocol(h, Op::Receivers).await?;
        // The ABI reserves 32 receiver IDs, even though the DPCD
        // count is only five bits. The remaining bytes stay zero.
        sink::write(a, h, d::V, &out[185..201]).await?;
        self.stream(h, a).await?;
        Ok(topology)
    }
    // linux: auth22-stream.c auth22_stream_manage. SST has exactly
    // one stream with ID zero, and K is big endian on the wire.
    async fn stream(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        a: &mut (impl Aux + ?Sized),
    ) -> Result<()> {
        let body = self.channel.scratch.prepare(Op::Streams);
        body[4..6].copy_from_slice(&1u16.to_le_bytes());
        let out = self.channel.protocol(h, Op::Streams).await?;
        if !valid_stream(out) {
            return Err(Fault::Output(Op::Streams).into());
        }
        sink::write(a, h, d::SEQ_NUM_M, &out[69..72]).await?;
        sink::write(a, h, d::K, &out[72..74]).await?;
        sink::write(a, h, d::STREAM_ID_TYPE, &out[74..76]).await?;
        wait::delay(h, self.cfg.timeouts.stream).await;
        let body = self.channel.scratch.prepare(Op::VerifyM);
        sink::read(a, h, d::M_PRIME, &mut body[4..36]).await?;
        self.channel.protocol(h, Op::VerifyM).await?;
        Ok(())
    }
}
pub(crate) fn valid_stream(out: &[u8]) -> bool {
    matches!(out.get(72..76), Some([0, 1, 0, 0 | 1]))
}
