//! The control virtqueue (Linux `virtnet_send_command_reply()` and its
//! callers: `virtnet_rx_mode_work()`, `virtnet_set_mac_address()`,
//! `virtnet_set_queues()`, `virtnet_ack_link_announce()`,
//! `virtnet_vlan_rx_add_vid()`, `virtnet_set_guest_offloads()`).
//!
//! A command is a chain of `[hdr][payload]` out-segments and one `[ack]`
//! in-segment. The caller owns one buffer for all of it ([`Command`] lays
//! it out) and the control queue; [`exec`] runs one command to completion,
//! polling the queue the way Linux spins.

use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, Segment};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, Wait};
use crate::net::wire::{
    CTRL_ACK_LEN, CTRL_ANNOUNCE, CTRL_ANNOUNCE_ACK, CTRL_GUEST_OFFLOADS, CTRL_GUEST_OFFLOADS_SET,
    CTRL_HDR_LEN, CTRL_MAC, CTRL_MAC_ADDR_SET, CTRL_MAC_TABLE_SET, CTRL_MQ, CTRL_MQ_VQ_PAIRS_SET,
    CTRL_RX, CTRL_VLAN, CTRL_VLAN_ADD, CTRL_VLAN_DEL, CtrlHdr, ETH_ALEN, NET_OK, encode_mac_table,
};
use crate::ring::{AddError, Virtqueue};

/// One control command's bytes as laid out in the caller's buffer:
/// header at 0, payload at 2, ack after the payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command<'a> {
    /// The class and command.
    pub hdr: CtrlHdr,
    /// Command-specific data (`out` scatterlist in Linux).
    pub payload: &'a [u8],
}

impl<'a> Command<'a> {
    /// A command.
    #[must_use]
    pub const fn new(class: u8, cmd: u8, payload: &'a [u8]) -> Self {
        Self {
            hdr: CtrlHdr { class, cmd },
            payload,
        }
    }
    /// Offset of the ack byte in the buffer.
    #[must_use]
    pub const fn ack_offset(&self) -> usize {
        CTRL_HDR_LEN + self.payload.len()
    }
    /// Bytes the buffer needs.
    #[must_use]
    pub const fn size(&self) -> usize {
        self.ack_offset() + CTRL_ACK_LEN
    }
    /// Write the command into `buf` with the ack pre-set to `!0`
    /// (`vi->ctrl->status = ~0`), sync it, and describe it as segments:
    /// `out` = header (and payload if any), `inp` = the ack.
    pub fn stage<D: DmaBuffer>(
        &self,
        buf: &mut D,
        out: &mut [Segment; 2],
        inp: &mut [Segment; 1],
    ) -> Result<usize, Invalid> {
        if buf.len() < self.size() {
            return Err(Invalid::BufferTooSmall {
                need: self.size(),
                have: buf.len(),
            });
        }
        buf.write_bytes(0, &self.hdr.encode());
        buf.write_bytes(CTRL_HDR_LEN, self.payload);
        buf.write_u8(self.ack_offset(), !0);
        buf.sync_for_device(0, self.size());
        out[0] = Segment::new(buf.bus_addr(), CTRL_HDR_LEN as u32);
        let n = if self.payload.is_empty() {
            1
        } else {
            out[1] = Segment::new(buf.bus_addr_at(CTRL_HDR_LEN), self.payload.len() as u32);
            2
        };
        inp[0] = Segment::new(buf.bus_addr_at(self.ack_offset()), CTRL_ACK_LEN as u32);
        Ok(n)
    }
    /// The ack the device wrote, after completion.
    pub fn ack<D: DmaBuffer>(&self, buf: &D) -> u8 {
        buf.sync_for_cpu(self.ack_offset(), CTRL_ACK_LEN);
        buf.read_u8(self.ack_offset())
    }
}

/// `VIRTIO_NET_CTRL_RX_*`: one byte, on or off (`virtnet_rx_mode_work()`).
#[must_use]
pub const fn rx_mode(cmd: u8, on: bool) -> ([u8; 1], u8, u8) {
    ([on as u8], CTRL_RX, cmd)
}

/// `VIRTIO_NET_CTRL_MAC_ADDR_SET` (`virtnet_set_mac_address()`).
#[must_use]
pub const fn mac_addr_set(mac: [u8; ETH_ALEN]) -> ([u8; ETH_ALEN], u8, u8) {
    (mac, CTRL_MAC, CTRL_MAC_ADDR_SET)
}

/// `VIRTIO_NET_CTRL_MAC_TABLE_SET`: the unicast table then the multicast
/// table, each `entries` + addresses, into `out` ("use one buffer for both
/// lists"). Returns the payload length.
pub fn mac_table_set(
    uc: &[[u8; ETH_ALEN]],
    mc: &[[u8; ETH_ALEN]],
    out: &mut [u8],
) -> Result<(usize, u8, u8), Invalid> {
    let need = 8 + (uc.len() + mc.len()) * ETH_ALEN;
    if out.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    let n = encode_mac_table(uc, out).ok_or(Invalid::BufferTooSmall {
        need,
        have: out.len(),
    })?;
    encode_mac_table(mc, &mut out[n..]).ok_or(Invalid::BufferTooSmall {
        need,
        have: out.len(),
    })?;
    Ok((need, CTRL_MAC, CTRL_MAC_TABLE_SET))
}

/// `VIRTIO_NET_CTRL_MQ_VQ_PAIRS_SET` (`virtnet_set_queues()`).
#[must_use]
pub const fn mq_vq_pairs_set(pairs: u16) -> ([u8; 2], u8, u8) {
    (pairs.to_le_bytes(), CTRL_MQ, CTRL_MQ_VQ_PAIRS_SET)
}

/// `VIRTIO_NET_CTRL_ANNOUNCE_ACK` (`virtnet_ack_link_announce()`).
#[must_use]
pub const fn announce_ack() -> ([u8; 0], u8, u8) {
    ([], CTRL_ANNOUNCE, CTRL_ANNOUNCE_ACK)
}

/// `VIRTIO_NET_CTRL_VLAN_ADD`/`_DEL` (`virtnet_vlan_rx_add_vid()`).
#[must_use]
pub const fn vlan(vid: u16, add: bool) -> ([u8; 2], u8, u8) {
    (
        vid.to_le_bytes(),
        CTRL_VLAN,
        if add { CTRL_VLAN_ADD } else { CTRL_VLAN_DEL },
    )
}

/// `VIRTIO_NET_CTRL_GUEST_OFFLOADS_SET` (`virtnet_set_guest_offloads()`):
/// the offload feature bits the guest wants on.
#[must_use]
pub const fn guest_offloads_set(offloads: u64) -> ([u8; 8], u8, u8) {
    (
        offloads.to_le_bytes(),
        CTRL_GUEST_OFFLOADS,
        CTRL_GUEST_OFFLOADS_SET,
    )
}

/// Run `cmd` on the control queue `cvq` using `buf` for its bytes
/// (`virtnet_send_command_reply()`): stage, add, kick, poll for the used
/// entry (bounded by `Timeouts::ctrl_cmd`), check the ack. `token` is what
/// the queue hands back; the queue must carry nothing else.
pub async fn exec<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
    hal: &H,
    cvq: &mut Q,
    buf: &mut D,
    cmd: &Command<'_>,
    token: T,
    timeouts: &Timeouts,
) -> Result<(), Error> {
    let mut out = [Segment::default(); 2];
    let mut inp = [Segment::default(); 1];
    let n = cmd.stage(buf, &mut out, &mut inp)?;
    match cvq.add(hal, &out[..n], &inp, token) {
        Ok(_) => {}
        Err(AddError::Full { .. }) => return Err(Error::QueueUnavailable { index: cvq.index() }),
        Err(AddError::Invalid(i)) => return Err(i.into()),
        Err(AddError::Broken(f)) => return Err(f.into()),
    }
    cvq.kick(hal);
    // Spin for a response, the kick causes an ioport write, trapping into
    // the hypervisor, so the request should be handled immediately.
    let r = wait_for(hal, timeouts.ctrl_cmd, timeouts.ctrl_cmd_poll, || {
        if let Some(f) = cvq.fault() {
            return Some(Err(Error::QueueBroken(f)));
        }
        match cvq.poll_used(hal) {
            Some(u) if u.token == token => Some(Ok(())),
            _ => None,
        }
    })
    .await;
    match r {
        Ok(Ok(())) => {}
        Ok(Err(e)) => return Err(e),
        Err(t) => return Err(Error::timed_out(Wait::CtrlCommand, t)),
    }
    if cmd.ack(buf) == NET_OK {
        Ok(())
    } else {
        Err(Error::CtrlRejected {
            class: cmd.hdr.class,
            cmd: cmd.hdr.cmd,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::net::wire::CTRL_RX_PROMISC;
    use pure_hw::BusAddr;
    use pure_hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn command_layout_in_the_buffer() {
        let (p, class, cmd) = mq_vq_pairs_set(4);
        let c = Command::new(class, cmd, &p);
        assert_eq!(c.size(), 5);
        assert_eq!(c.ack_offset(), 4);
        let mut buf = HostDma::new(vec![0u8; 16], BusAddr(0x9000));
        let mut out = [Segment::default(); 2];
        let mut inp = [Segment::default(); 1];
        assert_eq!(c.stage(&mut buf, &mut out, &mut inp), Ok(2));
        assert_eq!(
            &buf.bytes()[..5],
            &[CTRL_MQ, CTRL_MQ_VQ_PAIRS_SET, 4, 0, 0xff]
        );
        assert_eq!(out[0], Segment::new(BusAddr(0x9000), 2));
        assert_eq!(out[1], Segment::new(BusAddr(0x9002), 2));
        assert_eq!(inp[0], Segment::new(BusAddr(0x9004), 1));
        assert_eq!(c.ack(&buf), 0xff);
        let (p, class, cmd) = announce_ack();
        let c = Command::new(class, cmd, &p);
        assert_eq!(c.stage(&mut buf, &mut out, &mut inp), Ok(1));
        assert_eq!(inp[0].addr, BusAddr(0x9002));
        let mut tiny = HostDma::new(vec![0u8; 2], BusAddr(0));
        assert_eq!(
            c.stage(&mut tiny, &mut out, &mut inp),
            Err(Invalid::BufferTooSmall { need: 3, have: 2 })
        );
    }

    #[test]
    fn payload_encoders() {
        assert_eq!(rx_mode(CTRL_RX_PROMISC, true), ([1], CTRL_RX, 0));
        assert_eq!(mac_addr_set([1, 2, 3, 4, 5, 6]).1, CTRL_MAC);
        assert_eq!(vlan(0x123, false), ([0x23, 0x01], CTRL_VLAN, CTRL_VLAN_DEL));
        assert_eq!(guest_offloads_set(1 << 7).0[0], 0x80);
        let mut out = vec![0u8; 64];
        let (n, class, cmd) = mac_table_set(&[[1; 6]], &[[2; 6], [3; 6]], &mut out).unwrap();
        assert_eq!((n, class, cmd), (8 + 18, CTRL_MAC, CTRL_MAC_TABLE_SET));
        assert_eq!(&out[..4], &[1, 0, 0, 0]);
        assert_eq!(&out[10..14], &[2, 0, 0, 0]);
        assert_eq!(&out[20..26], &[3; 6]);
        let mut small: Vec<u8> = vec![0; 8];
        assert!(mac_table_set(&[[1; 6]], &[], &mut small).is_err());
    }
}
