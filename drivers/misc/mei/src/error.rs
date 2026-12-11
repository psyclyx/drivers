//! Everything that can go wrong, as data.
//!
//! Linux turns most link failures into a scheduled `mei_reset()`; here
//! they are [`Fault`]s the caller sees, with the escalation Linux would
//! take spelled out ([`crate::ctrl::Escalation`]). A register reading all
//! ones is [`Error::Gone`].

use crate::wire::hbm::{DecodeError, Status, Version};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `mei_me_hw_ready_wait()`: the ME to report ready after a link
        /// reset (`timeouts.hw_ready`).
        HwReady => "the ME to become ready after a link reset",
        /// `mei_hbm_start_wait()`: the host version response
        /// (`timeouts.hbm`).
        HbmStart => "the HBM version response",
        /// The rest of the HBM handshake: capabilities, enumeration and
        /// every client's properties (`init_clients_timer`).
        Enumeration => "the HBM client enumeration",
        /// `mei_cl_connect()`/`mei_cl_disconnect()`: the ME's answer
        /// (`timeouts.cl_connect`).
        Connect => "the client connect response",
        /// The disconnect answer (`timeouts.cl_connect`).
        Disconnect => "the client disconnect response",
        /// A flow-control credit or the host buffer to send a message.
        Send => "a credit and room in the host buffer",
        /// A whole message from the ME client.
        Receive => "a message from the ME client",
        /// The PGI entry response (`timeouts.pgi`).
        PgIsolation => "the power-gating isolation response",
        /// A D0i3 change to complete (`timeouts.d0i3`).
        D0i3 => "the D0i3 transition",
    }
    /// Arguments or states the driver rejected.
    pub enum Invalid {
        /// The operation needs the link enabled (`MEI_DEV_ENABLED`).
        NotEnabled => "the link is not enabled",
        /// The connection is not in a state for this operation.
        ConnectionState => "the connection is not in a state for this",
        /// The connection belongs to a link that has since been reset.
        Stale => "the connection predates the last link reset",
        /// No ME client with that UUID or address was enumerated.
        NoSuchClient => "no such ME client",
        /// Every host client address is in use (`MEI_MAX_OPEN_HANDLE_COUNT`).
        NoHostAddress => "no free host client address",
        /// The message is longer than the client's MTU (`-EFBIG`).
        TooLong { len: usize, mtu: u32 } => "message of {len} bytes exceeds the client MTU {mtu}",
        /// A message is already being sent on this connection.
        TxInProgress => "a message is already in flight",
        /// A read is already pending (`-EBUSY`: "HW currently supports
        /// only one pending read").
        ReadPending => "a read is already pending",
        /// The receive buffer is too small for the message.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
    }
    /// What this driver or the firmware does not offer.
    pub enum Unsupported {
        /// The ME's HBM version is newer than the host speaks.
        HbmVersion(Version) => "HBM version {} not supported",
        /// The board's probe quirk excludes this device ("Device doesn't
        /// have valid ME Interface").
        Excluded => "the firmware SKU has no valid ME interface",
        /// The firmware does not support D0i3 / power gating.
        PowerGating => "power gating not supported",
        /// The ME speaks an HBM version without notifications
        /// (`hbm_f_ev_supported`).
        Notifications => "asynchronous notifications not supported",
        /// The board has no `ME_TRC` register.
        Trc => "no TRC register",
        /// The host buffer depth reads zero.
        NoHostBuffer => "the host circular buffer has no depth",
    }
    /// What the ME or the link reported.
    pub enum Fault {
        /// The ME is not ready (`mei_hw_is_ready()` false): it wants a link
        /// reset ("FW not ready: resetting").
        NotReady => "the ME is not ready: link reset needed",
        /// Host ready dropped while the link was up ("Force link reset").
        HostNotReady => "host ready dropped: link reset needed",
        /// A circular buffer's pointers are inconsistent (`-EOVERFLOW`).
        Overflow => "circular buffer pointers overflow",
        /// A message header failed `hdr_is_valid()` ("corrupted message header").
        BadHeader { hdr: u32 } => "corrupted message header {hdr:#010x}",
        /// A message for a host client that is not connected ("no
        /// destination client found").
        NoDestination { hdr: u32 } => "no destination client for {hdr:#010x}",
        /// An HBM message did not decode.
        Hbm(DecodeError) => "{}",
        /// An HBM message arrived in the wrong state (`-EPROTO`).
        Protocol { cmd: u8 } => "hbm command {cmd:#04x} in the wrong state",
        /// A properties response failed ("wrong status").
        Properties { me_addr: u8, status: Status } => "properties of client {me_addr} failed: {status}",
        /// The ME refused a connection.
        Connect(Status) => "connect refused: {}",
        /// The ME stopped the bus (`HOST_STOP_RES` / version mismatch).
        Stopped => "the ME stopped the host bus",
        /// The host buffer had no room for an HBM message (`-EMSGSIZE`).
        HostBufferFull => "no room in the host buffer",
        /// Consecutive resets exceeded `MEI_MAX_CONSEC_RESET`.
        ResetLimit => "reached maximal consecutive resets",
        /// The ME disconnected the client.
        Disconnected => "the ME disconnected the client",
        /// A received message was longer than the reader's buffer
        /// (`-EMSGSIZE`); it was discarded.
        MessageOverflow { len: usize } => "message overflowed the receive buffer at {len} bytes",
        /// A message carried a malformed extended header.
        BadExtHeader => "malformed extended header",
    }
}

impl From<DecodeError> for Error {
    fn from(e: DecodeError) -> Self {
        Fault::Hbm(e).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn display() {
        assert_eq!(
            Error::from(Fault::BadHeader { hdr: 0x0200_0000 }).to_string(),
            "corrupted message header 0x02000000"
        );
        assert!(
            Error::from(Unsupported::HbmVersion(Version::new(3, 0)))
                .to_string()
                .contains("3.0")
        );
        assert_eq!(
            Error::from(DecodeError::Unknown { cmd: 0x55 }).kind(),
            hw::Kind::Device
        );
    }
}
