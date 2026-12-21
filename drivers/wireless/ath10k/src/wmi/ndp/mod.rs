//! In-band, initiator-side NAN data paths on a NAN data interface.
//!
//! Start one NDI with a self peer. After the host approves the peer in
//! a discovery match, use [`super::Management::initiate`]. Local firmware
//! accepts or rejects the request first. An indication identifies the
//! data peer to create with PEER_CREATE. Only a positive peer confirmation
//! and an HTT mapping together enable traffic. End the path and delete the
//! peer before releasing that NDI. Discovery session expiry does not
//! terminate a data path.
//!
//! linux: qca-wifi-host-cmn/wmi/src/wmi_unified_nan_tlv.c
//! nan_ndp_initiator_req_tlv and nan_ndp_end_req_tlv, qcacld-3.0
//! components/nan/core/src/nan_main.c nan_handle_ndp_ind,
//! nan_handle_confirm and nan_handle_end_ind.

mod event;
pub use event::{Decision, End, Ends, Event};

use crate::{
    Result,
    ctrl::Session,
    wmi::{
        Command, address,
        ids::{cmd, tag},
        nan,
        peer::Peer,
    },
};
use eth::MacAddr;
use qca_fw::wmi::tag::{ARRAY_BYTE, ARRAY_FIXED_STRUCT};

/// The exact in-band match authorized by the host. Check the discovery
/// event against the intended service and peer before granting approval.
/// An open data path provides no peer authentication or encryption.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    /// Active subscription handle.
    pub subscription: u8,
    /// Match identifier supplied by the discovery engine.
    pub instance: u32,
    /// Agreed peer discovery address.
    pub discovery: MacAddr,
}

impl Target {
    pub(super) const fn session(self) -> nan::Session {
        nan::Session {
            kind: nan::Kind::Subscribe,
            id: self.subscription,
        }
    }
}

/// Local and remote identities of a single negotiated data path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Path {
    /// Firmware-assigned data path ID.
    pub instance: u32,
    /// Discovery identity accepted by the host.
    pub target: Target,
    /// Data peer reported in the initiator indication.
    pub peer: Option<Peer>,
    /// Remote endpoint accepted this data path.
    pub confirmed: bool,
    /// Explicit teardown is pending. No more data may be submitted.
    pub ending: bool,
}

/// A single-use command scoped to a management generation, transaction
/// and, for an initiator request, the approved recent match. The
/// management owner rechecks these at publication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control {
    pub(super) owner: Session,
    pub(super) transaction: u16,
    pub(super) vdev: u8,
    pub(super) action: Action,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Action {
    Initiate(Target, u64),
    End(u32),
}

impl Control {
    pub(super) fn encode(self, out: &mut [u8]) -> Result<usize> {
        let transaction = u32::from(self.transaction);
        match self.action {
            Action::Initiate(target, _) => {
                let [lo, hi] = address(target.discovery);
                let mut w = Command::new(out, cmd::NDP_INITIATOR)?;
                // Firmware selects the channel. No QoS override,
                // app payload, secret material or out-of-band service.
                w.words(
                    tag::NDP_INITIATOR,
                    &[
                        u32::from(self.vdev),
                        transaction,
                        target.instance,
                        lo,
                        hi,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                    ],
                )?;
                w.words(tag::CHANNEL, &[0; 6])?;
                for _ in 0..5 {
                    w.bytes(ARRAY_BYTE, &[])?;
                }
                Ok(w.finish())
            }
            Action::End(instance) => {
                let mut w = Command::new(out, cmd::NDP_END)?;
                w.words(tag::NDP_END, &[transaction])?;
                // The legacy implementation sets ARRAY_FIXED_STRUC on
                // the inner entry and leaves vdev_id_valid clear.
                w.array(16)?.words(ARRAY_FIXED_STRUCT, &[instance, 0, 0])?;
                Ok(w.finish())
            }
        }
    }
}
