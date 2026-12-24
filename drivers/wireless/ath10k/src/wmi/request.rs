//! Composition of WMI encoders for the serialized owner.
use super::{
    channel::{self, Channel, Domain},
    checked_vdev,
    ids::{cmd, tag},
    peer::{Association, Key, Kind, Peer},
    scan::{Id, Scan},
    setting::Setting,
    single,
    vdev::{Access, Interface, Start, Template, Up},
    wake::{self, NetworkList, Pattern, Triggers},
};
use crate::{Result, htt::Format};

/// A control request. Long-lived host state contains only the fields
/// needed to correlate the response. Borrowed payloads are copied at
/// submission and include no internal pointers.
#[derive(Clone, Copy)]
pub enum Request<'a> {
    /// Wi-Fi Aware service discovery. Use [`super::nan::Discovery::request`].
    Nan(u16, super::nan::Operation<'a>),
    /// A live match or an allocated path authorized by the management owner.
    Path(super::ndp::Control),
    /// Serialized barrier with a caller-selected token.
    Echo(u32),
    /// Host-managed station roaming.
    Roam(u8, super::roam::Operation<'a>),
    /// Regulatory updates, country discovery and coexistence.
    Regulatory(super::regulatory::Operation<'a>),
    /// Select the effective domain.
    Domain(Domain),
    /// Replace the scan channel list.
    Channels(&'a [Channel]),
    /// Start an asynchronous scan.
    Scan(Scan<'a>),
    /// Stop a particular scan.
    Cancel(Id),
    /// Allocate a virtual interface.
    Create(Interface),
    /// Configure the BSS channel.
    Start(Start<'a>),
    /// Retune a started BSS.
    Restart(Start<'a>),
    /// Activate a BSS.
    Up(Up),
    /// Deactivate a BSS.
    Down(u8),
    /// Release the current channel.
    Stop(u8),
    /// Destroy a virtual interface.
    Delete(u8),
    /// Install an AP template.
    Template(Template<'a>),
    /// Set all four WMM categories.
    Wmm(u8, &'a [Access; 4]),
    /// Allocate a peer and wait for its HTT map.
    Add(Peer, Kind),
    /// Flush selected traffic IDs.
    Flush(Peer, u32),
    /// Delete a peer and wait for unmap.
    Remove(Peer),
    /// Set association and rate capabilities.
    Associate(Association<'a>),
    /// Install a hardware data key.
    Key(Key<'a>),
    /// Change a named setting.
    Set(Setting),
    /// Enable or disable a wake trigger.
    Wake(u8, Triggers, bool),
    /// Program a wake bitmap.
    Pattern(Pattern<'a>),
    /// Remove a wake bitmap.
    RemovePattern(u8, u8),
    /// Start preferred-network offload.
    Networks(NetworkList<'a>),
    /// Stop preferred-network offload.
    StopNetworks(u8),
    /// Station/AP power and filtering service.
    Offload(u8, super::offload::Operation<'a>),
    /// Enable or disable IPA RX data steering for a running vdev.
    /// Pass the interface used for Create and the requested state.
    Ipa(Interface, bool),
    /// Set up, trigger or stop an on-channel spectral measurement.
    Spectral(u8, super::spectral::Operation),
    /// Request asynchronous WMI statistics pages.
    Statistics(super::stats::Query),
    /// Ask which of the last beacons a station received.
    Reception(u8),
    /// Request detailed asynchronous peer activity pages.
    PeerActivity(super::stats::PeerQuery),
    /// Select packet-log records on the HTC log endpoint.
    PacketLog(super::diag::PacketLog),
    /// Select packet-log records on firmware using the HTT route.
    HttLog(super::diag::PacketLog),
    /// Change diagnostic subscriptions.
    Subscribe(&'a [(super::diag::Topic, bool)]),
    /// Request an asynchronous temperature report.
    Temperature,
}
impl Request<'_> {
    /// Encode one request without submitting it. Use the receive format
    /// selected in INIT to translate wake filters. Clear scratch storage
    /// after any command carrying key material.
    pub fn encode(self, out: &mut [u8], format: Format) -> Result<usize> {
        match self {
            Self::Nan(transaction, op) => op.encode(out, transaction),
            Self::Path(op) => op.encode(out),
            Self::Spectral(i, op) => op.encode(out, i),
            Self::Statistics(q) => q.encode(out),
            Self::PeerActivity(q) => q.encode(out),
            Self::Reception(i) => single(
                out,
                cmd::VDEV_GET_BCN_RECEPTION_STATS,
                tag::GET_BCN_RECV_STATS,
                &[checked_vdev(i)?],
            ),
            Self::PacketLog(log) | Self::HttLog(log) => log.encode(out),
            Self::Subscribe(changes) => super::diag::subscribe(out, changes),
            Self::Offload(id, op) => op.encode(out, id),
            Self::Echo(v) => single(out, cmd::ECHO, tag::ECHO_CMD, &[v]),
            Self::Roam(id, op) => op.encode(out, id),
            Self::Regulatory(op) => op.encode(out),
            Self::Domain(v) => v.encode(out),
            Self::Channels(v) => channel::list(out, v),
            Self::Scan(v) => v.encode(out),
            Self::Cancel(v) => v.stop(out),
            Self::Create(v) => v.create(out),
            Self::Start(v) => v.encode(out, false),
            Self::Restart(v) => v.encode(out, true),
            Self::Up(v) => v.encode(out),
            Self::Down(i) => single(out, cmd::VDEV_DOWN, tag::VDEV_DOWN_CMD, &[checked_vdev(i)?]),
            Self::Stop(i) => single(out, cmd::VDEV_STOP, tag::VDEV_STOP_CMD, &[checked_vdev(i)?]),
            Self::Delete(i) => single(
                out,
                cmd::VDEV_DELETE,
                tag::VDEV_DELETE_CMD,
                &[checked_vdev(i)?],
            ),
            Self::Template(v) => v.encode(out),
            Self::Wmm(i, v) => Access::encode(v, i, out),
            Self::Add(v, k) => v.create(out, k),
            Self::Flush(v, tids) => v.flush(out, tids),
            Self::Remove(v) => v.delete(out),
            Self::Associate(v) => v.encode(out),
            Self::Key(v) => v.encode(out),
            Self::Set(v) => v.encode(out),
            Self::Wake(i, v, enable) => v.encode(out, i, enable),
            Self::Pattern(v) => v.encode(out, format),
            Self::RemovePattern(i, slot) => wake::remove(out, i, slot),
            Self::Networks(v) => v.encode(out),
            Self::StopNetworks(i) => wake::stop_networks(out, i),
            // linux: wmi_unified_tlv.c send_ipa_offload_control_cmd_tlv.
            Self::Ipa(i, enable) => single(
                out,
                cmd::IPA_OFFLOAD,
                tag::IPA_OFFLOAD_CMD,
                &[
                    u32::from(!i.role.ap()),
                    checked_vdev(i.id)?,
                    u32::from(enable),
                ],
            ),
            Self::Temperature => single(
                out,
                cmd::PDEV_GET_TEMPERATURE,
                tag::PDEV_GET_TEMPERATURE_CMD,
                &[0],
            ),
        }
    }
}
