//! Local, transport, authentication and topology outcomes.
use crate::wire::{Command, Operation};
use dp::hdcp::Status;
hw::errors! {
    /// Bounded operations and secondary cleanup faults.
    pub enum Wait {
        /// Space for a complete trusted command.
        Send=>"HDCP Trusty request",
        /// Matching service response.
        Reply=>"HDCP Trusty reply",
        /// Authentication response available.
        Hash=>"HDCP H prime",
        /// Receiver pairing information available.
        Pair=>"HDCP pairing",
        /// HDCP 2 repeater ready.
        Receivers=>"HDCP receiver list",
        /// HDCP 1 repeater ready.
        Selectors=>"HDCP selector FIFO",
        /// Disable the session after a failed check.
        Release=>"HDCP teardown",
    }
    /// Invalid local request.
    pub enum Invalid {
        /// An operation or cancelled transaction is still active.
        State=>"HDCP state",
        /// Waits or retries cannot make progress.
        Timing=>"HDCP timing",
    }
    /// Unsupported sink or request.
    pub enum Unsupported {
        /// No acceptable protocol under the effective policy.
        Version=>"HDCP version",
        /// Unrecognized trusted demand level.
        Demand(u32)=>"HDCP demand {}",
    }
    /// Rejected or interrupted authentication.
    pub enum Fault {
        /// The packet endpoint failed.
        Port(hw::Kind)=>"HDCP service transport {:?}",
        /// No more requests on this service connection.
        Channel=>"HDCP channel requires rebinding",
        /// Wrong response shape, status metadata or command.
        Reply(Command)=>"HDCP reply to {:?}",
        /// The trusted application rejected the operation.
        Status{command:Command,status:u32}=>"HDCP {command:?} status {status:#x}",
        /// Unexpected output fields from the secure service.
        Output(Operation)=>"HDCP service output {:?}",
        /// Encryption readback disagrees with the requested mode.
        Cipher{wanted:u32,got:u32}=>"HDCP cipher expected {wanted}, received {got}",
        /// Error at a DPCD window, preserving the completed prefix.
        Aux{address:u32,confirmed:usize,kind:hw::Kind}=>"HDCP AUX {address:#x} + {confirmed} {kind:?}",
        /// Receiver capability changed during the exchange.
        Changed=>"HDCP receiver changed",
        /// Invalid selector bit count.
        Selector=>"malformed HDCP selector",
        /// Repeater declared an unsupported topology.
        Topology(u16)=>"HDCP repeater topology {:#x}",
        /// Unexpected status or explicit revocation of link integrity.
        Sink(Status)=>"HDCP receiver status {:?}",
        /// No authentication attempts remain on this physical connection.
        Attempts=>"HDCP connection retries exhausted",
    }
}
