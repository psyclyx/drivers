//! Outcomes of an exchange.
use crate::{Message, Method};
hw::errors! {
    /// What a deadline was for.
    pub enum Wait {
        /// Response to the master key.
        Hash=>"HDCP H prime",
        /// Pairing information of the sink.
        Pairing=>"HDCP pairing information",
        /// Receiver list of a repeater.
        Receivers=>"HDCP receiver list",
        /// A message has to cross the AUX channel in this time.
        Transfer=>"HDCP message transfer",
        /// Release of the trusted application after a failure.
        Release=>"HDCP release",
    }
    /// Misuse by the caller.
    pub enum Invalid {
        /// Not possible in this state.
        State=>"HDCP state",
        /// A poll interval or a repetition limit is zero.
        Timing=>"HDCP timing",
    }
    /// Beyond this driver.
    pub enum Unsupported {
        /// The application speaks another interface version.
        Version(u32)=>"HDCP application version {:#x}",
    }
    /// Refused or broken exchange.
    pub enum Fault {
        /// The object transport failed.
        Transport(hw::Kind)=>"HDCP application transport {:?}",
        /// The application refused a method.
        Status{method:Method,status:i32}=>"HDCP {method:?} status {status}",
        /// The application returned another number of bytes.
        Size{method:Method,len:usize}=>"HDCP {method:?} returned {len} bytes",
        /// The application answered with this message at the wrong time.
        /// Zero is no message.
        Reply{after:Message,id:u8}=>"HDCP message {id} after {after:?}",
        /// The application returned less than the message needs.
        Short{message:Message,len:usize}=>"HDCP {message:?} with {len} bytes",
        /// A stream list without streams or beyond the buffer.
        Streams(u16)=>"HDCP list of {} streams",
        /// The sink rejected the authentication with this status.
        Sink(u8)=>"HDCP receiver status {:#x}",
        /// The application repeated a step too often.
        Rounds=>"HDCP repetitions exhausted",
        /// AUX failure at an address after some bytes.
        Aux{address:u32,confirmed:usize,kind:hw::Kind}=>"HDCP AUX {address:#x} + {confirmed} {kind:?}",
    }
}
