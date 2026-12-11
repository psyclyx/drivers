//! Everything that can go wrong, as data.
//!
//! Linux hands the message layer a completion code (`IPMI_BUS_ERR` for a
//! hosed interface, `IPMI_TIMEOUT_ERR` for a BT timeout, the BMC's own code
//! otherwise). Here the same outcomes are values the caller matches on. A
//! status register reading all ones (`kcs_detect`/`bt_detect` "bogus
//! address") is [`Error::Gone`].

use crate::regs::RegLayout;
use crate::sm::StartError;
use crate::wire::CompletionCode;
use crate::wire::msg::EncodeError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// A whole transaction, beyond what the state machine's own countdowns
        /// (and their retries and resets) add up to.
        Transaction => "the transaction to complete",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// `regsize` not 1, 2 or 4, `regshift` outside the access, or
        /// `regspacing` smaller than `regsize`.
        RegLayout(RegLayout) => "register layout {:?}",
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// The request would not encode.
        Request(EncodeError) => "request does not encode: {:?}",
        /// The state machine refused to start the transaction (too short,
        /// too long, or one already in flight).
        Refused(StartError) => "transaction refused: {}",
    }
    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// Whatever answers at the registers does not run the IPMI state
        /// machine: the very first transaction left it hosed
        /// (`wait_for_msg_done`: "whatever's at the port is probably not an
        /// IPMI SMI interface", `-ENODEV`).
        NotIpmi => "no IPMI state machine answers at these registers",
    }
    /// What the BMC or the interface reported.
    pub enum Fault {
        /// The interface violated the protocol beyond the state machine's
        /// retries (`SI_SM_HOSED`; Linux returns `IPMI_BUS_ERR` to the message
        /// layer and tries again a second later). The state machine has reset
        /// itself.
        Hosed => "interface hosed (protocol violated beyond retries)",
        /// BT is `LONG_BUSY` and stayed so for the whole transaction bound
        /// (`IPMI_NODE_BUSY_ERR`).
        LongBusy => "the BMC stayed long busy",
        /// The BMC answered with a non-zero completion code.
        Completion { cmd: u8, code: CompletionCode } => "command {cmd:#04x} completed with {code}",
        /// The response names another netfn or command than the request
        /// (`ipmi_demangle_device_id`: "Strange, didn't get the response we
        /// expected").
        UnexpectedResponse { netfn: u8, cmd: u8 } => "unexpected response netfn {netfn:#04x} cmd {cmd:#04x}",
        /// A response was too short to decode (`len` bytes received).
        Malformed { len: usize } => "response too short ({len} bytes)",
        /// The state machine went idle in the middle of a transaction.
        UnexpectedIdle => "state machine idle mid-transaction",
    }
}

impl From<StartError> for Error {
    fn from(e: StartError) -> Self {
        match e {
            StartError::Busy => Fault::LongBusy.into(),
            e => Invalid::Refused(e).into(),
        }
    }
}

impl From<EncodeError> for Error {
    fn from(e: EncodeError) -> Self {
        Invalid::Request(e).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn displays_and_conversions() {
        let e: Error = StartError::Busy.into();
        assert_eq!(e, Error::Device(Fault::LongBusy));
        let e: Error = StartError::NotIdle.into();
        assert_eq!(e, Error::Invalid(Invalid::Refused(StartError::NotIdle)));
        assert!(e.to_string().contains("in progress"));
        let e: Error = Fault::Completion {
            cmd: 1,
            code: CompletionCode::NODE_BUSY,
        }
        .into();
        assert!(e.to_string().starts_with("command 0x01 completed with"));
        assert!(Error::from(Fault::Hosed).to_string().contains("hosed"));
        assert!(
            Error::from(Unsupported::NotIpmi)
                .to_string()
                .contains("IPMI")
        );
    }
}
