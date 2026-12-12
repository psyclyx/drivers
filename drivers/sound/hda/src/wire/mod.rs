//! On-the-wire data: everything the controller and the codecs exchange,
//! as pure encode/decode over integers and bytes (HDA spec 1.0a §4 and §7,
//! Linux `include/sound/hda_verbs.h`, `sound/hda/core/device.c`).
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`verb`] | the 32-bit CORB entry ([`Verb`]): codec address, node id, 12/8 or 4/16 verb/payload forms; the `AC_VERB_*` numbers |
//! | [`response`] | the 8-byte RIRB entry ([`Response`]): response, codec address, unsolicited flag and the unsolicited tag/subtag layout |
//! | [`params`] | codec parameter decoders (`AC_PAR_*`): node counts, function type, widget/pin/amp/PCM/power/processing/GPIO/knob caps, connection list length |
//! | [`pincfg`] | the pin default configuration ([`PinConfig`]): device, location, connectivity, color, sequence/association |
//! | [`ctl`] | control verb payloads: amp gain/mute, pin widget control, EAPD/BTL, power state, converter stream/channel, pin sense, unsolicited enable, connection list entries |
//!
//! Nothing here touches hardware; a packet-capture reader or a fuzzer can
//! use it alone. Every encoder has a decoder and the two are
//! property-tested and Kani-proved to round-trip (`src/proofs.rs`).
//!
//! The 16-byte buffer descriptor ([`BdlEntry`]) and the stream format word
//! ([`StreamFormat`]: rate base/multiplier/divisor, bits, channels, as
//! `snd_hdac_stream_format` computes it) are the HD Audio specification's
//! shared codecs, defined in `hda-spec` (`spec/hda`) and re-exported here.

pub mod ctl;
pub mod params;
pub mod pincfg;
pub mod response;
pub mod verb;

pub use ctl::{
    AmpGet, AmpSet, AmpValue, ConnEntry, ConnListForm, ConvStream, EapdBtl, PinCtl, PinSense,
    PowerState, PowerStateStatus, UnsolEnable,
};
pub use hda_spec::bdl::{BDL_ALIGN, BDL_ENTRY_SIZE, BdlEntry};
pub use hda_spec::format::{RateEntry, StreamFormat};
pub use params::{
    AfgCaps, AmpCaps, ConnListLen, FunctionGroup, FunctionType, GpioCaps, NodeCount, PcmCaps,
    PinCaps, PowerStateCaps, ProcCaps, StreamCaps, VolKnobCaps, WidgetCaps, WidgetType,
};
pub use pincfg::{InputPinAttr, JackColor, JackConnType, JackDevice, PinConfig, PortConnectivity};
pub use response::{RESPONSE_SIZE, Response, UnsolResponse};
pub use verb::{Verb, VerbForm};
