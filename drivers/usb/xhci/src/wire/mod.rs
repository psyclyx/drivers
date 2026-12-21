//! On-the-wire data structures: TRBs, contexts, the Event Ring Segment
//! Table and the USB chapter 9 descriptors the driver has to understand.
//!
//! Everything here is a pure encode/decode over bytes or dwords, usable
//! without the rest of the driver (a packet-capture reader or a fuzzer wants
//! just this module). Layouts cite the xHCI 1.2 specification section and
//! the Linux definition in `drivers/usb/host/xhci.h`.
//!
//! Byte order: xHCI data structures are little-endian; [`Trb`] holds the
//! four dwords already in host order and converts at the byte boundary.

pub mod context;
pub mod erst;
pub mod isoch;
pub mod td;
pub mod trb;
pub mod usb;

pub use context::{
    ContextSize, EndpointContext, EpState, EpType, HostInfo, InputControlContext, IntervalLimits,
    SlotContext, SlotState, StreamContext, StreamSizing, dci, device_context_len,
    device_context_offset, ep_index, input_context_len, input_context_offset, stream_sizing,
};
pub use erst::ErstEntry;
pub use isoch::IsochWindow;
pub use td::{
    Chunks, TRB_MAX_BUFF_SIZE, TRB_MAX_LEN, count_trbs, isoch_burst, isoch_packets,
    len_to_boundary, td_size,
};
pub use trb::{
    Command, CommandCompletionEvent, CompletionCode, DataStage, Event, EventData, Isoch, Link,
    NoOp, Normal, NormalFlags, SetupStage, StatusStage, TransferEvent, TransferTrb, TransferType,
    Trb, TrbType,
};
pub use usb::{
    ConfigDescriptor, DescriptorIter, DeviceDescriptor, EndpointDescriptor, InterfaceDescriptor,
    SetupPacket, SsEndpointCompanion, TransferKind,
};
