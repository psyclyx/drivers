//! On-the-wire data: the control queue descriptor and the command
//! buffers, the DDP package, the packed queue contexts and the LAN
//! descriptors. Pure encode/decode over bytes, usable without the driver
//! (a firmware model, a trace decoder or a fuzzer wants these alone).

pub mod aq;
pub mod caps;
pub mod ctx;
pub mod ddp;
pub mod desc;
pub mod link;
pub mod nvm;
pub mod phy;
pub mod rss;
pub mod sched;
pub mod txq;
pub mod vlan;
pub mod vsi;
