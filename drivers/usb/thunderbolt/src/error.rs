//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed: a register of the NHI, a router's answer on the
//! control channel, a router or adapter bit), `Gone` (an NHI register read
//! all ones: the controller left the bus), `Invalid`, `Unsupported` and
//! `Device` (a [`Fault`] the hardware reported: an error packet, a failed
//! router operation, a firmware mailbox error).
//!
//! Linux reports control-channel failures as errnos chosen in
//! `tb_cfg_get_error()`: `-ENODEV` for an adapter with no configuration
//! space, `-EACCES` for a locked adapter, `-ENOTCONN` for an unplugged
//! one, `-EIO` otherwise. Here each is [`Fault::Config`] with the code the
//! router sent ([`CfgError`]), so the caller can tell them apart the same
//! way.

use crate::wire::Route;
use crate::wire::ctl::{CfgError, FrameError, PkgType};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `REG_RESET.HRR` to clear after a host router reset (`nhi_reset()`).
        HostReset => "the host router reset to finish (REG_RESET.HRR)",
        /// The firmware to clear `REG_INMAIL_CMD.OP_REQUEST` (`nhi_mailbox_cmd()`).
        Mailbox { cmd: u8 } => "firmware mailbox command {cmd:#x} to complete",
        /// `VS_CAP_9.FW_READY` after forcing power (`icl_nhi_force_power()`).
        FwReady => "the NHI firmware to report ready (VS_CAP_9)",
        /// `VS_CAP_18.DONE` (`icl_nhi_lc_mailbox_cmd_complete()`).
        LcMailbox => "the link controller mailbox (VS_CAP_18)",
        /// A router's answer on the control channel (`tb_cfg_request_sync()`).
        Response { route: Route } => "router {route} to answer on the control channel",
        /// A free control-channel TX descriptor (the NHI not consuming frames).
        TxSlot => "a free control-channel transmit descriptor",
        /// `ROUTER_CS_6.RR` after `ROUTER_CS_5` (`usb4_switch_setup()`).
        RouterReady { route: Route } => "router {route} to set ROUTER_CS_6.RR",
        /// `ROUTER_CS_6.CR` after `ROUTER_CS_5.CV` (`usb4_switch_configuration_valid()`).
        ConfigReady { route: Route } => "router {route} to set ROUTER_CS_6.CR",
        /// `ROUTER_CS_26.OV` to clear (`usb4_native_switch_op()`).
        RouterOp { route: Route, opcode: u16 } => "router {route} to finish operation {opcode:#x}",
        /// A lane adapter's link to come up (`tb_wait_for_port()`).
        PortUp { route: Route, port: u8 } => "adapter {route}:{port} link to come up",
        /// A path-table entry to drain (`Hop.pending` clear, `__tb_path_deactivate_hop()`).
        HopDrain { route: Route, port: u8, hop: u16 } => "hop {hop} of {route}:{port} to drain",
        /// `ADP_USB3_CS_1.HCA` to follow `CMR` (`usb4_usb3_port_cm_request()`).
        Usb3Ack { route: Route, port: u8 } => "USB3 adapter {route}:{port} to acknowledge the CM request",
        /// A PCIe adapter's LTSSM to reach Detect (`tb_pci_port_ltssm_state_detect()`).
        Ltssm { route: Route, port: u8 } => "PCIe adapter {route}:{port} LTSSM to reach Detect",
        /// A downstream-port reset's pulse (`usb4_port_reset()`), whose
        /// failure Linux ignores while resetting the host router.
        PortReset { port: u8 } => "downstream port reset of host adapter {port}",
        /// Clearing a protocol adapter's path during a host router reset
        /// (`tb_switch_reset_host()`).
        ClearPath { port: u8 } => "clearing the paths of host adapter {port}",
        /// Tearing down a tunnel whose far end may be gone (`tb_tunnel_deactivate()`).
        Teardown { route: Route, port: u8 } => "tunnel teardown at {route}:{port}",
        /// Acknowledging a plug event or notification (`tb_cfg_ack_plug()`).
        Ack { route: Route } => "an acknowledgement to router {route}",
        /// Enumerating a router behind a plug event (`tb_scan_port()`, whose
        /// failures Linux logs and skips).
        Enumerate { route: Route } => "enumerating the router at {route}",
        /// A tunnel Linux sets up as a side effect and only warns about
        /// (`tb_tunnel_usb3()` from `tb_scan_port()`).
        Tunnel { route: Route } => "a tunnel to the router at {route}",
        /// The buffer allocation router operation (`tb_switch_credits_init()`:
        /// "using defaults").
        Credits { route: Route } => "the buffer allocation of router {route}",
        /// Configuring a USB4 link (`tb_switch_configure_link()`).
        ConfigureLink { route: Route } => "configuring the link of router {route}",
        /// A lane adapter's link to reach a width (`tb_port_wait_for_link_width()`),
        /// or lane bonding as a whole, which Linux only warns about.
        LinkWidth { route: Route, port: u8 } => "the link at {route}:{port} to change width",
        /// The TMU of a router (`tb_enable_tmu()`: "failed to enable TMU").
        Tmu { route: Route } => "the time management unit of router {route}",
        /// The post-time handshake of a new router's TMU (`tb_switch_tmu_post_time()`).
        PostTime { route: Route } => "router {route} to take the grandmaster time",
        /// The DP OUT connection-manager handshake (`tb_dp_cm_handshake()`).
        DpHandshake { route: Route, port: u8 } => "DP adapter {route}:{port} to finish the CM handshake",
        /// `ADP_DP_CS_8.DR` to clear after an allocation (`usb4_dp_port_wait_and_clear_cm_ack()`).
        DpCmAck { route: Route, port: u8 } => "DP IN {route}:{port} to clear its bandwidth request",
        /// The graphics driver to finish reading the DPRX capabilities
        /// (`DP_COMMON_CAP.DPRX_DONE`, `tb_dp_dprx_work()`).
        Dprx { route: Route, port: u8 } => "DP IN {route}:{port} to complete the DPRX capability read",
        /// A DisplayPort tunnel Linux sets up or adjusts as a side effect and
        /// only warns about (`tb_tunnel_dp()`, `tb_handle_dp_bandwidth_request()`).
        DpTunnel { route: Route, port: u8 } => "a DisplayPort tunnel from {route}:{port}",
        /// Releasing or reclaiming USB3 bandwidth (`tb_reclaim_usb3_bandwidth()`).
        Usb3Bandwidth { route: Route } => "USB3 bandwidth of the tunnel to {route}",
        /// `ROUTER_CS_6.SLPR` after `ROUTER_CS_5.SLP` (`usb4_switch_set_sleep()`).
        SleepReady { route: Route } => "router {route} to set ROUTER_CS_6.SLPR",
        /// Putting a router to sleep (`tb_switch_suspend()`, whose result is ignored).
        Sleep { route: Route } => "putting router {route} to sleep",
        /// A write to a Titan Ridge PCIe bridge (`tb_switch_pcie_bridge_write()`).
        PcieBridge { route: Route } => "router {route} to finish a PCIe bridge write",
        /// Enabling PCIe L1 or the internal xHCI after a PCIe tunnel
        /// (`tb_switch_pcie_l1_enable()`, `tb_switch_xhci_connect()`).
        Xhci { route: Route } => "the PCIe L1 or xHCI connect of router {route}",
        /// Unconfiguring the link of a router that left (`tb_switch_unconfigure_link()`).
        UnconfigureLink { route: Route } => "unconfiguring the link to router {route}",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as required.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A ring size outside `2..=4096`.
        RingSize(u32) => "ring size {} outside 2..=4096",
        /// A HopID this NHI cannot use for a ring (`nhi_alloc_hop()`'s "invalid hop").
        Hop(u16) => "invalid ring hop {}",
        /// A ring for this hop and direction is already running (`-EBUSY`).
        HopBusy(u16) => "ring hop {} already in use",
        /// A frame longer than the ring's frame size.
        FrameTooLong(usize) => "frame of {} bytes exceeds the ring frame size",
        /// A configuration access of zero or more than 60 dwords, or past the space.
        Length(usize) => "configuration access of {} dwords",
        /// A route deeper than a control packet can carry.
        Route => "route does not fit a control packet",
        /// A packet the control channel cannot encode.
        Packet => "control packet does not encode",
        /// The controller is not in a state that allows the operation.
        State => "operation not allowed in the current state",
        /// No router with this id in the topology.
        Router(u8) => "no router {} in the topology",
        /// No adapter with this number on the router.
        Port { route: Route, port: u8 } => "no adapter {route}:{port}",
        /// An adapter of the wrong type for the operation.
        AdapterType { route: Route, port: u8 } => "adapter {route}:{port} has the wrong type",
        /// The topology table is full (the caller's `R`).
        TopologyFull => "no free router slot in the topology",
        /// The tunnel table is full (the caller's `T`).
        TunnelsFull => "no free tunnel slot",
        /// No path between the two adapters (`tb_path_alloc()` returning NULL).
        NoPath => "the adapters are not connected by a path",
        /// No free HopID on an adapter (`ida_alloc_range()` failing).
        NoHopId { route: Route, port: u8 } => "no free HopID on {route}:{port}",
        /// Every DP bandwidth group is in use (`tb_attach_bandwidth_group()`).
        NoBandwidthGroup => "no free DisplayPort bandwidth group",
        /// No DP IN/DP OUT pair to tunnel between.
        NoDpPair => "no free DP IN and DP OUT adapter pair",
    }

    /// Hardware this driver does not handle.
    pub enum Unsupported {
        /// A Thunderbolt 1-3 router where the operation needs USB4.
        NotUsb4 { route: Route } => "router {route} is not a USB4 router",
        /// A router with more adapters than the caller's `P`.
        TooManyPorts { max: u8 } => "router has {max} adapters, more than the table holds",
        /// The router said `ROUTER_CS_26.ONS` (`-EOPNOTSUPP`).
        RouterOp { route: Route, opcode: u16 } => "router {route} does not support operation {opcode:#x}",
        /// A router deeper than the domain allows (`-EADDRNOTAVAIL`).
        Depth(u8) => "router depth {} exceeds the maximum",
        /// The NHI is in firmware connection-manager mode.
        FirmwareCm => "the NHI is run by its firmware connection manager",
        /// Lane bonding is not possible on this link (`-EOPNOTSUPP`).
        LaneBonding { route: Route } => "the link to router {route} cannot be bonded",
        /// The router has no link controller for the operation (`-EINVAL`).
        LinkController { route: Route } => "router {route} has no usable link controller",
        /// Bandwidth allocation mode needs a USB4 DP IN adapter (`-EOPNOTSUPP`).
        NotUsb4DpIn { route: Route, port: u8 } => "{route}:{port} is not a USB4 DP IN adapter",
    }

    /// What the hardware reported.
    pub enum Fault {
        /// A router answered a request with an error packet (`tb_cfg_get_error()`).
        Config { route: Route, port: u8, error: CfgError } => "router {route} adapter {port}: {error:?}",
        /// A router's answer was malformed (`check_header()`, `check_config_address()`: `-EIO`).
        Malformed { route: Route } => "malformed answer from router {route}",
        /// A router operation completed with a non-zero status.
        RouterOp { route: Route, opcode: u16, status: u8 } => "router {route} operation {opcode:#x} failed with status {status:#x}",
        /// The firmware mailbox reported `REG_INMAIL_ERROR` (`-EIO`).
        Mailbox { cmd: u8 } => "firmware mailbox command {cmd:#x} failed",
        /// Not enough credits for a PCIe path (`-ENOSPC`).
        NoCredits { route: Route, port: u8 } => "not enough buffer credits on {route}:{port}",
        /// The DP IN resource is taken (`-EBUSY`).
        DpResourceBusy { route: Route, port: u8 } => "the DP resource of {route}:{port} is in use",
        /// Not enough link bandwidth for a DisplayPort stream (`-ENOSR`, `-ENOBUFS`).
        NoBandwidth { route: Route, port: u8 } => "not enough bandwidth for DP IN {route}:{port}",
        /// A PCIe bridge write timed out inside the router (`TB_PLUG_EVENTS_PCIE_CMD_TIMEOUT`).
        PcieBridge { route: Route } => "router {route} PCIe bridge write timed out",
        /// A received frame was dropped.
        Frame(FrameError) => "control frame dropped: {:?}",
        /// A frame of a type the control channel does not handle.
        Unexpected(PkgType) => "unexpected control frame {:?}",
    }
}

impl From<hw::RingError> for Invalid {
    fn from(e: hw::RingError) -> Self {
        match e {
            hw::RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            hw::RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

/// Is `e` a router-reported "this adapter has no configuration space"
/// (Linux maps `TB_CFG_ERROR_INVALID_CONFIG_SPACE` on adapter space to
/// `-ENODEV`, and `tb_init_port()` then marks the adapter disabled)?
#[must_use]
pub fn is_no_config_space(e: &Error) -> bool {
    matches!(
        e,
        Error::Device(Fault::Config {
            error: CfgError::InvalidConfigSpace,
            ..
        })
    )
}

/// Is `e` the far end being gone: a router reporting an unplugged
/// adapter (`-ENOTCONN`), no answer at all, or no such adapter? A
/// teardown toward an unplugged router ends this way.
#[must_use]
pub fn is_unreachable(e: &Error) -> bool {
    matches!(
        e,
        Error::Timeout { .. }
            | Error::Device(Fault::Config {
                error: CfgError::PortNotConnected
                    | CfgError::NoSuchPort
                    | CfgError::InvalidConfigSpace,
                ..
            })
    )
}
