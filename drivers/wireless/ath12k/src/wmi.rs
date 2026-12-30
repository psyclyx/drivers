//! Commands of this firmware beyond those of `ath10k`'s. Some of the older
//! ones have more words at the end of a TLV, or more TLVs after the last. The
//! functions with a length take a finished command in `out` and return its
//! new length; the others write a whole one.
use qca_fw::wmi::{CMD_HDR_LEN, TLV_HDR_LEN, WmiError, Writer, tlv_header};

/// `WMI_TAG_ARRAY_STRUCT`.
const ARRAY_STRUCT: u16 = 0x12;
/// `WMI_VDEV_MBSSID_FLAGS_NON_MBSSID_AP`.
const NON_MBSSID_AP: u32 = 1;

/// More words at the end of the first TLV.
fn lengthen<const N: usize>(out: &mut [u8], n: usize, more: [u32; N]) -> Result<usize, WmiError> {
    let have = out.len();
    let all = out.get(..n).ok_or(WmiError::NoRoom { need: n, have })?;
    let at = CMD_HDR_LEN;
    let head = all.get(at..).and_then(|b| b.first_chunk());
    let head = u32::from_le_bytes(*head.ok_or(WmiError::ShortTlv { at })?);
    let (tag, len) = ((head >> 16) as u16, head as u16);
    let end = at + TLV_HDR_LEN + usize::from(len);
    let add = N * 4;
    if end > n {
        return Err(WmiError::TlvOverrun { tag, at, len });
    }
    let longer = u16::try_from(usize::from(len) + add);
    let longer = longer.map_err(|_| WmiError::TooLong(usize::from(len) + add))?;
    if n + add > have {
        return Err(WmiError::NoRoom {
            need: n + add,
            have,
        });
    }
    out.copy_within(end..n, end + add);
    for (to, w) in out[end..end + add]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(more)
    {
        *to = w.to_le_bytes();
    }
    out[at..at + TLV_HDR_LEN].copy_from_slice(&tlv_header(tag, longer));
    Ok(n + add)
}
/// Another TLV after the last: a list of structures.
fn list<const N: usize>(
    out: &mut [u8],
    n: usize,
    tag: u16,
    items: &[[u32; N]],
) -> Result<usize, WmiError> {
    let have = out.len();
    let rest = out.get_mut(n..).ok_or(WmiError::NoRoom { need: n, have })?;
    let mut outer = Writer::array(rest);
    let value = outer.reserve(ARRAY_STRUCT, items.len() * (TLV_HDR_LEN + N * 4))?;
    let len = value.len();
    let mut w = Writer::array(value);
    for item in items {
        w.words(tag, item)?;
    }
    Ok(n + TLV_HDR_LEN + len)
}
fn command(out: &mut [u8], id: u32, tag: u16, words: &[u32]) -> Result<usize, WmiError> {
    let mut w = Writer::command(out, id)?;
    w.words(tag, words)?;
    Ok(w.finish())
}

/// `WMI_VDEV_CREATE_CMDID`: two streams each way on both bands, and no other
/// link. linux: `ath12k_wmi_vdev_create()`.
pub fn vdev_create(out: &mut [u8], n: usize) -> Result<usize, WmiError> {
    const TXRX_STREAMS: u16 = 0x19b;
    let n = lengthen(out, n, [2, 0, NON_MBSSID_AP, 0, 1, 0])?;
    list(out, n, TXRX_STREAMS, &[[0, 2, 2], [1, 2, 2]])
}
/// `WMI_PEER_CREATE_CMDID` of a peer with one link.
/// linux: `ath12k_wmi_send_peer_create_cmd()`.
pub fn peer_create(out: &mut [u8], n: usize) -> Result<usize, WmiError> {
    const MLO_PEER_CREATE_PARAMS: u16 = 0x3d5;
    list(out, n, MLO_PEER_CREATE_PARAMS, &[[0]])
}
/// `WMI_VDEV_START_REQUEST_CMDID`, with LDPC. linux: `ath12k_wmi_vdev_start()`.
pub fn vdev_start(out: &mut [u8], n: usize) -> Result<usize, WmiError> {
    /// `WMI_VDEV_START_LDPC_RX_ENABLED`, in the word `flags`.
    const LDPC: u8 = 1 << 3;
    const FLAGS: usize = CMD_HDR_LEN + TLV_HDR_LEN + 16;
    let n = lengthen(out, n, [2, 2, 0, 0, 0, 0, NON_MBSSID_AP, 0, 0, 0])?;
    // The words are at least those that were added.
    out[FLAGS] |= LDPC;
    Ok(n)
}
/// `WMI_SCAN_CHAN_LIST_CMDID`. linux: `ath12k_wmi_send_scan_chan_list_cmd()`.
pub fn scan_chan_list(out: &mut [u8], n: usize) -> Result<usize, WmiError> {
    lengthen(out, n, [0, 0])
}
/// `WMI_PEER_ASSOC_CMDID`. `sm_power_save_off` if the peer may send several
/// streams at any time. linux: `ath12k_wmi_send_peer_assoc_cmd()`,
/// `ath12k_peer_assoc_h_smps()`.
pub fn peer_assoc(out: &mut [u8], n: usize, sm_power_save_off: bool) -> Result<usize, WmiError> {
    /// `WMI_PEER_SPATIAL_MUX`, in the word `peer_flags`.
    const SPATIAL_MUX: u32 = 1 << 21;
    const FLAGS: usize = CMD_HDR_LEN + TLV_HDR_LEN + 5 * 4;
    let need = n.saturating_add(4 * TLV_HDR_LEN).max(FLAGS + 4);
    let have = out.len();
    if need > have || n < FLAGS + 4 {
        return Err(WmiError::NoRoom { need, have });
    }
    if sm_power_save_off {
        out[FLAGS + 2] |= (SPATIAL_MUX >> 16) as u8;
    }
    // HE, EHT and multi-link parameters: none.
    let none = tlv_header(ARRAY_STRUCT, 0);
    for to in out[n..n + 4 * TLV_HDR_LEN].as_chunks_mut::<4>().0 {
        *to = none;
    }
    Ok(n + 4 * TLV_HDR_LEN)
}

/// `WMI_PDEV_SET_HW_MODE_CMDID`: one radio for each band
/// (`WMI_HOST_HW_MODE_DBS`). linux: `ath12k_wmi_set_hw_mode()`.
pub fn set_hw_mode_dbs(out: &mut [u8]) -> Result<usize, WmiError> {
    const SOC: u32 = 0xff;
    command(out, 0x401e, 0x203, &[SOC, 1, 0])
}
/// `WMI_PDEV_SET_PARAM_CMDID`. linux: `ath12k_wmi_pdev_set_param()`.
pub fn pdev_set_param(out: &mut [u8], param: u32, value: u32) -> Result<usize, WmiError> {
    command(out, 0x4003, 0x52, &[0, param, value])
}
/// Radio parameters (`enum wmi_tlv_pdev_param`).
pub mod pdev_param {
    /// `WMI_PDEV_PARAM_TX_CHAIN_MASK`.
    pub const TX_CHAIN_MASK: u32 = 1;
    /// `WMI_PDEV_PARAM_RX_CHAIN_MASK`.
    pub const RX_CHAIN_MASK: u32 = 2;
    /// `WMI_PDEV_PARAM_TXPOWER_LIMIT2G`, in half dBm.
    pub const TXPOWER_LIMIT2G: u32 = 3;
    /// `WMI_PDEV_PARAM_TXPOWER_LIMIT5G`, in half dBm.
    pub const TXPOWER_LIMIT5G: u32 = 4;
}
/// `WMI_VDEV_SET_PARAM_CMDID` of `WMI_VDEV_PARAM_TX_PWRLIMIT`: the most power
/// of the interface in dBm. Without it the firmware reports 63.
/// vendor: `wma_vdev_set_bss_params()`.
pub fn vdev_tx_pwrlimit(out: &mut [u8], vdev: u8, dbm: u8) -> Result<usize, WmiError> {
    command(out, 0x5008, 0x5f, &[vdev.into(), 0x38, dbm.into()])
}
fn mac_words(mac: [u8; 6]) -> [u32; 2] {
    let mut all = [0; 8];
    all[..6].copy_from_slice(&mac);
    let all = u64::from_le_bytes(all);
    [all as u32, (all >> 32) as u32]
}
/// `WMI_PEER_SET_PARAM_CMDID` of `WMI_PEER_SET_DEFAULT_ROUTING`: the peer's
/// frames go to the first ring unless the hash of their addresses says
/// another. linux: `ath12k_dp_peer_setup()`.
pub fn peer_default_routing(out: &mut [u8], vdev: u8, mac: [u8; 6]) -> Result<usize, WmiError> {
    const RX_HASH_EN: u32 = 1;
    const FIRST_RING: u32 = 1;
    let [low, high] = mac_words(mac);
    let to = RX_HASH_EN | FIRST_RING << 1;
    command(out, 0x6004, 0x64, &[vdev.into(), low, high, 0x13, to])
}
/// `WMI_PEER_REORDER_QUEUE_SETUP_CMDID` for the [queue](crate::reo::queue) at
/// bus address `queue`. linux: `ath12k_wmi_peer_rx_reorder_queue_setup()`.
pub fn peer_reorder_queue_setup(
    out: &mut [u8],
    vdev: u8,
    mac: [u8; 6],
    tid: u8,
    queue: u64,
    window: u16,
) -> Result<usize, WmiError> {
    let [low, high] = mac_words(mac);
    let words = [
        vdev.into(),
        low,
        high,
        tid.into(),
        queue as u32,
        (queue >> 32) as u32,
        tid.into(),
        1,
        window.into(),
    ];
    command(out, 0x6013, 0x225, &words)
}
