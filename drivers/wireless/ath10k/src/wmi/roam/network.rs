//! Candidate filters and IEEE 802.11k/v management.
//! linux: wmi_unified_roam_tlv.c send_roam_scan_filter_cmd_tlv,
//! send_offload_11k_cmd_tlv, send_btm_config_cmd_tlv.
use super::{
    ARRAY_FIXED_STRUCT, ARRAY_STRUCT, ARRAY_UINT32, Command, MacAddr, PARAM, Result, cmd, single,
    tag,
};

fn ssid(dst: &mut [u8], value: &[u8]) -> Result<()> {
    if value.len() > 32 {
        return Err(PARAM);
    }
    dst[..4].copy_from_slice(&(value.len() as u32).to_le_bytes());
    dst[4..4 + value.len()].copy_from_slice(value);
    Ok(())
}
/// Matching rules using the firmware's WMI_AUTH and cipher selectors.
/// No authentication secrets are used by the scan engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Security {
    /// WMI_AUTH selector.
    pub method: u32,
    /// Unicast cipher selector.
    pub unicast: u32,
    /// Multicast cipher selector.
    pub multicast: u32,
    /// Group management cipher selector.
    pub management: u32,
    /// Restrict matches to SAE hash-to-element capable APs.
    pub h2e: bool,
}
/// Candidate selection against the connected AP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Associated network's name.
    pub ssid: &'a [u8],
    /// Security restrictions. Absence means an open network.
    pub security: Option<Security>,
    /// Minimum improvement over the current signal in dB.
    pub improvement: u8,
    /// Minimum background improvement in dB.
    pub background: u8,
    /// Absolute minimum in target signal units. Zero disables this test.
    pub minimum: i8,
}
impl Profile<'_> {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let mut w = Command::new(out, cmd::ROAM_AP_PROFILE)?;
        w.words(tag::ROAM_AP_PROFILE, &[0, id])?;
        let mut p = [0u32; 18];
        if let Some(s) = self.security {
            if s.method <= 1 || s.unicast == 0 {
                return Err(PARAM);
            }
            p[0] = 2 | u32::from(s.management != 0) << 2 | u32::from(s.h2e) << 3;
            p[11..15].copy_from_slice(&[s.method, s.unicast, s.multicast, s.management]);
        } else {
            p[11] = 1;
        }
        p[1] = u32::from(self.improvement);
        p[15] = i32::from(self.minimum).cast_unsigned();
        p[16] = u32::from(self.background);
        let mut name = [0; 36];
        ssid(&mut name, self.ssid)?;
        for (word, b) in p[2..11].iter_mut().zip(name.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*b);
        }
        w.words(tag::AP_PROFILE, &p)?;
        // Host-directed handoff uses WLAN_ROAM_SCORING_DISABLE_ALL.
        // No candidate or alternate AKM scoring is delegated to the target.
        let mut scoring = [0; 52];
        scoring[0] = u32::MAX;
        w.words(tag::ROAM_CND_SCORING_PARAM, &scoring)?;
        for _ in 0..4 {
            w.bytes(ARRAY_STRUCT, &[])?;
        }
        w.bytes(ARRAY_UINT32, &[])?;
        Ok(w.finish())
    }
}
/// Replace the three basic candidate tables as a single configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Filter<'a> {
    /// Up to 16 BSSIDs to avoid.
    pub avoid: &'a [MacAddr],
    /// Up to eight eligible SSIDs.
    pub allow: &'a [&'a [u8]],
    /// Up to 16 preferred BSSIDs and their weights.
    pub prefer: &'a [(MacAddr, u32)],
    /// Required improvement over the current AP's signal.
    pub delta: u8,
}
impl Filter<'_> {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        if self.avoid.len() > 16
            || self.allow.len() > 8
            || self.prefer.len() > 16
            || self.avoid.iter().any(|a| !a.is_valid())
            || self
                .prefer
                .iter()
                .any(|(a, _)| !a.is_valid() || self.avoid.contains(a))
        {
            return Err(PARAM);
        }
        let mut w = Command::new(out, cmd::ROAM_FILTER)?;
        w.words(
            tag::ROAM_FILTER,
            &[
                id,
                0,
                7,
                self.avoid.len() as u32,
                self.allow.len() as u32,
                self.prefer.len() as u32,
                0,
                u32::from(self.delta),
            ],
        )?;
        let avoid = w.reserve(ARRAY_FIXED_STRUCT, 8 * self.avoid.len())?;
        for (v, a) in avoid.as_chunks_mut::<8>().0.iter_mut().zip(self.avoid) {
            v[..6].copy_from_slice(&a.0);
        }
        let allow = w.reserve(ARRAY_FIXED_STRUCT, 36 * self.allow.len())?;
        for (v, a) in allow.as_chunks_mut::<36>().0.iter_mut().zip(self.allow) {
            ssid(v, a)?;
        }
        let prefer = w.reserve(ARRAY_FIXED_STRUCT, 8 * self.prefer.len())?;
        for (v, (a, _)) in prefer.as_chunks_mut::<8>().0.iter_mut().zip(self.prefer) {
            v[..6].copy_from_slice(&a.0);
        }
        let weights = w.reserve(ARRAY_UINT32, 4 * self.prefer.len())?;
        for (v, (_, weight)) in weights.as_chunks_mut::<4>().0.iter_mut().zip(self.prefer) {
            *v = weight.to_le_bytes();
        }
        w.bytes(ARRAY_STRUCT, &[])?;
        w.bytes(ARRAY_STRUCT, &[])?;
        Ok(w.finish())
    }
}
/// IEEE 802.11k automatic neighbor report policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Neighbor<'a> {
    /// Current SSID.
    pub ssid: &'a [u8],
    /// First request delay in seconds.
    pub delay: Option<u32>,
    /// Additional dB above the low RSSI trigger.
    pub offset: Option<u8>,
    /// Beacon miss count trigger.
    pub misses: Option<u8>,
    /// Packet error threshold offset in percent.
    pub errors: Option<u8>,
    /// Report cache lifetime in seconds.
    pub cache: Option<u32>,
    /// Limit on requests between handoffs.
    pub cap: Option<u32>,
}
impl Neighbor<'_> {
    pub(super) fn encode(n: Option<Self>, out: &mut [u8], id: u32) -> Result<usize> {
        let mut w = Command::new(out, cmd::OFFLOAD_11K_REPORT)?;
        w.words(tag::OFFLOAD_11K_REPORT, &[id, u32::from(n.is_some())])?;
        if let Some(n) = n {
            if n.cap == Some(0) || n.misses == Some(0) || n.errors.is_some_and(|e| e > 100) {
                return Err(PARAM);
            }
            let mut nested = w.array(64)?;
            let v = nested.reserve(tag::NEIGHBOR_REPORT_OFFLOAD, 60)?;
            let words = [
                n.delay,
                n.offset.map(u32::from),
                n.misses.map(u32::from),
                n.errors.map(u32::from),
                n.cache,
                n.cap,
            ];
            for (b, n) in v.as_chunks_mut::<4>().0.iter_mut().zip(words) {
                *b = n.unwrap_or(u32::MAX).to_le_bytes();
            }
            ssid(&mut v[24..], n.ssid)?;
        }
        Ok(w.finish())
    }
}
pub(super) fn request(name: &[u8], out: &mut [u8], id: u32) -> Result<usize> {
    let mut w = Command::new(out, cmd::INVOKE_NEIGHBOR_REPORT)?;
    let bytes = w.reserve(tag::INVOKE_NEIGHBOR_REPORT, 44)?;
    bytes[..4].copy_from_slice(&id.to_le_bytes());
    bytes[4..8].copy_from_slice(&1u32.to_le_bytes());
    ssid(&mut bytes[8..], name)?;
    Ok(w.finish())
}
/// IEEE 802.11v BSS transition management policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Btm {
    /// WMI_ROAM_BTM flags.
    pub flags: u32,
    /// Solicited BTM timeout in milliseconds.
    pub timeout: u32,
    /// Query attempt limit.
    pub attempts: u32,
    /// Candidate hold time in seconds.
    pub hold: u32,
    /// Disassociation timer threshold.
    pub disassociate: u32,
    /// Trigger bitmap.
    pub triggers: u32,
    /// Minimum candidate score.
    pub minimum: u32,
}
impl Btm {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        if self.flags & !0x1fff != 0 {
            return Err(PARAM);
        }
        single(
            out,
            cmd::ROAM_BTM_CONFIG,
            tag::BTM_CONFIG,
            &[
                id,
                self.flags,
                self.timeout,
                self.attempts,
                self.hold,
                self.disassociate,
                self.triggers,
                self.minimum,
            ],
        )
    }
}
