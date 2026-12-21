//! Firmware offloads. Configure these while the device is active.
//! linux: `dhd_common.c`, `dhd_linux.c` _dhd_set_multicast_list,
//! `wl_cfg80211.c` wl_cfg80211_set_rekey_data and
//! `brcmfmac/cfg80211.c` brcmf_configure_wowl.
use super::{Completion, Session};
use crate::{
    Result,
    wire::wl::{
        Request,
        offload::{self, Arp, Indication, KeepAlive, Neighbor, Pattern, WakeOn},
    },
};
use eth::MacAddr;
use hw::{Barrier, ByteSource, Diag, DmaBuffer, Mmio, Sleep};

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Replace the multicast address list and select all-multicast mode.
    pub async fn multicast(
        &mut self,
        list: &[MacAddr],
        all: bool,
        scratch: &mut [u8],
    ) -> Result<()> {
        let n = offload::multicast(list, scratch)?;
        self.set(Request::set("mcast_list", &scratch[..n])).await?;
        self.set_u32("allmulti", all.into()).await
    }
    /// Replace the IPv4 table. Leave ARP offload disabled on any
    /// partial failure. Supply only addresses assigned to this host.
    pub async fn arp(&mut self, addresses: &[[u8; 4]], flags: Arp) -> Result<()> {
        self.set_u32("arpoe", 0).await?;
        self.set(Request::set("arp_hostip_clear", &[])).await?;
        for address in addresses {
            self.set(Request::set("arp_hostip", address)).await?;
        }
        self.set_u32("arp_ol", flags.0).await?;
        if !flags.is_empty() {
            self.set_u32("arpoe", 1).await?;
        }
        Ok(())
    }
    /// Update a single entry or clear the IPv6 neighbor table.
    pub async fn neighbor(&mut self, change: Neighbor) -> Result<()> {
        let mut bytes = [0; 28];
        let n = change.encode(&mut bytes);
        self.set(Request::set("nd_hostip", &bytes[..n])).await
    }
    /// Enable or disable IPv6 neighbor discovery offload.
    pub async fn discovery(&mut self, enable: bool) -> Result<()> {
        self.set_u32("ndoe", enable.into()).await
    }
    /// Configure or stop a firmware keep-alive slot.
    pub async fn keep_alive(&mut self, packet: KeepAlive<'_>, scratch: &mut [u8]) -> Result<()> {
        let n = packet.encode(scratch)?;
        self.set(Request::set("mkeep_alive", &scratch[..n])).await
    }
    /// Set group rekey data supplied by the supplicant. The replay
    /// counter is in network byte order.
    pub async fn rekey(&mut self, kck: &[u8; 16], kek: &[u8; 16], replay: &[u8; 8]) -> Result<()> {
        let mut bytes = [0; 40];
        bytes[..16].copy_from_slice(kck);
        bytes[16..32].copy_from_slice(kek);
        bytes[32..].copy_from_slice(replay);
        let result = self.begin(Request::set("gtk_key_info", &bytes), 0);
        bytes.fill(0);
        result?;
        self.finish(&mut []).await?;
        Ok(())
    }
    /// Add a wake-on-WLAN packet pattern.
    pub async fn pattern(&mut self, p: Pattern<'_>, scratch: &mut [u8]) -> Result<()> {
        let n = p.encode(scratch)?;
        self.set(Request::set("wowl_pattern", &scratch[..n])).await
    }
    /// Clear old wake indications, program triggers and activate.
    /// [`crate::Device::suspend`] handles the separate PCI D3 handshake.
    pub async fn wake_on(&mut self, flags: WakeOn) -> Result<()> {
        self.set(Request::set("wowl_wakeind", b"clear\0\0\0"))
            .await?;
        self.set_u32("wowl", flags.0).await?;
        self.set_u32("wowl_activate", 1).await
    }
    /// Read wake reasons after resuming the PCI interface.
    pub async fn indication(&mut self) -> Result<Indication> {
        let bytes: [u8; 8] = self.read(Request::get("wowl_wakeind", &[])).await?;
        Ok(Indication {
            pci: bytes[0] != 0,
            reasons: WakeOn(bytes.u32_at(4)),
        })
    }
    /// Disable triggers and clear all programmed network patterns.
    pub async fn clear_wake(&mut self) -> Result<()> {
        self.set_u32("wowl_clear", 0).await?;
        self.set(Request::set("wowl_pattern", &Pattern::clear()))
            .await
    }
}
