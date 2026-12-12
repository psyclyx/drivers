//! RSS for the PF VSI (Linux `ice_lib.c` `ice_vsi_set_rss_params()`,
//! `ice_vsi_cfg_rss_lut_key()`; `ice_main.c` `ice_set_rss_lut()`,
//! `ice_set_rss_key()`, `ice_get_rss_lut()`, `ice_get_rss_key()`;
//! `ice_common.c` `__ice_aq_get_set_rss_lut()`, `__ice_aq_get_set_rss_key()`).

use hw::{ByteSource, DmaBuffer, Hal, Mmio};

use super::Controller;
use crate::error::{Invalid, Result};
use crate::wire::rss::{self, KEY_SIZE, LutType, RssKey};
use libie::cq::Data;

/// The VSI's RSS as configured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RssInfo {
    /// The table (`vsi->rss_lut_type`): the PF's for the PF VSI.
    pub lut: LutType,
    /// Queues the default table spreads over (`vsi->rss_size`).
    pub queues: u16,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// RSS is on (`ICE_FLAG_RSS_ENA`): a package is loaded (not safe mode)
    /// and the function has an RSS table.
    #[must_use]
    pub const fn rss_enabled(&self) -> bool {
        self.detected.pkg.is_some() && self.detected.func_caps.common.rss_table_size != 0
    }

    /// The PF VSI's table type and size (`ice_vsi_set_rss_params()`): the
    /// PF table, sized by the capability; `__ice_aq_get_set_rss_lut()`
    /// refuses a size that is not the type's.
    fn rss_table(&self) -> Result<(u16, LutType)> {
        let v = self.vsi_ready()?;
        if !self.rss_enabled() {
            return Err(Invalid::RssDisabled.into());
        }
        let ty = LutType::Pf;
        let have = self.detected.func_caps.common.rss_table_size as usize;
        if have != usize::from(ty.size()) {
            return Err(Invalid::RssTable {
                want: usize::from(ty.size()),
                have,
            }
            .into());
        }
        Ok((v.num, ty))
    }

    /// `ice_vsi_cfg_rss_lut_key()` for the PF VSI: the default table
    /// (`ice_fill_rss_lut()` over `rss_size` queues: [`Config::rss_queues`](super::Config::rss_queues),
    /// at most the VSI's Rx queues and what an entry can name), then the
    /// key ([`Config::rss_key`](super::Config::rss_key)).
    pub async fn configure_rss<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<RssInfo> {
        let (vsi, ty) = self.rss_table()?;
        let rxq = self.vsi_ready()?.rxq.1;
        let width = self.detected.func_caps.common.rss_table_entry_width;
        let n = rss::rss_size(self.cfg.rss_queues, rxq, width);
        let entry = move |i: usize| rss::default_lut_entry(i, n);
        self.command(hal, rss::set_lut(vsi, ty), Data::Gen(ty.size(), &entry))
            .await?;
        let key = self.cfg.rss_key;
        self.command(hal, rss::set_key(vsi), Data::Write(&key))
            .await?;
        let info = RssInfo { lut: ty, queues: n };
        self.detected.rss = Some(info);
        Ok(info)
    }

    /// `ice_set_rss_lut()`: the caller's table (`ethtool -X`), exactly the
    /// table's size; entries are queue indices relative to the VSI.
    pub async fn set_rss_lut<H: Hal + ?Sized>(&mut self, hal: &H, lut: &[u8]) -> Result<()> {
        let (vsi, ty) = self.rss_table()?;
        if lut.len() != usize::from(ty.size()) {
            return Err(Invalid::RssTable {
                want: usize::from(ty.size()),
                have: lut.len(),
            }
            .into());
        }
        self.command(hal, rss::set_lut(vsi, ty), Data::Write(lut))
            .await?;
        Ok(())
    }

    /// `ice_set_rss_key()`.
    pub async fn set_rss_key<H: Hal + ?Sized>(&mut self, hal: &H, key: &RssKey) -> Result<()> {
        let (vsi, _) = self.rss_table()?;
        self.command(hal, rss::set_key(vsi), Data::Write(key))
            .await?;
        Ok(())
    }

    /// `ice_get_rss_lut()`: read the table into `out` (at least the table's size).
    pub async fn read_rss_lut<H: Hal + ?Sized>(&mut self, hal: &H, out: &mut [u8]) -> Result<()> {
        let (vsi, ty) = self.rss_table()?;
        let n = usize::from(ty.size());
        if out.len() < n {
            return Err(Invalid::RssTable {
                want: n,
                have: out.len(),
            }
            .into());
        }
        self.command(hal, rss::get_lut(vsi, ty), Data::Read(ty.size()))
            .await?;
        self.aq.response().read_into(0, &mut out[..n]);
        Ok(())
    }

    /// `ice_get_rss_key()`.
    pub async fn read_rss_key<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<RssKey> {
        let (vsi, _) = self.rss_table()?;
        self.command(hal, rss::get_key(vsi), Data::Read(KEY_SIZE as u16))
            .await?;
        let mut k = [0u8; KEY_SIZE];
        self.aq.response().read_into(0, &mut k);
        Ok(k)
    }
}
