//! Receive-side scaling for the main VSI (Linux `i40e_main.c`:
//! `i40e_pf_config_rss()`, `i40e_config_rss()`, `i40e_config_rss_aq()`,
//! `i40e_config_rss_reg()`, `i40e_fill_rss_lut()`; `i40e_common.c`:
//! `i40e_read_rx_ctl()`, `i40e_write_rx_ctl()`).
//!
//! Which interface carries the key and table is the MAC's: X722 firmware
//! takes them as Admin Queue commands (`I40E_HW_CAP_RSS_AQ`), XL710's PF
//! has them as registers (`PFQF_HKEY`, `PFQF_HLUT`). The hash enables and
//! the table size are registers on both, written through firmware's
//! Rx-control commands where Linux uses them (API 1.5+, not X722).

use hw::wait::Paced;
use hw::{DmaBuffer, Hal, Mmio, Reg};

use super::Controller;
use crate::adminq::Indirect;
use crate::error::{Error, Invalid, Result, Step, Wait};
use crate::quirks::{HwCaps, MacType};
use crate::regs::{PFQF_CTL_0, pfqf_hena, pfqf_hkey, pfqf_hlut};
use crate::wire::aq::AqRc;
use crate::wire::rss::{
    self, HKEY_ARRAY_SIZE, HKEY_DWORDS, HLUT_ARRAY_SIZE, HLUT_DWORDS, ctl0_lut_size,
    default_hashcfg, fill_rss_lut, le_dword,
};

/// The default RSS key when the caller has no random one: Linux fills
/// the key with `netdev_rss_key_fill()` (random bytes, once per boot);
/// this is the Microsoft verification key with its first 12 bytes again
/// as the extended part, so a model or test can reproduce the hash.
pub const DEFAULT_RSS_KEY: [u8; HKEY_ARRAY_SIZE] = {
    let ms_key = eth::rss::MS_KEY;
    let mut k = [0u8; HKEY_ARRAY_SIZE];
    let mut i = 0;
    while i < HKEY_ARRAY_SIZE {
        k[i] = ms_key[i % ms_key.len()];
        i += 1;
    }
    k
};

/// A lookup table to program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lut<'a> {
    /// `i40e_fill_rss_lut()`'s round robin over this many queues.
    Spread(u16),
    /// The caller's table (`vsi->rss_lut_user`), one queue per entry; as
    /// long as the PF table.
    Table(&'a [u8]),
}

impl Lut<'_> {
    fn entry(&self, i: usize) -> u8 {
        match self {
            Lut::Spread(n) => fill_rss_lut(i as u16, *n),
            Lut::Table(t) => t[i],
        }
    }
}

/// What [`Controller::configure_rss`] programmed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RssInfo {
    /// The hash enables written (`PFQF_HENA`, both halves).
    pub hena: u64,
    /// The PF table's entries.
    pub table_size: u16,
    /// Queues the default table spreads over (`vsi->rss_size`).
    pub rss_size: u16,
    /// Key and table went through the Admin Queue (X722).
    pub by_aq: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// `i40e_read_rx_ctl()`/`i40e_write_rx_ctl()` go through firmware:
    /// API 1.5 and later, never on X722.
    fn rx_ctl_by_aq(&self) -> bool {
        self.detected.fw.api_ge(1, 5) && self.cfg.board.mac != MacType::X722
    }

    /// `I40E_HW_CAP_RSS_AQ`: key and table through the Admin Queue.
    #[must_use]
    pub fn rss_by_aq(&self) -> bool {
        self.detected.caps.contains(HwCaps::RSS_AQ)
    }

    /// The main VSI's RSS queue count and the PF table's size (from the
    /// capabilities and [`Config::queue_pairs`](super::Config)).
    #[must_use]
    pub fn rss_sizes(&self) -> (u16, u16) {
        let c = &self.detected.func_caps;
        (
            rss::rss_size(c.rss_table_entry_width, c.num_tx_qp, self.cfg.queue_pairs),
            c.rss_table_size as u16,
        )
    }

    /// `i40e_read_rx_ctl()`: through firmware where Linux does, retrying
    /// its `EAGAIN` for a few milliseconds; the register itself otherwise
    /// or when firmware fails ("try the old-fashioned way").
    pub async fn read_rx_ctl<H: Hal + ?Sized, T>(&mut self, hal: &H, reg: Reg<T>) -> Result<u32> {
        if self.rx_ctl_by_aq() {
            let addr = reg.offset as u32;
            let mut w = Paced::start(hal, Wait::RxCtl, self.cfg.timeouts.rx_ctl_eagain);
            loop {
                match self
                    .admin(hal, rss::rx_ctl_reg_read(addr), Indirect::None)
                    .await
                {
                    Ok(c) if c.rc() == AqRc::Ok => {
                        return Ok(w.ready(rss::rx_ctl_value(&c.desc)));
                    }
                    Ok(c) if c.rc() == AqRc::Eagain => {
                        if w.not_yet_unread().await.is_err() {
                            break;
                        }
                    }
                    Err(Error::Gone) => return Err(Error::Gone),
                    // linux: i40e_read_rx_ctl() falls back to rd32() on any failure.
                    r => {
                        hw::ignore(hal, Wait::RxCtl, r.and_then(crate::adminq::Completion::ok));
                        break;
                    }
                }
            }
        }
        let v = self.regs.read32(reg.offset);
        if v == u32::MAX {
            self.flush()?;
        }
        Ok(v)
    }

    /// `i40e_write_rx_ctl()`.
    pub async fn write_rx_ctl<H: Hal + ?Sized, T>(
        &mut self,
        hal: &H,
        reg: Reg<T>,
        value: u32,
    ) -> Result<()> {
        if self.rx_ctl_by_aq() {
            let addr = reg.offset as u32;
            let mut w = Paced::start(hal, Wait::RxCtl, self.cfg.timeouts.rx_ctl_eagain);
            loop {
                match self
                    .admin(hal, rss::rx_ctl_reg_write(addr, value), Indirect::None)
                    .await
                {
                    Ok(c) if c.rc() == AqRc::Ok => {
                        w.ready(());
                        return Ok(());
                    }
                    Ok(c) if c.rc() == AqRc::Eagain => {
                        if w.not_yet_unread().await.is_err() {
                            break;
                        }
                    }
                    Err(Error::Gone) => return Err(Error::Gone),
                    // linux: i40e_write_rx_ctl() falls back to wr32() on any failure.
                    r => {
                        hw::ignore(hal, Wait::RxCtl, r.and_then(crate::adminq::Completion::ok));
                        break;
                    }
                }
            }
        }
        self.regs.write32(reg.offset, value);
        Ok(())
    }

    /// `i40e_pf_config_rss()`: add Linux's default packet types to the
    /// hash enables, choose the table size, then program the key
    /// ([`Config::rss_key`](super::Config)) and the default table over
    /// the main VSI's queues ([`set_rss`](Self::set_rss)).
    /// [`setup_switch`](Self::setup_switch) runs it when the function has
    /// RSS, ignoring its failure as Linux does.
    pub async fn configure_rss<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<RssInfo> {
        // "By default we enable TCP/UDP with IPv4/IPv6 ptypes"
        let lo = self.read_rx_ctl(hal, pfqf_hena(0)).await?;
        let hi = self.read_rx_ctl(hal, pfqf_hena(1)).await?;
        let multi = self
            .detected
            .caps
            .contains(HwCaps::MULTI_TCP_UDP_RSS_PCTYPE);
        let hena = ((u64::from(hi) << 32) | u64::from(lo)) | default_hashcfg(multi);
        self.write_rx_ctl(hal, pfqf_hena(0), hena as u32).await?;
        self.write_rx_ctl(hal, pfqf_hena(1), (hena >> 32) as u32)
            .await?;
        // "Determine the RSS table size based on the hardware capabilities"
        let (rss_size, table_size) = self.rss_sizes();
        let ctl = self.read_rx_ctl(hal, PFQF_CTL_0).await?;
        self.write_rx_ctl(hal, PFQF_CTL_0, ctl0_lut_size(ctl, u32::from(table_size)))
            .await?;
        if rss_size == 0 {
            return Err(Invalid::RssQueues(0).into());
        }
        let key = self.cfg.rss_key;
        self.set_rss(hal, Some(&key), Some(Lut::Spread(rss_size)))
            .await?;
        Ok(RssInfo {
            hena,
            table_size,
            rss_size,
            by_aq: self.rss_by_aq(),
        })
    }

    /// `i40e_config_rss()`: the key and/or the table, through the Admin
    /// Queue on X722 (`i40e_config_rss_aq()`: `set_rss_key`, then
    /// `set_rss_lut` on the PF table) or the PF registers otherwise
    /// (`i40e_config_rss_reg()`: 13 `PFQF_HKEY` dwords, 128 `PFQF_HLUT`
    /// dwords, a flush). A table must be as long as the PF's
    /// ([`rss_sizes`](Self::rss_sizes)); a spread must name 1 to
    /// `queue_pairs` queues.
    pub async fn set_rss<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        key: Option<&[u8; HKEY_ARRAY_SIZE]>,
        lut: Option<Lut<'_>>,
    ) -> Result<()> {
        let vsi = self.vsi.ok_or(Invalid::NotReady(Step::Switch))?;
        let (_, table_size) = self.rss_sizes();
        let table_size = usize::from(table_size);
        match lut {
            Some(Lut::Spread(n)) if n == 0 || n > self.cfg.queue_pairs => {
                return Err(Invalid::RssQueues(n).into());
            }
            Some(Lut::Table(t)) if t.len() != table_size => {
                return Err(Invalid::RssLut {
                    len: t.len(),
                    want: table_size,
                }
                .into());
            }
            Some(Lut::Table(t)) if t.iter().any(|q| u16::from(*q) >= self.cfg.queue_pairs) => {
                return Err(Invalid::RssQueues(self.cfg.queue_pairs).into());
            }
            _ => {}
        }
        if self.rss_by_aq() {
            if let Some(k) = key {
                self.command(hal, rss::set_rss_key(vsi.id), Indirect::Send(k))
                    .await?;
            }
            if let Some(l) = lut {
                if table_size > usize::from(self.aq.buf_len()) {
                    return Err(Invalid::AdminBufferTooLong {
                        len: table_size,
                        max: self.aq.buf_len(),
                    }
                    .into());
                }
                let mut chunk = [0u8; 64];
                let mut i = 0;
                while i < table_size {
                    let n = (table_size - i).min(chunk.len());
                    for (k, b) in chunk[..n].iter_mut().enumerate() {
                        *b = l.entry(i + k);
                    }
                    self.aq.stage(i, &chunk[..n])?;
                    i += n;
                }
                // pf_lut: the main VSI programs the PF table.
                self.command(
                    hal,
                    rss::set_rss_lut(vsi.id, true, table_size as u16),
                    Indirect::Staged(table_size as u16),
                )
                .await?;
            }
            return Ok(());
        }
        if let Some(k) = key {
            for i in 0..HKEY_DWORDS {
                self.regs.write(pfqf_hkey(i), le_dword(k, i));
            }
        }
        if let Some(l) = lut {
            if table_size != HLUT_ARRAY_SIZE {
                return Err(Invalid::RssLut {
                    len: table_size,
                    want: HLUT_ARRAY_SIZE,
                }
                .into());
            }
            for i in 0..HLUT_DWORDS {
                let d = u32::from_le_bytes([
                    l.entry(4 * i),
                    l.entry(4 * i + 1),
                    l.entry(4 * i + 2),
                    l.entry(4 * i + 3),
                ]);
                self.regs.write(pfqf_hlut(i), d);
            }
        }
        self.flush()
    }
}
