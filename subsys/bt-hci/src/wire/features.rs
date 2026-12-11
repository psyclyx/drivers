//! The bit maps a controller reports about itself: LMP features (three
//! pages), LE features and the supported-commands table, with the
//! `lmp_*_capable` / `*_capable` predicates of
//! `include/net/bluetooth/hci_core.h` and the bit names of `hci.h`.

/// `HCI_MAX_PAGES`: feature pages Linux keeps.
pub const MAX_PAGES: usize = 3;

/// LMP feature bits (`LMP_*` in `hci.h`), as (page-0 octet, mask).
pub mod lmp {
    /// `LMP_3SLOT`.
    pub const SLOT3: (usize, u8) = (0, 0x01);
    /// `LMP_5SLOT`.
    pub const SLOT5: (usize, u8) = (0, 0x02);
    /// `LMP_ENCRYPT`.
    pub const ENCRYPT: (usize, u8) = (0, 0x04);
    /// `LMP_RSWITCH`.
    pub const RSWITCH: (usize, u8) = (0, 0x20);
    /// `LMP_HOLD`.
    pub const HOLD: (usize, u8) = (0, 0x40);
    /// `LMP_SNIFF`.
    pub const SNIFF: (usize, u8) = (0, 0x80);
    /// `LMP_PARK`.
    pub const PARK: (usize, u8) = (1, 0x01);
    /// `LMP_SCO`.
    pub const SCO: (usize, u8) = (1, 0x08);
    /// `LMP_HV2`.
    pub const HV2: (usize, u8) = (1, 0x10);
    /// `LMP_HV3`.
    pub const HV3: (usize, u8) = (1, 0x20);
    /// `LMP_TRANSPARENT`.
    pub const TRANSPARENT: (usize, u8) = (2, 0x08);
    /// `LMP_EDR_2M`.
    pub const EDR_2M: (usize, u8) = (3, 0x02);
    /// `LMP_EDR_3M`.
    pub const EDR_3M: (usize, u8) = (3, 0x04);
    /// `LMP_RSSI_INQ`.
    pub const RSSI_INQ: (usize, u8) = (3, 0x40);
    /// `LMP_ESCO`.
    pub const ESCO: (usize, u8) = (3, 0x80);
    /// `LMP_EV4`.
    pub const EV4: (usize, u8) = (4, 0x01);
    /// `LMP_EV5`.
    pub const EV5: (usize, u8) = (4, 0x02);
    /// `LMP_NO_BREDR`.
    pub const NO_BREDR: (usize, u8) = (4, 0x20);
    /// `LMP_LE`.
    pub const LE: (usize, u8) = (4, 0x40);
    /// `LMP_SNIFF_SUBR`.
    pub const SNIFF_SUBR: (usize, u8) = (5, 0x02);
    /// `LMP_PAUSE_ENC`.
    pub const PAUSE_ENC: (usize, u8) = (5, 0x04);
    /// `LMP_EDR_ESCO_2M`.
    pub const EDR_ESCO_2M: (usize, u8) = (5, 0x20);
    /// `LMP_EDR_ESCO_3M`.
    pub const EDR_ESCO_3M: (usize, u8) = (5, 0x40);
    /// `LMP_EDR_3S_ESCO`.
    pub const EDR_3S_ESCO: (usize, u8) = (5, 0x80);
    /// `LMP_EXT_INQ`.
    pub const EXT_INQ: (usize, u8) = (6, 0x01);
    /// `LMP_SIMUL_LE_BR`.
    pub const SIMUL_LE_BR: (usize, u8) = (6, 0x02);
    /// `LMP_SIMPLE_PAIR`.
    pub const SIMPLE_PAIR: (usize, u8) = (6, 0x08);
    /// `LMP_ERR_DATA_REPORTING`.
    pub const ERR_DATA_REPORTING: (usize, u8) = (6, 0x20);
    /// `LMP_NO_FLUSH`.
    pub const NO_FLUSH: (usize, u8) = (6, 0x40);
    /// `LMP_LSTO`.
    pub const LSTO: (usize, u8) = (7, 0x01);
    /// `LMP_INQ_TX_PWR`.
    pub const INQ_TX_PWR: (usize, u8) = (7, 0x02);
    /// `LMP_EXTFEATURES`.
    pub const EXTFEATURES: (usize, u8) = (7, 0x80);
    /// Page 1 `LMP_HOST_SSP`.
    pub const HOST_SSP: (usize, u8) = (0, 0x01);
    /// Page 1 `LMP_HOST_LE`.
    pub const HOST_LE: (usize, u8) = (0, 0x02);
    /// Page 1 `LMP_HOST_SC`.
    pub const HOST_SC: (usize, u8) = (0, 0x08);
    /// Page 2 `LMP_CPB_CENTRAL`.
    pub const CPB_CENTRAL: (usize, u8) = (0, 0x01);
    /// Page 2 `LMP_CPB_PERIPHERAL`.
    pub const CPB_PERIPHERAL: (usize, u8) = (0, 0x02);
    /// Page 2 `LMP_SYNC_TRAIN`.
    pub const SYNC_TRAIN: (usize, u8) = (0, 0x04);
    /// Page 2 `LMP_SC`.
    pub const SC: (usize, u8) = (1, 0x01);
    /// Page 2 `LMP_PING`.
    pub const PING: (usize, u8) = (1, 0x02);
}

/// The LMP feature pages (`hdev->features`) and the highest page the
/// controller reports (`hdev->max_page`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Features {
    /// Pages 0..3.
    pub pages: [[u8; 8]; MAX_PAGES],
    /// `max_page`.
    pub max_page: u8,
}

impl Features {
    #[inline]
    const fn p(&self, page: usize, bit: (usize, u8)) -> bool {
        self.pages[page][bit.0] & bit.1 != 0
    }
    /// Page-0 bit.
    #[inline]
    #[must_use]
    pub const fn has(&self, bit: (usize, u8)) -> bool {
        self.p(0, bit)
    }
    /// `lmp_bredr_capable`.
    #[inline]
    #[must_use]
    pub const fn bredr(&self) -> bool {
        !self.p(0, lmp::NO_BREDR)
    }
    /// `lmp_le_capable`.
    #[inline]
    #[must_use]
    pub const fn le(&self) -> bool {
        self.p(0, lmp::LE)
    }
    /// `lmp_ssp_capable`.
    #[inline]
    #[must_use]
    pub const fn ssp(&self) -> bool {
        self.p(0, lmp::SIMPLE_PAIR)
    }
    /// `lmp_ext_feat_capable`.
    #[inline]
    #[must_use]
    pub const fn ext_features(&self) -> bool {
        self.p(0, lmp::EXTFEATURES)
    }
    /// `lmp_inq_rssi_capable`.
    #[inline]
    #[must_use]
    pub const fn inq_rssi(&self) -> bool {
        self.p(0, lmp::RSSI_INQ)
    }
    /// `lmp_ext_inq_capable`.
    #[inline]
    #[must_use]
    pub const fn ext_inq(&self) -> bool {
        self.p(0, lmp::EXT_INQ)
    }
    /// `lmp_inq_tx_pwr_capable`.
    #[inline]
    #[must_use]
    pub const fn inq_tx_pwr(&self) -> bool {
        self.p(0, lmp::INQ_TX_PWR)
    }
    /// `lmp_sco_capable`.
    #[inline]
    #[must_use]
    pub const fn sco(&self) -> bool {
        self.p(0, lmp::SCO)
    }
    /// `lmp_esco_capable`.
    #[inline]
    #[must_use]
    pub const fn esco(&self) -> bool {
        self.p(0, lmp::ESCO)
    }
    /// `lmp_host_le_capable` (page 1).
    #[inline]
    #[must_use]
    pub const fn host_le(&self) -> bool {
        self.p(1, lmp::HOST_LE)
    }
    /// `lmp_cpb_central_capable` (page 2).
    #[inline]
    #[must_use]
    pub const fn cpb_central(&self) -> bool {
        self.p(2, lmp::CPB_CENTRAL)
    }
    /// `lmp_cpb_peripheral_capable` (page 2).
    #[inline]
    #[must_use]
    pub const fn cpb_peripheral(&self) -> bool {
        self.p(2, lmp::CPB_PERIPHERAL)
    }
    /// `lmp_sync_train_capable` (page 2).
    #[inline]
    #[must_use]
    pub const fn sync_train(&self) -> bool {
        self.p(2, lmp::SYNC_TRAIN)
    }
    /// `lmp_sc_capable` (page 2).
    #[inline]
    #[must_use]
    pub const fn sc(&self) -> bool {
        self.p(2, lmp::SC)
    }
    /// `lmp_ping_capable` (page 2).
    #[inline]
    #[must_use]
    pub const fn ping(&self) -> bool {
        self.p(2, lmp::PING)
    }
}

/// The 64-octet supported-commands bit map (`hdev->commands`).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Commands(pub [u8; 64]);

impl Default for Commands {
    fn default() -> Self {
        Self([0; 64])
    }
}

impl core::fmt::Debug for Commands {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Commands(")?;
        for b in &self.0 {
            write!(f, "{b:02x}")?;
        }
        write!(f, ")")
    }
}

impl Commands {
    /// `hdev->commands[octet] & mask`.
    #[inline]
    #[must_use]
    pub const fn has(&self, octet: usize, mask: u8) -> bool {
        octet < 64 && self.0[octet] & mask != 0
    }
}

/// LE feature bits (`HCI_LE_*` in `hci.h`), as (octet, mask).
pub mod le {
    /// `HCI_LE_ENCRYPTION`.
    pub const ENCRYPTION: (usize, u8) = (0, 0x01);
    /// `HCI_LE_CONN_PARAM_REQ_PROC`.
    pub const CONN_PARAM_REQ_PROC: (usize, u8) = (0, 0x02);
    /// `HCI_LE_PING`.
    pub const PING: (usize, u8) = (0, 0x10);
    /// `HCI_LE_DATA_LEN_EXT`.
    pub const DATA_LEN_EXT: (usize, u8) = (0, 0x20);
    /// `HCI_LE_LL_PRIVACY`.
    pub const LL_PRIVACY: (usize, u8) = (0, 0x40);
    /// `HCI_LE_EXT_SCAN_POLICY`.
    pub const EXT_SCAN_POLICY: (usize, u8) = (0, 0x80);
    /// `HCI_LE_PHY_2M`.
    pub const PHY_2M: (usize, u8) = (1, 0x01);
    /// `HCI_LE_PHY_CODED`.
    pub const PHY_CODED: (usize, u8) = (1, 0x08);
    /// `HCI_LE_EXT_ADV`.
    pub const EXT_ADV: (usize, u8) = (1, 0x10);
    /// `HCI_LE_PERIODIC_ADV`.
    pub const PERIODIC_ADV: (usize, u8) = (1, 0x20);
    /// `HCI_LE_CHAN_SEL_ALG2`.
    pub const CHAN_SEL_ALG2: (usize, u8) = (1, 0x40);
    /// `HCI_LE_PAST_SENDER`.
    pub const PAST_SENDER: (usize, u8) = (3, 0x01);
    /// `HCI_LE_PAST_RECEIVER`.
    pub const PAST_RECEIVER: (usize, u8) = (3, 0x02);
    /// `HCI_LE_CIS_CENTRAL`.
    pub const CIS_CENTRAL: (usize, u8) = (3, 0x10);
    /// `HCI_LE_CIS_PERIPHERAL`.
    pub const CIS_PERIPHERAL: (usize, u8) = (3, 0x20);
    /// `HCI_LE_ISO_BROADCASTER`.
    pub const ISO_BROADCASTER: (usize, u8) = (3, 0x40);
    /// `HCI_LE_CS`.
    pub const CS: (usize, u8) = (5, 0x40);
    /// `HCI_LE_LL_EXT_FEATURE`.
    pub const LL_EXT_FEATURE: (usize, u8) = (7, 0x80);
}

/// The LE feature page (`hdev->le_features`, first eight octets).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LeFeatures(pub [u8; 8]);

impl LeFeatures {
    /// One bit.
    #[inline]
    #[must_use]
    pub const fn has(&self, bit: (usize, u8)) -> bool {
        self.0[bit.0] & bit.1 != 0
    }
    /// `ext_adv_capable`.
    #[inline]
    #[must_use]
    pub const fn ext_adv(&self) -> bool {
        self.has(le::EXT_ADV)
    }
    /// `ll_privacy_capable`.
    #[inline]
    #[must_use]
    pub const fn ll_privacy(&self) -> bool {
        self.has(le::LL_PRIVACY)
    }
    /// `cis_capable`.
    #[inline]
    #[must_use]
    pub const fn cis(&self) -> bool {
        self.has(le::CIS_CENTRAL) || self.has(le::CIS_PERIPHERAL)
    }
    /// `bis_capable`.
    #[inline]
    #[must_use]
    pub const fn bis(&self) -> bool {
        self.has(le::ISO_BROADCASTER)
    }
    /// `iso_capable`.
    #[inline]
    #[must_use]
    pub const fn iso(&self) -> bool {
        self.cis() || self.bis()
    }
    /// `past_capable`.
    #[inline]
    #[must_use]
    pub const fn past(&self) -> bool {
        self.has(le::PAST_SENDER) || self.has(le::PAST_RECEIVER)
    }
    /// `ll_ext_feature_capable`.
    #[inline]
    #[must_use]
    pub const fn ll_ext_feature(&self) -> bool {
        self.has(le::LL_EXT_FEATURE)
    }
    /// `le_cs_capable`.
    #[inline]
    #[must_use]
    pub const fn cs(&self) -> bool {
        self.has(le::CS)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predicates() {
        let mut f = Features::default();
        assert!(f.bredr() && !f.le());
        f.pages[0][4] = 0x60;
        assert!(!f.bredr() && f.le());
        f.pages[2][1] = 0x03;
        assert!(f.sc() && f.ping());
        let mut c = Commands::default();
        c.0[26] = 0x08;
        assert!(c.has(26, 0x08) && !c.has(26, 0x10) && !c.has(64, 0xff));
        let l = LeFeatures([0, 0x10, 0, 0x10, 0, 0, 0, 0]);
        assert!(l.ext_adv() && l.cis() && l.iso() && !l.bis());
    }
}
