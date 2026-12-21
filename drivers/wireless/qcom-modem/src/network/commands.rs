//! NAS request checks and integration of query responses.
use super::{Network, Scan, Services, Serving};
use crate::{
    Result, Timeouts,
    bits::Bits,
    controller::private::{Operation, Service, simple},
    error::CONFIG,
};
use hw::Bound;
use qmi::{
    nas::{self, selection, serving, subscription as sub, system},
    radio::{Empty, Method},
};
impl Operation<Network> for nas::Reset {
    fn commit(d: &mut Network, _: &Empty) -> Result<()> {
        d.reset();
        Ok(())
    }
}
impl Operation<Network> for nas::Register {
    fn prepare(d: &mut Network, v: nas::Indications) -> Result<()> {
        d.next = v;
        Ok(())
    }
    fn commit(d: &mut Network, _: &Empty) -> Result<()> {
        merge!(d.selected, d.next; selection, ddtm, serving, standby, subscription, time,
            system, signal, error, uati, hdr, roaming, names, embms, band, reject, operator,
            manual, rtre, ims, emergency, sib16);
        Ok(())
    }
}
impl Operation<Network> for sub::Bind {
    fn prepare(d: &mut Network, v: sub::Binding) -> Result<()> {
        if v.subscription > 2 {
            return Err(CONFIG);
        }
        d.next_subscription = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Network, _: &Empty) -> Result<()> {
        let index = d.next_subscription;
        d.reset();
        d.subscription = Some(index);
        Ok(())
    }
}
impl Operation<Network> for nas::Scan {
    fn deadline(t: Timeouts) -> Bound {
        t.scan
    }
    fn commit(d: &mut Network, v: &selection::Networks<'_>) -> Result<()> {
        d.scan = Scan::Finished(v.result);
        Ok(())
    }
}
impl Operation<Network> for nas::GetServing {
    fn commit(d: &mut Network, v: &serving::Current<'_>) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.registered(serving!(v));
        }
        Ok(())
    }
}
impl Operation<Network> for nas::GetSystem {
    fn commit(d: &mut Network, v: &system::Info) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.systems = Services::default();
            merge!(d.systems, v; cdma, hdr, gsm, wcdma, td, lte, nr, endc, restriction_nr,
                tac_nr, lte_voice);
        }
        Ok(())
    }
}
impl Operation<Network> for sub::GetIms {
    fn commit(d: &mut Network, v: &sub::Ims) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.ims = v.preference;
        }
        Ok(())
    }
}
macro_rules! current {
    ($m:ty,$name:ident) => {
        impl Operation<Network> for $m {
            fn commit(d: &mut Network, v: &Self::Output<'_>) -> Result<()> {
                if !d.changed.contains(Self::ID as u8) {
                    d.$name = *v;
                }
                Ok(())
            }
        }
    };
}
current!(nas::GetSignal, signal);
current!(sub::GetStandby, standby);
current!(sub::GetErrors, errors);
current!(sub::GetInfo, roles);
fn valid(plmn: nas::Plmn, three: Option<bool>) -> bool {
    plmn.mcc < 1000 && plmn.mnc < 1000 && (three != Some(false) || plmn.mnc < 100)
}
impl Operation<Network> for nas::RegisterNetwork {
    fn prepare(_: &mut Network, v: selection::Registration) -> Result<()> {
        match (v.action, v.target) {
            (selection::AUTOMATIC, None) => Ok(()),
            (selection::MANUAL, Some(t)) if valid(t.plmn, v.three) => Ok(()),
            _ => Err(CONFIG),
        }
    }
}
impl Operation<Network> for nas::Attach {
    fn prepare(_: &mut Network, v: selection::Attach) -> Result<()> {
        if matches!(v.action, None | Some(1 | 2)) {
            Ok(())
        } else {
            Err(CONFIG)
        }
    }
}
impl Operation<Network> for nas::SetSelection {
    fn prepare(_: &mut Network, v: selection::Set<'_>) -> Result<()> {
        if v.selection
            .is_some_and(|c| c.mode > 1 || c.mode == 1 && !valid(c.plmn, v.three))
        {
            return Err(CONFIG);
        }
        if let Some(list) = v.priority {
            let mut used = Bits::default();
            if list.iter().any(|r| !used.insert(r.to_le_bytes()[0])) {
                return Err(CONFIG);
            }
        }
        Ok(())
    }
}
impl Operation<Network> for nas::SetPreferred {
    fn prepare(_: &mut Network, v: selection::Preferences<'_>) -> Result<()> {
        if let Some(list) = v.preferred {
            if list.0.iter().any(|e| !valid(e.plmn, None)) {
                return Err(CONFIG);
            }
            if let Some(widths) = v.digits
                && (list.0.len() != widths.len()
                    || list
                        .0
                        .iter()
                        .zip(widths.iter())
                        .any(|(e, w)| e.plmn != w.plmn || !valid(e.plmn, Some(w.three))))
            {
                return Err(CONFIG);
            }
        }
        Ok(())
    }
}
simple!(Network:
    nas::Configure,
    nas::GetSupported,
    nas::GetStrength,
    nas::GetHome,
    nas::GetPreferred,
    nas::SetTechnology,
    nas::GetTechnology,
    nas::GetBands,
    nas::GetSelection,
    nas::GetOperator,
    nas::GetCells,
    nas::GetName,
    nas::SetSignal,
    nas::SetSignalV2,
    nas::GetChains,
    nas::GetCdmaPosition,
    nas::Search,
    nas::GetTime,
    nas::IncrementalScan,
    nas::GetDrx,
    nas::GetAggregation,
    nas::GetEndc,
    sub::GetMode,
    sub::GetRuntime,
    sub::GetModes,
    sub::SetStandby,
    sub::GetBroadcast,
    sub::UpdateIms,
    sub::SetReporting,
    sub::GetSib16
);

#[cfg(kani)]
#[kani::proof]
fn network_digit_limits() {
    let code = nas::Plmn {
        mcc: kani::any(),
        mnc: kani::any(),
    };
    let two = valid(code, Some(false));
    let three = valid(code, Some(true));
    assert_eq!(two, three && code.mnc <= 99);
    assert_eq!(three, code.mcc <= 999 && code.mnc <= 999);
    assert_eq!(valid(code, None), three);
}
