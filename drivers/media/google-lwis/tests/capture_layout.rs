//! Channel numbering, exact register spacing and pointer encodings.
mod common;
use common::{FIRST, LAST, world};
use google_lwis::{
    Bank, Config, Controller, Error, Invalid, Kind, Notice, Register, Span, Width,
    zuma::{
        capture::{Layout, Pointer, Port, Status, Surface},
        isp_fe,
    },
};
use google_lwis_model::capture::block;
use hw::BusAddr;
use lwis::EventId;
use proptest::prelude::*;

#[test]
fn all_channel_banks() {
    let s = world();
    let ports = core::array::from_fn::<_, 30, _>(|i| Port::new(i as u8).unwrap());
    let layout = Layout::new(0, 0, &ports).unwrap();
    assert_eq!(layout.mask(), 0x3fff_ffff);
    assert_eq!(layout.count(), Layout::MAX);
    let mut banks = [Bank::EMPTY; Layout::MAX];
    let mut state = [0; Layout::MAX];
    let banks = layout.banks(&mut banks).unwrap();
    assert_eq!(banks[0].kind, Kind::Aggregate);
    assert_eq!(banks[0].registers.unwrap().source.offset, 0x8c);
    assert_eq!(banks[1].kind, Kind::Regular);
    assert_eq!(banks[1].registers.unwrap().mask, 0x11c);
    let mut events = 0;
    let mut counts = [0; 30];
    for bank in &banks[2..] {
        let Kind::Leaf { parent, bit } = bank.kind else {
            panic!()
        };
        assert_eq!(parent, 0);
        let i = usize::from(bit);
        let path = ports[i];
        let r = bank.registers.unwrap();
        let source = r.source.offset;
        let delta = if i < 28 {
            [4, 0x24, 0x38, 0x4c][counts[i]]
        } else {
            [0x30, 0x4c, 0x60][counts[i]]
        };
        assert_eq!(source, (i + 1) * 0x400 + delta);
        assert_eq!(r.reset, Some(source));
        assert_eq!(r.overflow, Some(source + 4));
        assert_eq!(r.mask, source + 12);
        counts[i] += 1;
        for b in 0..32 {
            if let Some(route) = bank.mapping.route(b) {
                let n = Notice {
                    id: EventId::irq(1, route.code),
                    critical: route.critical,
                    overflow: false,
                };
                let mut state = Status::default();
                assert!(state.observe(path, n));
                assert_eq!(state.failed(), route.critical || counts[i] == 1);
                assert!(!state.observe(ports[(i + 1) % ports.len()], n));
                events += 1;
            }
        }
    }
    assert_eq!(events, 28 * 25 + 2 * 9);
    assert_eq!(&counts[..28], &[4; 28]);
    assert_eq!(&counts[28..], &[3; 2]);
    Controller::new([block(s.mmio())], &mut state, Config::new(1, banks)).unwrap();
}

#[test]
fn channel_selection_and_appending() {
    assert_eq!(Port::image(7), None);
    assert_eq!(Port::phase(7), None);
    assert_eq!(Port::virtual_channel(14), None);
    assert_eq!(Port::reader(2), None);
    assert_eq!(Port::new(30), None);
    assert_eq!(Layout::new(0, 0, &[]), Err(Error::Invalid(Invalid::Paths)));
    assert!(Layout::new(0, 0, &[FIRST, FIRST]).is_err());
    assert!(Layout::new(0, 3, &[FIRST]).is_err());
    assert!(Layout::new(0, usize::MAX - 3, &[FIRST]).is_err());
    let layout = Layout::new(1, 0x800, &[LAST, FIRST]).unwrap();
    let mut banks = [Bank::EMPTY; 12];
    assert!(layout.append(&mut banks, usize::MAX).is_err());
    assert!(layout.append(&mut banks, 4).is_err());
    assert_eq!(banks, [Bank::EMPTY; 12]);
    assert_eq!(layout.append(&mut banks, 3), Ok(12));
    assert_eq!(banks[3].mapping.bits(), u64::from(FIRST.bit() | LAST.bit()));
    assert_eq!(
        banks[5].registers.unwrap().source,
        Register::dword(1, 0xc04)
    );
    assert_eq!(banks[11].kind, Kind::Leaf { parent: 3, bit: 29 });
    assert_eq!(
        banks[11].mapping.route(2).unwrap().code,
        isp_fe::CSIS_CORE_RDMA_ERR.base(1).unwrap() + 2
    );
}

#[test]
fn checked_width_and_padding() {
    let s = Surface::packed(5, 80, csi2::Raw::Bits10, 60, 18).unwrap();
    assert_eq!(s.bytes(), Ok(1440));
    assert!(Surface::packed(0, 74, csi2::Raw::Bits10, 60, 18).is_err());
    assert!(Surface::packed(0, 80, csi2::Raw::Bits10, 61, 18).is_err());
    assert!(Surface::packed(0, 80, csi2::Raw::Bits10, 0, 18).is_err());
    assert!(Surface::packed(usize::MAX, 80, csi2::Raw::Bits10, 60, 18).is_err());
    let span = Span::new(BusAddr(0xffff_fff0), 32, 0, 32).unwrap();
    let mut p = Pointer {
        low: Register::dword(0, 0),
        high: None,
        shift: 0,
    };
    assert!(p.encode(span).is_err());
    p.shift = 4;
    assert_eq!(p.encode(span), Ok([0x0fff_ffff, 0]));
    p.shift = 5;
    assert!(p.encode(span).is_err());
    p.shift = 0;
    p.high = Some(p.low);
    assert!(p.encode(span).is_err());
    p.high = Some(Register::new(0, 4, Width::W16));
    assert!(p.encode(span).is_err());
}

proptest! {
    #[test]
    fn mapping_round_trip(addr in any::<u64>(),size in 1usize..4096,shift in 0u8..32,wide in any::<bool>()){
        let low=Register::dword(0,0);
        let high=wide.then(||Register::dword(0,4));
        let pointer=Pointer{low,high,shift};
        if let Ok(span)=Span::new(BusAddr(addr),size,0,size){
            let last=addr+(size-1)as u64;
            let result=pointer.encode(span);
            prop_assert_eq!(result.is_ok(),addr.is_multiple_of(1<<shift)&&(wide||u32::try_from(last>>shift).is_ok()));
            if let Ok([l,h])=result{
                prop_assert_eq!(((u64::from(h)<<32)|u64::from(l))<<shift,addr);
            }
        }
    }

    #[test]
    fn bounds_on_channel_families(index in any::<u8>()){
        for (port,n,base) in [(Port::image(index),7,0),(Port::phase(index),7,7),(Port::virtual_channel(index),14,14),(Port::reader(index),2,28)]{
            prop_assert_eq!(port.is_some(),index<n);
            if let Some(p)=port{
                prop_assert_eq!(p.index(),index+base);
                prop_assert_eq!(Port::new(index+base),Some(p));
                prop_assert_eq!(p.reads(),base==28);
            }
        }
    }
}
