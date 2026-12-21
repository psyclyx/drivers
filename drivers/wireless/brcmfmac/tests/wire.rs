//! Independent firmware, channel, command and malformed-event examples.
use brcmfmac::{
    Download, Image, Invalid, Quirks,
    wire::{
        firmware::{self, variables},
        ipc::addressable,
        message::{Cursor, Submission, kind},
        wl::{
            Request, channel,
            event::{Event, Kind, Mask},
            scan::{Bss, Results},
            security::{Install, Key, Master, Settings},
        },
    },
};
use hw::{BusAddr, ByteSource, Segment};
use proptest::prelude::*;
use wlan::{
    Band, Channel, Definition, Width,
    rsn::{self, akm, cipher},
};

#[test]
fn reverse_package_and_nvram() {
    let mut blob = Vec::new();
    for (id, unit) in [(1u32, &b"firmware"[..]), (2, &b"sig"[..]), (3, &b"x"[..])] {
        blob.extend(unit);
        blob.extend((unit.len() as u32).to_le_bytes());
        blob.extend(id.to_le_bytes());
    }
    let len = blob.len() as u32 + 8;
    for n in [0u32, 1, len, 0xdead_2bad, 0xfee1_dead] {
        blob.extend(n.to_le_bytes());
    }
    let image = Image::package(&blob).unwrap();
    assert_eq!(image.firmware, b"firmware");
    assert_eq!(image.signature, Some(&b"sig"[..]));
    let mut buf = [0x33; 64];
    let nvram = variables(b"# comment\nregion=x\r\na=b#tail\n", &mut buf).unwrap();
    assert_eq!(&nvram[..13], b"region=x\0a=b\0");
    assert_eq!(nvram.len() % 4, 0);
    let download = Download {
        image,
        nvram,
        entropy: &[0; 128],
    };
    let layout = download.layout(true).unwrap();
    let signed = layout.signed.unwrap();
    assert!(
        signed.end() < signed.map()
            && signed.map() < signed.status()
            && signed.status() < signed.signature()
    );
    let memory = signed.encode();
    assert_eq!(memory.u32_at(5 * 8), firmware::RAM_BASE);
    assert_eq!(memory.u32_at(5 * 8 + 4), firmware::RAM_BASE + 8);
    assert_eq!(memory.u32_at(6 * 8), signed.signature());
    assert_eq!(memory.u32_at(6 * 8 + 4), signed.signature() + 4);
    assert_eq!(
        layout.token,
        firmware::checked_length((nvram.len() / 4) as u16)
    );
    for i in 0..blob.len() {
        assert!(Image::package(&blob[..i]).is_err());
    }
    blob[8 + 4] = 2;
    assert_eq!(Image::package(&blob), Err(Invalid::Firmware.into()));
}

#[test]
fn chip_revisions_and_overlapping_320_mhz_centers() {
    assert!(Quirks::detected(2, 128).contains(Quirks::KICKSTART | Quirks::NO_SECURITY_STATUS));
    assert_eq!(Quirks::detected(7, 130), Quirks::DAR_COLD_BOOT);
    for pcie in [64, 67, 68, 72, 73, 74, 127, 128, 129, 130, 255] {
        let quirks = Quirks::detected(7, pcie);
        assert_eq!(quirks.contains(Quirks::DAR_COLD_BOOT), pcie >= 68);
        assert_eq!(
            quirks.contains(Quirks::NO_SECURITY_STATUS),
            pcie < 74 || pcie == 128
        );
    }
    let six = |n| Channel::new(Band::Ghz6, n).unwrap();
    let wide = Definition::new(six(93), six(63), None, Width::Mhz320, 0).unwrap();
    assert_eq!(channel::encode(wide), Ok(0x4784));
    assert_eq!(channel::decode(0x4784), Ok(wide));
    assert!(channel::decode(0x4783).is_err());
    let five = |n| Channel::new(Band::Ghz5, n).unwrap();
    let both = Definition::new(five(44), five(42), Some(five(106)), Width::Mhz80P80, 0).unwrap();
    assert_eq!(channel::encode(both), Ok(0xf220));
    assert_eq!(channel::decode(0xf220), Ok(both));
}

#[test]
fn malformed_security_settings_fail_before_installation() {
    let mut ie = [0; 22];
    ie[0] = 48;
    ie[1] = rsn::write(cipher::CCMP, cipher::CCMP, akm::SAE, 0, None, &mut ie[2..]).unwrap() as u8;
    assert_eq!(Settings::association(&ie), Err(Invalid::Security.into()));
    ie[20] = 0xc0;
    assert_eq!(Settings::association(&ie).unwrap().auth, 3);
    ie[13] = 7;
    assert_eq!(Settings::association(&ie), Err(Invalid::Security.into()));
    let key = Key {
        index: 4,
        peer: None,
        install: Some(Install {
            cipher: cipher::CCMP,
            bytes: &[0; 16],
            sequence: None,
        }),
    };
    let mut bytes = [0; Key::LEN];
    assert_eq!(key.encode(&mut bytes), Err(Invalid::Security.into()));
    let remove = Key {
        install: None,
        ..key
    };
    remove.encode(&mut bytes).unwrap();
    assert_eq!(bytes[0], 4);
    assert!(bytes[1..].iter().all(|&b| b == 0));
    let mut master = [0; Master::LEN];
    assert!(Master::Passphrase(b"short").encode(&mut master).is_err());
    Master::Sae(&[4; 256]).encode(&mut master).unwrap();
    assert_eq!(&master[..4], &[0, 1, 2, 0]);
}

#[test]
fn event_mask_and_length_checks() {
    let mut mask = Mask::EMPTY;
    mask.set(Kind::LINK, true).unwrap();
    mask.set(Kind::MLO_LINK_INFO, true).unwrap();
    assert_eq!(mask.encode(true)[6], 1);
    assert_eq!(mask.encode(false)[29], 8);
    assert!(mask.set(Kind(224), true).is_err());
    let mut bytes = [0; 79];
    bytes[12..16].copy_from_slice(&[0x88, 0x6c, 0x80, 1]);
    bytes[18..26].copy_from_slice(&[0, 0, 0x10, 0x18, 0, 1, 0, 2]);
    bytes[31] = 54;
    bytes[47] = 5;
    bytes[72..77].copy_from_slice(&[3, 1, 0, 7, 4]);
    assert_eq!(
        Event::parse(&bytes)
            .unwrap()
            .interface_change()
            .unwrap()
            .bss,
        7
    );
    assert!(Event::parse(&bytes[..76]).is_err());
    bytes[44..48].fill(0xff);
    assert_eq!(Event::parse(&bytes), Err(Invalid::Event.into()));
    let mut record = [0; 128];
    record[0] = 115;
    record[4] = 128;
    record[72..74].copy_from_slice(&0xd024u16.to_le_bytes());
    record[116] = 126;
    record[120] = 2;
    assert_eq!(Bss::parse(&record).unwrap().ies, &[0, 0]);
    record[127] = 2;
    assert!(Bss::parse(&record).is_err());
    record[120..124].fill(0xff);
    assert!(Bss::parse(&record).is_err());
}

proptest! {
    #[test]
    fn verification_fields(status in any::<i32>(), stage in any::<u16>(), failed in any::<u16>(), counters in any::<[u32;8]>()){
        let mut words=[0;40];
        words[0..4].copy_from_slice(&status.to_le_bytes());
        words[4..6].copy_from_slice(&stage.to_le_bytes());
        words[6..8].copy_from_slice(&failed.to_le_bytes());
        for (i,w) in counters.iter().enumerate(){
            words[8+4*i..12+4*i].copy_from_slice(&w.to_le_bytes());
        }
        let v=firmware::Verification::decode(&words);
        prop_assert_eq!((v.status,v.stage,v.failed_bytes),(status,stage,failed));
        prop_assert_eq!([v.allocated,v.peak,v.total,v.freed,v.allocations,v.peak_allocations,v.largest,v.failures],counters);
    }

    #[test]
    fn dma_ranges_do_not_wrap(base in any::<u64>(),bytes in any::<u32>(),bits in 1u8..=64){
        let valid=bytes!=0&&u128::from(base)+u128::from(bytes)<=(1u128<<bits);
        prop_assert_eq!(addressable(base,bytes as usize,bits),valid);
    }
    #[test]
    fn channel_inverts_accepted_values(raw in any::<u16>()){
        if let Ok(c)=channel::decode(raw){
            prop_assert_eq!(channel::encode(c),Ok(raw));
        }
    }
    #[test]
    fn dispatch_ignores_malformed_envelopes(bytes in prop::collection::vec(any::<u8>(),0..260)){
        if let Ok(event)=Event::parse(&bytes){
            prop_assert!(event.data.len()+72<=bytes.len());
        }
        if let Ok(results)=Results::parse(&bytes){
            let count=results.len();
            prop_assert_eq!(results.count(),count);
        }
        if let Ok(image)=Image::package(&bytes){
            prop_assert!(image.firmware.len()<bytes.len());
        }
    }
    #[test]
    fn indexed_iovar_and_descriptor(index in any::<u32>(),input in prop::collection::vec(any::<u8>(),0..90),
        id in any::<u32>(),addr in any::<u64>(),len in any::<u16>()){
        let mut bytes=[0;128];
        let n=Request::set("x",&input).indexed(index).encode(&mut bytes).unwrap();
        prop_assert_eq!(&bytes[..9],b"bsscfg:x\0");
        prop_assert_eq!(bytes.u32_at(9),index);
        prop_assert_eq!(&bytes[13..n],input.as_slice());
        let mut msg=Submission::post(kind::RX,id,Segment::new(BusAddr(addr),len.into()));
        msg.position(Cursor::FIRST);
        prop_assert_eq!(&msg.0[..4],&[17,0,0x80,1]);
        prop_assert_eq!(msg.0.u32_at(4),id);
        prop_assert_eq!(msg.0.u16_at(10),len);
        prop_assert_eq!(msg.0.u64_at(24),addr);
    }
}
