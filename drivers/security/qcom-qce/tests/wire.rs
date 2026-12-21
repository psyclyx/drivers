//! Wire properties and preflight validation.
use dma::bam::Descriptor;
use hw::{BusAddr, Segment, dma::HostDma, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_qce::{
    Config, Controller, Detected, Engines, Error, Invalid, Job, Operation, Unsupported,
    request::{Ccm, Cipher, Direction, Hash, HmacKey, Key, Mode, Sha, Size},
    wire::{self, Report},
};
const CFG: Config = Config::bam(0, 0x0020_0000);
const ID: Detected = Detected {
    version: 0x0503_0001,
    engines: Engines(0x1ff),
};
fn cipher<'a>(key: Key<'a>, mode: Mode<'a>) -> Operation<'a> {
    Operation::Cipher(Cipher {
        key,
        mode,
        direction: Direction::Encrypt,
    })
}
#[test]
fn rfc3610_vector_one() {
    // RFC 3610, section 8, packet vector 1. Compare CBC IV and
    // initial data counter before processing any plaintext.
    let nonce = [0, 0, 0, 3, 2, 1, 0, 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5];
    let v = wire::ccm(&nonce, 8, true, 23).unwrap();
    assert_eq!(
        u128::from_be_bytes(v.b0),
        0x5900_0000_0302_0100_a0a1_a2a3_a4a5_0017
    );
    assert_eq!(
        u128::from_be_bytes(v.a1),
        0x0100_0000_0302_0100_a0a1_a2a3_a4a5_0001
    );
    assert_eq!(v.a0[15], 0);
    assert_eq!(wire::prefix(0xff00), ([255, 254, 0, 0, 255, 0], 6));
    assert_eq!(wire::prefix(0xfeff), ([254, 255, 0, 0, 0, 0], 2));
    assert_eq!(wire::associated(65_514), Some(65_520));
    assert_eq!(wire::associated(65_515), None);
    assert_eq!(wire::workspace(usize::MAX), None);
    assert_eq!(
        wire::ccm(&nonce, 8, false, 65_536),
        Err(Error::Invalid(Invalid::Length))
    );
}
#[test]
fn bad_requests() {
    let raw = Key::Aes(&[0; 16]);
    let mode = Mode::Ctr(&[0; 16]);
    for (op, n, why) in [
        (cipher(Key::Aes(&[0; 24]), mode), 12, Invalid::Key),
        (cipher(Key::Des(&[0; 8]), mode), 12, Invalid::Mode),
        (cipher(raw, Mode::Cbc(&[0; 8])), 16, Invalid::Iv),
        (cipher(raw, Mode::Ecb), 31, Invalid::Length),
        (
            cipher(Key::Aes(&[0; 32]), Mode::Xts(&[0; 16], 0)),
            512,
            Invalid::Unit,
        ),
        (cipher(raw, Mode::Xts(&[0; 16], 512)), 512, Invalid::Key),
        (
            Operation::Hash(Hash {
                sha: Sha::Sha1,
                key: None,
                prior: None,
                last: false,
            }),
            63,
            Invalid::Length,
        ),
        (
            Operation::Hash(Hash {
                sha: Sha::Sha256,
                key: Some(HmacKey::Bytes(&[0; 65])),
                prior: None,
                last: true,
            }),
            64,
            Invalid::Key,
        ),
        (
            Operation::Ccm(Ccm {
                key: raw,
                nonce: &[1; 11],
                tag: 9,
                associated: &[],
                direction: Direction::Encrypt,
            }),
            32,
            Invalid::Tag,
        ),
    ] {
        assert_eq!(op.layout(&CFG, ID, n), Err(Error::Invalid(why)));
    }
    assert_eq!(
        cipher(Key::Hardware(Size::Aes128), mode).layout(&CFG, ID, 16),
        Err(Error::Unsupported(Unsupported::HardwareKey))
    );
    let dev = Detected {
        engines: Engines::NONE,
        ..ID
    };
    assert_eq!(
        cipher(raw, mode).layout(&CFG, dev, 16),
        Err(Error::Unsupported(Unsupported::Engine(1)))
    );
}
#[test]
fn aliases_and_fragments() {
    let op = cipher(Key::Aes(&[0; 16]), Mode::Ctr(&[0; 16]));
    let n = u32::from(wire::MAX_PACKET) + 1;
    let a = Segment::new(BusAddr(0x100_0000), n);
    let b = Segment::new(BusAddr(0x200_0000), n);
    let mut job = Job {
        operation: op,
        input: &[a],
        output: &[b],
    };
    let req = job.requirements(&CFG, ID).unwrap();
    assert_eq!((req.consumer, req.producer), (4, 3));
    let shifted = [Segment::new(a.addr.offset(1), n)];
    job.output = &shifted;
    assert_eq!(
        job.requirements(&CFG, ID),
        Err(Error::Invalid(Invalid::Overlap))
    );
    let dup = [a, a];
    job.input = &dup;
    assert_eq!(
        job.requirements(&CFG, ID),
        Err(Error::Invalid(Invalid::Overlap))
    );
    let invalid = [Segment::new(BusAddr(u64::MAX), n)];
    job.input = &invalid;
    assert_eq!(
        job.requirements(&CFG, ID),
        Err(Error::Invalid(Invalid::Segments))
    );
}
proptest! {
#[test]
fn ccm_domain(n in 0usize..24,tag in any::<u8>(),bytes in any::<u32>(),aad in any::<bool>()){
let got=wire::ccm(&[0xaa;24][..n],tag,aad,bytes);
let valid=(7..=13).contains(&n)&&(4..=16).contains(&tag)&&tag%2==0&&(bytes.leading_zeros() as usize+8*(15-n)>=32);
prop_assert_eq!(got.is_ok(),valid);
if let Ok(b)=got{
prop_assert_eq!(b.b0[0]&0x40!=0,aad);
prop_assert_eq!(&b.b0[1..=n],&[0xaa;24][..n]);
prop_assert_eq!(u128::from_be_bytes(b.a1),u128::from_be_bytes(b.a0)+1);
}
}
#[test]
fn aad(n in 0usize..70_000){
if let Some(actual)=wire::associated(n){
let expected=if n==0{0}else{(n+if n<0xff00{2}else{6}).next_multiple_of(16)};
prop_assert_eq!(usize::from(actual),expected);
prop_assert_eq!(wire::workspace(n),Some(wire::WORKSPACE+2*expected.next_multiple_of(64)));
}else{prop_assert!(n>65514);}
}
#[test]
fn truncated(bytes in proptest::collection::vec(any::<u8>(),0..256),off in any::<usize>(),n in any::<u8>()){
if let Ok(d)=Report::parse(&bytes[..],off,n){
prop_assert!(off<=bytes.len()&&bytes.len()-off>=128);
prop_assert_eq!(d.digest(),&bytes[off..off+usize::from(n)]);
}
}
}
#[test]
fn futures() {
    let hal = hw::NopHal::new();
    let mut slots = [[Descriptor::EMPTY; 8]; 2];
    let mut addr = 0;
    let buffers = slots.each_mut().map(|shadow| {
        addr += 4096;
        qcom_bam::Buffer::new(HostDma::new([0; 64], BusAddr(addr)), shadow)
    });
    let engine = qcom_bam::Controller::new(
        ZeroMmio,
        buffers,
        qcom_bam::Config::local(qcom_bam::Layout::V1_7, 0, 0, 1),
    )
    .unwrap();
    let mut c = Controller::new(
        ZeroMmio,
        engine,
        HostDma::new([0; wire::WORKSPACE], BusAddr(0x4000)),
        CFG,
    )
    .unwrap();
    let job = Job {
        operation: Operation::Cmac(Key::Aes(&[1; 32])),
        input: &[],
        output: &[],
    };
    let mut scratch = [Descriptor::EMPTY; 8];
    {
        let f = c.start(&hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.complete(&hal);
        hw::testing::assert_send(&f);
        println!("complete {}", size_of_val(&f));
    }
    {
        let f = c.execute(&hal, job, &mut scratch);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.stop(&hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
