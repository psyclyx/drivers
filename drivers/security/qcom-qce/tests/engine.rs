//! Real paired descriptors and scripted hardware results.
mod common;
#[path = "engine/power.rs"]
mod power;
use common::{bring_up, config, fast, hash, submit, world, world_with};
use dma::bam::Descriptor;
use hw::{DmaBuffer, Mmio, Segment, time::us};
use qcom_qce::{
    Config, Error, Fault, Invalid, Job, Operation, Port, State, Unsupported, Wait, regs as r,
    request::{
        Authenc, Ccm, Cipher, Direction, F8, F9, Hash, HmacKey, Key, Mobile, Mode, Sha, Size, Tag,
    },
    wire,
};
use qcom_qce_model::{Injection, ModelConfig, Response, fixture};
fn block<'a>(key: Key<'a>, mode: Mode<'a>) -> Cipher<'a> {
    Cipher {
        key,
        mode,
        direction: Direction::Encrypt,
    }
}
fn reply(n: usize) -> Response {
    Response {
        data: vec![0x99; n],
        ..Default::default()
    }
}
#[test]
fn ciphers_and_tweak() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let tweak = core::array::from_fn(|i| i as u8);
    let key: [u8; 64] = core::array::from_fn(|i| i as u8);
    for (cipher, n) in [
        (block(Key::Aes(&key), Mode::Xts(&tweak, 512)), 1024),
        (block(Key::Aes(&key[..16]), Mode::Ctr(&tweak)), 13),
        (block(Key::Aes(&key[..32]), Mode::Cbc(&tweak)), 32),
        (block(Key::Aes(&key[..16]), Mode::Ecb), 16),
        (block(Key::Des(&[0x77; 8]), Mode::Cbc(&[0x88; 8])), 8),
        (block(Key::TripleDes(&[0x33; 24]), Mode::Ecb), 16),
        (block(Key::Pipe(Size::Aes128), Mode::Xts(&tweak, 16)), 16),
    ] {
        let report = submit(
            &s,
            &mut c,
            Operation::Cipher(cipher),
            &vec![1; n],
            Response {
                iv: tweak,
                ..reply(n)
            },
        )
        .unwrap();
        assert_eq!(report.iv, tweak);
        assert_eq!(report.digest(), []);
    }
    s.with_device(|d, _| {
        let f = d.frames();
        assert_eq!(f[0].pipe, 4);
        assert_eq!(f[0].get(r::CRYPTO_ENCR_XTS_DU_SIZE_REG), Some(512));
        assert_eq!(f[0].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x4d2));
        assert_eq!(f[0].get(r::CRYPTO_ENCR_KEY0_REG), Some(0x0001_0203));
        assert_eq!(f[0].get(r::CRYPTO_ENCR_XTS_KEY0_REG), Some(0x2021_2223));
        assert_eq!(f[0].get(r::CRYPTO_CNTR0_IV0_REG), Some(0x0f0e_0d0c));
        assert_eq!(f[1].get(r::CRYPTO_CNTR0_IV0_REG), Some(0x0001_0203));
        assert_eq!(f[2].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x452));
        assert_eq!(f[3].get(r::CRYPTO_CNTR0_IV0_REG), None);
        assert_eq!(f[4].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x441));
        assert_eq!(f[5].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x409));
        assert_eq!(f[6].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x84c2));
        assert_eq!(f[6].get(r::CRYPTO_ENCR_KEY0_REG), None);
        assert_eq!(f[6].get(r::CRYPTO_ENCR_XTS_KEY0_REG), None);
    });
    s.run(c.stop(&s)).unwrap();
    let (_, workspace) = c.into_buffers();
    let mut bytes = vec![1; wire::WORKSPACE];
    workspace.sync_for_cpu(0, bytes.len());
    workspace.read_bytes(0, &mut bytes);
    assert!(bytes.iter().all(|v| *v == 0));
}
#[test]
fn hashes() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let first = Hash {
        sha: Sha::Sha256,
        key: Some(HmacKey::Bytes(b"odd")),
        prior: None,
        last: false,
    };
    let report = submit(
        &s,
        &mut c,
        Operation::Hash(first),
        &[0x77; 64],
        Response {
            digest: [0x66; 32],
            count: [64, 2],
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(report.byte_count, [64, 2]);
    let next = Hash {
        prior: Some(&report),
        last: true,
        ..first
    };
    submit(
        &s,
        &mut c,
        Operation::Hash(next),
        &[1, 2, 3],
        Response::default(),
    )
    .unwrap();
    let sha1 = Hash {
        key: None,
        sha: Sha::Sha1,
        last: true,
        ..first
    };
    let result = submit(&s, &mut c, Operation::Hash(sha1), &[], Response::default()).unwrap();
    assert_eq!(result.digest().len(), 20);
    submit(
        &s,
        &mut c,
        Operation::Cmac(Key::Aes(&[0xa5; 32])),
        &[1; 3],
        Response::default(),
    )
    .unwrap();
    submit(&s, &mut c, hash(), &[0x2a; 64], Response::default()).unwrap();
    s.with_device(|d, _| {
        let f = d.frames();
        assert_eq!(f[0].get(r::CRYPTO_AUTH_IV0_REG), Some(0x6a09_e667));
        assert_eq!(f[0].get(r::CRYPTO_AUTH_KEY0_REG), Some(0x6f64_6400));
        assert_eq!(f[0].get(r::CRYPTO_AUTH_KEY0_REG.at(15, 4)), Some(0));
        assert_eq!(f[0].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0002_0241));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_IV0_REG), Some(0x6666_6666));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_BYTECNT0_REG), Some(64));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_BYTECNT0_REG.at(1, 4)), Some(2));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0001_0241));
        assert_eq!(f[2].input, [0; 64]);
        assert_eq!(f[2].get(r::CRYPTO_AUTH_SEG_SIZE_REG), Some(0));
        assert_eq!(f[2].get(r::CRYPTO_AUTH_IV0_REG), Some(0x6745_2301));
        assert_eq!(f[3].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0003_1e52));
        assert_eq!(
            f[3].get(r::CRYPTO_AUTH_KEY0_REG.at(7, 4)),
            Some(0xa5a5_a5a5)
        );
        assert_eq!(f[4].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0003_0201));
    });
}
#[test]
fn detached_authentication() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let mut req = Authenc {
        cipher: block(Key::Aes(&[1; 16]), Mode::Cbc(&[3; 16])),
        sha: Sha::Sha1,
        auth_key: &[2; 20],
        associated: 8,
        tag: Tag::Generate(12),
    };
    let response = Response {
        digest: [7; 32],
        ..reply(24)
    };
    let report = submit(
        &s,
        &mut c,
        Operation::Authenc(req),
        &[5; 24],
        response.clone(),
    )
    .unwrap();
    assert_eq!(report.digest(), [7; 12]);
    req.cipher.direction = Direction::Decrypt;
    req.tag = Tag::Verify(&[6; 12]);
    assert!(matches!(
        submit(
            &s,
            &mut c,
            Operation::Authenc(req),
            &[8; 24],
            response.clone()
        ),
        Err(Error::Device(Fault::Authentication))
    ));
    req.tag = Tag::Verify(report.digest());
    submit(&s, &mut c, Operation::Authenc(req), &[8; 24], response).unwrap();
    s.with_device(|d, _| {
        let f = d.frames();
        assert_eq!(f[0].get(r::CRYPTO_ENCR_SEG_START_REG), Some(8));
        assert_eq!(f[0].get(r::CRYPTO_ENCR_SEG_SIZE_REG), Some(16));
        assert_eq!(f[0].get(r::CRYPTO_AUTH_SEG_SIZE_REG), Some(24));
        assert_eq!(f[0].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0003_4041));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_SEG_CFG_REG), Some(0x0003_0041));
    });
}
#[test]
fn ccm() {
    for (version, direct) in [
        (0x0503_0000, false),
        (0x0503_0001, false),
        (0x0503_0000, true),
    ] {
        let s = world_with(ModelConfig {
            version,
            ..Default::default()
        });
        let m = s.mmio();
        let mut slots = fixture::EMPTY;
        let cfg = if direct { Config::direct(3) } else { config() };
        let mut c = fixture::bind(&s, &m, &mut slots, cfg, 32);
        s.run(c.start(&s)).unwrap();
        let req = Ccm {
            key: Key::Aes(&[3; 32]),
            nonce: &[0x55; 13],
            associated: b"hello",
            tag: 8,
            direction: Direction::Encrypt,
        };
        submit(&s, &mut c, Operation::Ccm(req), &[1; 20], reply(28)).unwrap();
        let verify = Operation::Ccm(Ccm {
            direction: Direction::Decrypt,
            ..req
        });
        submit(&s, &mut c, verify, &[2; 28], reply(20)).unwrap();
        s.with_device(|d, _| d.inject(Injection::Status(0x8000_0000)));
        assert!(matches!(
            submit(&s, &mut c, verify, &[3; 28], reply(20)),
            Err(Error::Device(Fault::Authentication))
        ));
        s.with_device(|d, _| {
            let f = d.frames();
            assert_eq!(
                f.len(),
                if version == 0x0503_0000 && !direct {
                    5
                } else {
                    3
                }
            );
            assert_eq!(&f[0].input[..7], b"\0\x05hello");
            assert_eq!(&f[0].input[7..16], [0; 9]);
            assert_eq!(&f[0].input[16..], [1; 20]);
            assert_eq!(f[0].get(r::CRYPTO_AUTH_INFO_NONCE0_REG), Some(0x5955_5555));
            assert_eq!(
                f[0].get(r::CRYPTO_AUTH_INFO_NONCE0_REG.at(3, 4)),
                Some(0x5555_0014)
            );
            assert_eq!(
                f[0].get(r::CRYPTO_CNTR0_IV0_REG.at(3, 4)),
                Some(0x5555_0001)
            );
            assert_eq!(
                f[0].get(r::CRYPTO_ENCR_CCM_INT_CNTR0_REG.at(3, 4)),
                Some(0x5555_0000)
            );
            assert_eq!(f[1].get(r::CRYPTO_AUTH_SEG_SIZE_REG), Some(36));
            assert_eq!(f[1].get(r::CRYPTO_ENCR_SEG_SIZE_REG), Some(28));
            assert_eq!(d.violations(), 0);
        });
    }
}
#[test]
fn radio() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    for algorithm in [Mobile::Kasumi, Mobile::Snow3g] {
        let f8 = F8 {
            algorithm,
            key: &[1; 16],
            count: 42,
            downlink: true,
            bearer: 7,
            packets: 2,
            start: 3,
            length: 22,
        };
        let f9 = F9 {
            algorithm,
            key: &[2; 16],
            count: 31,
            fresh: 3,
            downlink: false,
            last_bits: 7,
        };
        submit(&s, &mut c, Operation::F8(f8), &[2; 50], reply(50)).unwrap();
        let out = submit(
            &s,
            &mut c,
            Operation::F9(f9),
            &[1; 25],
            Response {
                digest: [8; 32],
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(out.digest(), [8; 4]);
    }
    s.with_device(|d, _| {
        let f = d.frames();
        assert_eq!(f[0].get(r::CRYPTO_CNTR0_IV0_REG), Some(42));
        assert_eq!(
            f[0].get(r::CRYPTO_CNTR0_IV0_REG.at(1, 4)),
            Some(0x0002_0007)
        );
        assert_eq!(f[0].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x0001_0004));
        assert_eq!(f[1].get(r::CRYPTO_AUTH_IV0_REG.at(4, 4)), Some(7));
        assert_eq!(f[2].get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x0001_0005));
        assert_eq!(f[3].get(r::CRYPTO_AUTH_BYTECNT0_REG), Some(3));
        assert_eq!(f[3].get(r::CRYPTO_AUTH_BYTECNT0_REG.at(1, 4)), Some(31));
    });
}
#[test]
fn interrupted_transfer() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let mut scratch = [Descriptor::EMPTY; 8];
    let job = Job {
        input: &[],
        output: &[],
        operation: hash(),
    };
    s.with_device(|d, _| {
        d.respond(Response::default());
        d.inject(Injection::Hold);
    });
    assert!(
        s.run_within(us(4), c.execute(&s, job, &mut scratch))
            .is_none()
    );
    assert!(c.busy());
    assert_eq!(
        c.submit(&s, job, &mut scratch),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(matches!(
        s.run(c.complete(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Transfer,
            ..
        })
    ));
    s.with_device(|d, _| d.release());
    s.run(c.complete(&s)).unwrap();
    assert!(!c.busy());
    s.with_device(|d, _| {
        d.respond(Response::default());
        d.inject(Injection::Short);
    });
    assert!(matches!(
        s.run(c.execute(&s, job, &mut scratch)),
        Err(Error::Device(Fault::Short))
    ));
    assert!(c.busy());
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::NeedsReset);
    assert!(s.run(c.start(&s)).is_err());
    let (_, buffer) = c.after_reset(&s);
    assert_eq!(buffer.read_u32_le(0), 0);
}
#[test]
fn hardware_errors() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let response = Response {
        status: 1 << 14,
        detail: 7,
        ..Default::default()
    };
    assert!(matches!(
        submit(&s, &mut c, hash(), &[1; 23], response),
        Err(Error::Device(Fault::Engine {
            status: 0x4002,
            detail: 7
        }))
    ));
    assert!(!c.busy());
    s.with_device(|d, _| d.vanish());
    assert!(matches!(
        submit(&s, &mut c, hash(), &[2], Response::default()),
        Err(Error::Gone)
    ));
}
#[test]
fn discovery_and_key_sources() {
    let s = world_with(ModelConfig {
        version: 0x0401_0000,
        ..Default::default()
    });
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = fixture::bind(&s, &m, &mut slots, config(), 0);
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Unsupported(Unsupported::Revision(_)))
    ));
    let s = world();
    let m = s.mmio();
    let cfg = Config {
        hardware_key: true,
        ..config()
    };
    let mut c = fixture::bind(&s, &m, &mut slots, cfg, 0);
    s.run(c.start(&s)).unwrap();
    let key = Key::Hardware(Size::Aes256);
    submit(
        &s,
        &mut c,
        Operation::Cipher(block(key, Mode::Ctr(&[3; 16]))),
        &[3; 19],
        reply(19),
    )
    .unwrap();
    s.with_device(|d, _| {
        let f = &d.frames()[0];
        assert!(f.hardware);
        assert_eq!(f.get(r::CRYPTO_ENCR_SEG_CFG_REG), Some(0x4492));
        assert_eq!(f.get(r::CRYPTO_ENCR_KEY0_REG), None);
    });
}
#[test]
fn scatter_in_place() {
    let s = world();
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let mut c = bring_up(&s, &m, &mut slots);
    let mut payload = s.alloc(33, 8);
    payload.write_bytes(0, &[7; 33]);
    payload.sync_for_device(0, 33);
    let seg = |off, len| Segment::new(payload.bus_addr_at(off), len);
    s.with_device(|d, _| d.respond(reply(33)));
    let op = Operation::Cipher(block(Key::Aes(&[1; 16]), Mode::Ctr(&[1; 16])));
    let job = Job {
        operation: op,
        input: &[seg(0, 11), seg(11, 22)],
        output: &[seg(0, 12), seg(12, 21)],
    };
    let mut scratch = [Descriptor::EMPTY; 8];
    assert_eq!(
        c.submit(&s, job, &mut scratch[..6]),
        Err(Error::Invalid(Invalid::Capacity))
    );
    s.run(c.execute(&s, job, &mut scratch)).unwrap();
    payload.sync_for_cpu(0, 33);
    assert_eq!(payload.read_u8(0), 0x99);
    s.with_device(|d, _| assert_eq!(d.frames()[0].input, [7; 33]));
}
/// Command elements carry 18 address bits on version 6, the core
/// gates its own clocks and the key slot is always selected.
#[test]
fn sm8850() {
    let s = world_with(ModelConfig {
        version: 0x0600_0000,
        base: 0x01de_0000,
        ..Default::default()
    });
    let m = s.mmio();
    let mut slots = fixture::EMPTY;
    let cfg = Config {
        timeouts: fast(),
        ..Config::SM8850
    };
    let mut c = fixture::bind(&s, &m, &mut slots, cfg, 32);
    let id = s.run(c.start(&s)).unwrap();
    assert!(id.auto_shutdown() && !id.delayed_mac());
    assert_eq!(m.read(r::CRYPTO_PWR_CTRL), 1);
    submit(
        &s,
        &mut c,
        Operation::Cipher(block(Key::Aes(&[7; 32]), Mode::Ctr(&[3; 16]))),
        &[3; 48],
        reply(48),
    )
    .unwrap();
    submit(&s, &mut c, hash(), &[1; 64], Response::default()).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.frames().len(), 2);
        for f in d.frames() {
            assert_eq!(f.get(r::CRYPTO_KM_KEY_INDEX), Some(0));
            assert_eq!(f.get(r::CRYPTO_PWR_CTRL), Some(1));
        }
        assert_eq!(d.violations(), 0);
    });
    // An aperture that wraps in 18 bits cannot be addressed.
    let cfg = Config {
        port: Port::Bam { base: 0x01d3_0000 },
        ..cfg
    };
    let mut c = fixture::bind(&s, &m, &mut slots, cfg, 32);
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Invalid(Invalid::Address))
    ));
}
