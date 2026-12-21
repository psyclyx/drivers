//! Synthetic firmware generated independently from each binary layout.
use ect::{Clock, Ect, Error, Level, Limits, STEP_UV};
use ect_model::{image, index, name, words};
use proptest::prelude::*;
fn block(revision: u32, entry: Vec<u8>) -> Vec<u8> {
    ect_model::block(revision, &[("x", entry)])
}
fn domain(revision: u32) -> Vec<u8> {
    let mut d = words(&[850_000, 400_000]);
    if revision >= 2 {
        d.extend(words(&[1, 0]));
    }
    if revision >= 3 {
        d.extend(words(&[2]));
    }
    d.extend(words(&[2, 2]));
    if revision >= 3 {
        d.extend(words(&[0x4000, 0x8000]));
    } else {
        d.extend(name("pll0"));
        d.extend(name("mux"));
    }
    d.extend(words(&[850_000, 1, 400_000, 0, 31, 2, 26, 5]));
    block(revision, d)
}
#[test]
fn dvfs() {
    for revision in 1..=3 {
        let raw = image(&[
            ("DVFS", domain(revision)),
            ("PLL", block(1, words(&[4, 1, 850_000, 1, 66, 2, 0xffff]))),
            ("MINLOCK", block(1, words(&[2, 12, 6, 10, 4]))),
        ]);
        let t = Ect::new(&raw).unwrap();
        assert_eq!(t.version, *b"1010");
        assert!(t.names().eq(["DVFS", "PLL", "MINLOCK"]));
        assert!(t.block("DVFS").unwrap().names().unwrap().eq(["x"]));
        let d = t.calibrated("x", 0).unwrap();
        assert_eq!(
            d.limits,
            Limits {
                minimum: 400_000,
                maximum: 850_000,
                boot: (revision >= 2).then_some(400_000),
                resume: (revision >= 2).then_some(850_000)
            }
        );
        assert_eq!(
            d.clock(1).unwrap(),
            if revision >= 3 {
                Clock::Address(0x8000)
            } else {
                Clock::Name("mux")
            }
        );
        assert_eq!(d.clock(2), Err(Error::Index));
        assert_eq!(
            d.levels().nth(1),
            Some(Level {
                khz: 400_000,
                enabled: false
            })
        );
        assert_eq!(d.values.get(1, 0), Ok(26));
        assert_eq!(d.values.get(2, 0), Err(Error::Index));
        assert_eq!(d.values.get(0, 2), Err(Error::Index));
        let pll = t.pll("x").unwrap();
        assert_eq!(pll.kind, 4);
        assert_eq!(pll.ratios().next().unwrap().k, 0xffff);
        assert_eq!(t.locks("x").unwrap().nth(1).unwrap().sub, 4);
    }
}
#[test]
fn minmax() {
    let minmax = words(&[6, 2, 1, 2, 450, 900, 850, 500, 2, 3, 400, 850, 400, 850]);
    let raw = image(&[
        ("DVFS", domain(3)),
        ("GEN", index(words(&[1, 0]), &[("MINMAX_x", minmax)])),
    ]);
    let t = Ect::new(&raw).unwrap();
    let first = t.calibrated("x", 2).unwrap();
    assert_eq!(
        first.limits,
        Limits {
            minimum: 450_000,
            maximum: 900_000,
            boot: Some(850_000),
            resume: None
        }
    );
    assert_eq!(
        t.calibrated("x", 1).unwrap().limits,
        t.dvfs("x").unwrap().limits
    );
    assert_eq!(t.parameters("MINMAX_x").unwrap().get(1, 2), Ok(400));
}
#[test]
fn thermal() {
    let pid = [
        words(&[2, 15, 40, 2]),
        name("k_i"),
        name("i_max"),
        words(&[23, 40]),
    ]
    .concat();
    let raw = image(&[
        ("MR4", words(&[1, 0, 1, 6, 200, 100, 32, 1000, 1])),
        (
            "THERMAL",
            block(1, words(&[2, 30, 40, 700, 0, 0, 40, 50, 400, 1, 2])),
        ),
        ("PIDTM", block(1, pid)),
        ("BIN", block(1, vec![3, 0, 0, 0, 9, 8, 7, 0])),
    ]);
    let t = Ect::new(&raw).unwrap();
    let p = t.pid("x").unwrap();
    assert!(p.temperatures.iter().eq([15, 40]));
    assert_eq!(p.parameter("i_max"), Ok(40));
    assert_eq!(p.parameter("i"), Err(Error::Missing));
    let r = t.thermal("x").unwrap().nth(1).unwrap();
    assert_eq!((r.lower, r.maximum, r.flags), (40, 400, 2));
    let r = t.mr4().unwrap().next().unwrap();
    assert_eq!((r.level, r.period, r.trip), (6, 1000, 1));
    assert_eq!(t.binary("x").unwrap(), [9, 8, 7]);
}
#[test]
fn timing() {
    for revision in 2..=3 {
        let mut body = words(&[revision, 1, 1, 32]);
        if revision == 3 {
            body.extend(words(&[7]));
        }
        body.extend(words(&[
            if revision == 3 { 24 } else { 20 },
            2,
            2,
            10,
            20,
            30,
            40,
        ]));
        let new = words(&[1, 0, 1, 65, 3, 24, 2, 1, 2, 0x1234, 0x4567, 0x89ab, 0xcdef]);
        let raw = image(&[("TIMING", body), ("NEWTIME", new)]);
        let t = Ect::new(&raw).unwrap();
        assert_eq!(
            t.timing(if revision == 3 { 0x0007_0000_0020 } else { 32 })
                .unwrap()
                .get(1, 1),
            Ok(40)
        );
        let n = t.new_timing(0x0003_0000_0041).unwrap();
        assert_eq!(n.dimensions(), (2, 1));
        assert_eq!(n.get(1, 0), Ok(0xcdef_0000_89ab));
        assert_eq!(n.get(0, usize::MAX), Err(Error::Index));
    }
}
#[test]
fn versioned() {
    for rev in 1..=3 {
        let mut asv = words(&[3, 1, 2, 400_000]);
        let mut rcc = asv.clone();
        for v in 0..2 {
            asv.extend(words(&[v]));
            rcc.extend(words(&[v]));
            if rev >= 2 {
                asv.extend(words(&[0, u32::MAX, v]));
            }
            if rev >= 3 {
                asv.extend([2, 4, 6 + v as u8]);
            } else {
                asv.extend(words(&[2 * STEP_UV, 4 * STEP_UV, (6 + v) * STEP_UV]));
            }
            if rev >= 2 {
                rcc.extend([1, 2, 3 + v as u8]);
            } else {
                rcc.extend(words(&[1, 2, 3 + v]));
            }
        }
        let raw = image(&[
            ("ASV", block(rev, asv)),
            ("RCC", block(rev, rcc)),
            ("MARGIN", block(1, words(&[3, 1, 0, 0, 37]))),
        ]);
        let t = Ect::new(&raw).unwrap();
        let a = t.asv("x").unwrap();
        assert_eq!((a.groups(), a.len(), a.levels().len()), (3, 2, 1));
        assert_eq!(a.voltage(2).unwrap_err(), Error::Index);
        assert_eq!(a.compensation(0).unwrap_err(), Error::Mode);
        assert_eq!(a.voltage(0).unwrap().enabled(0), Ok(rev == 1));
        let v = a.voltage(1).unwrap();
        assert_eq!(v.boot, (rev >= 2).then_some(0));
        assert_eq!(v.resume, None);
        assert_eq!(v.version, 1);
        assert_eq!(
            v.uv(0, 2, Some(t.margin("x").unwrap())),
            Ok(7 * STEP_UV + 37)
        );
        assert_eq!(v.uv(0, 3, None), Err(Error::Index));
        assert_eq!(
            t.rcc("x").unwrap().compensation(1).unwrap().code(0, 2),
            Ok(4)
        );
    }
}
#[test]
fn malformed() {
    let mut raw = image(&[
        ("BIN", block(1, words(&[4, 19]))),
        ("BIN", block(1, words(&[4, 21]))),
    ]);
    for n in 0..raw.len() {
        assert!(Ect::new(&raw[..n]).is_err());
    }
    assert_eq!(Ect::new(&raw).unwrap().binary("x"), Err(Error::Duplicate));
    raw[23] = 1;
    assert_eq!(Ect::new(&raw).unwrap_err(), Error::Name);
    raw[23] = 0;
    raw[24..28].fill(0);
    assert_eq!(Ect::new(&raw).unwrap_err(), Error::Offset);
    let raw = image(&[
        ("PLL", block(1, words(&[1, 1, 1, 2, 3, 4, 5]))),
        ("BIN", block(1, words(&[12, 0]))),
    ]);
    assert_eq!(Ect::new(&raw).unwrap().binary("x"), Err(Error::Short));
    let mut raw = image(&[("DVFS", domain(3))]);
    let len = raw.len() - 4;
    raw[8..12].copy_from_slice(&(len as u32).to_le_bytes());
    assert_eq!(Ect::new(&raw).unwrap().dvfs("x").unwrap_err(), Error::Short);
}
proptest! {
    #[test]
    fn compact(steps: [u8; 6], adjust:[u8;6]){
        let asv=[words(&[2,3,1,100,200,300,7,2,0,1,1,0]),steps.to_vec()].concat();
        let margin=[words(&[2,3]),adjust.to_vec()].concat();
        let raw=image(&[("ASV",block(3,asv)),("MARGIN",block(2,margin))]);
        let t=Ect::new(&raw).unwrap();
        let v=t.asv("x").unwrap().voltage(0).unwrap();
        let trim=t.margin("x").unwrap();
        for i in 0..6{
            let expected=(u32::from(steps[i])+u32::from(adjust[i]))*6250;
            prop_assert_eq!(v.uv(i/2,i%2,Some(trim)),Ok(expected));
        }
    }
    #[test]
    fn names_and_sizes(key in "[a-z0-9_]{1,17}", bytes in proptest::collection::vec(any::<u8>(),0..80)){
        let raw=image(&[("BIN",index(words(&[1,0]),&[(&key,[words(&[bytes.len() as u32]),bytes.clone()].concat())]))]);
        prop_assert_eq!(Ect::new(&raw).unwrap().binary(&key).unwrap(),bytes);
    }
    #[test]
    fn arbitrary_tables(data in proptest::collection::vec(any::<u8>(),0..96),revision in 1..=4u32){
        for kind in ["DVFS","GEN","ASV","RCC","MARGIN","THERMAL","PIDTM","BIN","PLL","MINLOCK"]{
            let raw=image(&[(kind,block(revision,data.clone()))]);
            let t=Ect::new(&raw).unwrap();
            match kind{
                "DVFS"=>{let _valid=t.dvfs("x").is_ok();},
                "GEN"=>{let _valid=t.parameters("x").is_ok();},
                "ASV"=>{let _valid=t.asv("x").is_ok();},
                "RCC"=>{let _valid=t.rcc("x").is_ok();},
                "MARGIN"=>{let _valid=t.margin("x").is_ok();},
                "THERMAL"=>{let _valid=t.thermal("x").is_ok();},
                "PIDTM"=>{let _valid=t.pid("x").is_ok();},
                "BIN"=>{let _valid=t.binary("x").is_ok();},
                "PLL"=>{let _valid=t.pll("x").is_ok();},
                _=>{let _valid=t.locks("x").is_ok();},
            }
        }
    }
}

#[test]
fn offsets() {
    let mut image = [0u8; 40];
    image[..4].copy_from_slice(b"PARA");
    image[8] = 40;
    image[12] = 1;
    image[16] = 1;
    image[20] = b'A';
    for start in (0u32..64).chain([u32::MAX]) {
        image[24..28].copy_from_slice(&start.to_le_bytes());
        let t = Ect::new(&image);
        assert_eq!(t.is_ok(), (28..40).contains(&start));
        if let Ok(t) = t {
            assert_eq!(t.block("A").is_ok(), start == 28);
        }
    }
}
