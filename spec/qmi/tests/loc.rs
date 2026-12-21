//! Public LOC v02 size limits, packet layouts and alternate indication forms.
use proptest::prelude::*;
use qmi::{
    Message,
    loc::{self, Done, assist, batch, fence, fix, gnss, inertial, ni},
    packed::Sequence,
    radio::{Method, Notice, Octets, Reply},
};

fn checked(buf: &[u8], n: usize, payload: usize) -> Message<'_> {
    assert_eq!(n, qmi::HEADER + payload);
    Message::parse(&buf[..n]).unwrap()
}

#[test]
fn start_layout_and_private_identity() {
    let mut b = [0; 180];
    let request = fix::Criteria {
        session: 0x2a,
        recurrence: Some(2),
        accuracy: Some(3),
        intermediate: Some(1),
        interval: Some(1000),
        application: Some(fix::Application {
            provider: Octets(&[1; 24]),
            name: Octets(&[2; 32]),
            version_valid: true,
            version: Octets(&[3; 8]),
        }),
        altitude: Some(1),
        period: Some(10),
        timeout: Some(50_000),
        share: Some(false),
    };
    let n = loc::Start.write(&mut b, 3, request).unwrap();
    let msg = checked(&b, n, 128);
    assert_eq!(
        &b[..18],
        &[0, 3, 0, 0x22, 0, 128, 0, 1, 1, 0, 42, 16, 4, 0, 2, 0, 0, 0]
    );
    let x = loc::Start.request(msg).unwrap();
    assert_eq!(x.application.unwrap().version.0, &[3; 8]);
    assert_eq!(x.share, Some(false));
    b[n - 1] = 2;
    assert!(
        loc::Start
            .request(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn reply_is_distinct_from_firmware_completion() {
    let mut b = [0; 48];
    let req = qmi::Header::request(91, 0x4b);
    let n = loc::GetMode
        .success(&mut b, req, qmi::radio::Empty)
        .unwrap();
    let m = checked(&b, n, 7);
    assert!(matches!(loc::GetMode.reply(m), Ok(Reply::Success(_))));
    assert!(Done(loc::GetMode).read(m).is_err());
    let completion = loc::Value {
        status: 4,
        value: None,
    };
    let n = Done(loc::GetMode).write(&mut b, 0, completion).unwrap();
    assert_eq!(&b[..n], &[4, 0, 0, 75, 0, 7, 0, 1, 4, 0, 4, 0, 0, 0]);
    let m = checked(&b, n, 7);
    assert_eq!(Done(loc::GetMode).read(m).unwrap(), completion);
    assert!(loc::GetMode.reply(m).is_err());
    assert!(Done(loc::GetLock).read(m).is_err());
}
#[test]
fn session_state_profiles() {
    let mut b = [0; 30];
    let n = loc::SessionState
        .write(
            &mut b,
            0,
            fix::SessionState {
                state: 2,
                session: Some(4),
            },
        )
        .unwrap();
    let m = checked(&b, n, 11);
    assert_eq!(loc::SessionState.read(m).unwrap().session, Some(4));
    assert!(loc::FixRecurrence.read(m).is_err());
    let n = loc::FixRecurrence
        .write(
            &mut b,
            0,
            fix::Recurrence {
                recurrence: Some(1),
            },
        )
        .unwrap();
    let m = checked(&b, n, 7);
    assert_eq!(loc::FixRecurrence.read(m).unwrap().recurrence, Some(1));
    assert!(loc::SessionState.read(m).is_err());
}

#[test]
fn full_fix() {
    let mut b = [0; 440];
    let used = [0x5511; 80];
    let event = fix::Report {
        status: 1,
        session: 4,
        latitude: Some(0x4001_2233_4455_6677),
        longitude: Some(0x8f00_0000_0000_00f8),
        radius: Some(9),
        minor: Some(1),
        major: Some(7),
        azimuth: Some(5),
        confidence: Some(98),
        reliability: Some(2),
        speed: Some(23),
        speed_error: Some(20),
        height: Some(17),
        altitude: Some(11),
        vertical_error: Some(18),
        vertical_confidence: Some(81),
        vertical_reliability: Some(3),
        climb: Some(22),
        heading: Some(21),
        heading_error: Some(40),
        declination: Some(41),
        technologies: Some(1),
        dop: Some(fix::Dilution {
            position: 1,
            horizontal: 2,
            vertical: 3,
        }),
        utc: Some(1 << 52),
        leap_seconds: Some(18),
        gps: Some(fix::GpsTime {
            week: 808,
            millis: 5,
        }),
        time_error: Some(11),
        time_source: Some(1),
        sensor_usage: Some(fix::Usage {
            sensors: 1,
            aiding: 2,
        }),
        fix: Some(12),
        used: Some(Sequence::new(&used)),
        assumed: Some(true),
    };
    let n = loc::Position.write(&mut b, 0, event).unwrap();
    let m = checked(&b, n, 392);
    assert_eq!(
        m.bytes(0x10).unwrap(),
        &[0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 1, 0x40]
    );
    assert_eq!(m.bytes(0x2a).unwrap(), &[1, 0, 0, 0, 2, 0, 0, 0]);
    let parsed = loc::Position.read(m).unwrap();
    assert_eq!(parsed.gps, event.gps);
    assert_eq!(parsed.used.unwrap().iter().collect::<Vec<_>>(), used);
    assert_eq!(parsed.vertical_confidence, Some(81));
    assert_eq!(parsed.assumed, Some(true));
}
#[test]
fn injected_satellites_use_word_count() {
    let values = [0x2143, 0x6587];
    let input = fix::Injected {
        used: Some(fix::Used(Sequence::new(&values))),
        velocity: Some(fix::Velocity {
            east: 3,
            north: 4,
            up: 5,
        }),
        ..Default::default()
    };
    let mut b = [0; 60];
    let n = loc::InjectPosition.write(&mut b, 1, input).unwrap();
    let m = checked(&b, n, 26);
    assert_eq!(
        m.bytes(0x26).unwrap(),
        &[2, 0, 0, 0, 0x43, 0x21, 0x87, 0x65]
    );
    assert_eq!(
        loc::InjectPosition.request(m).unwrap().velocity.unwrap().up,
        5
    );
    b[n - 5] = 255;
    assert!(
        loc::InjectPosition
            .request(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn orbit_parts_and_server_lists() {
    let mut b = [0; 1070];
    let input = assist::Fragment {
        size: 2048,
        parts: 2,
        part: 1,
        bytes: Octets(&[0x5a; 1024]),
        format: Some(0),
    };
    let n = loc::Orbits.write(&mut b, 19, input).unwrap();
    let m = checked(&b, n, 1053);
    assert_eq!(&m.bytes(4).unwrap()[..3], &[0, 4, 0x5a]);
    assert_eq!(loc::Orbits.request(m).unwrap().bytes.0.len(), 1024);
    let n = loc::Xtra.write(&mut b, 8, input).unwrap();
    let m = checked(&b, n, 1053);
    assert_eq!(loc::Xtra.request(m).unwrap().part, 1);
    let large = assist::Fragment {
        bytes: Octets(&[1; 1025]),
        ..input
    };
    assert!(loc::Xtra.write(&mut b, 8, large).is_err());
    let servers = [Octets(b"abc"), Octets(b"d")];
    let report = assist::OrbitSource {
        status: 0,
        limits: Some(assist::Limits {
            file: 1027,
            part: 30,
        }),
        servers: Some(Sequence::new(&servers)),
    };
    let n = Done(loc::Source).write(&mut b, 0, report).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x11).unwrap(), &[2, 3, 97, 98, 99, 1, 100]);
    assert_eq!(Done(loc::Source).read(m).unwrap().limits, report.limits);
}
#[test]
fn verify_payload_is_echoed() {
    let mut b = [0; 1500];
    let mut out = [0; 1500];
    let vx = ni::Vx {
        requester: Octets(&[0; 200]),
        timeout: 100,
        ..Default::default()
    };
    let name = ni::Formatted {
        format: 1,
        value: Octets(&[1; 64]),
    };
    let supl = ni::Supl {
        server: ni::Endpoint {
            url: Octets(&[4; 255]),
            ..Default::default()
        },
        session: *b"1234",
        requester: name,
        client: name,
        ..Default::default()
    };
    let part = ni::Coded {
        coding: 2,
        value: Octets(&[1; 20]),
    };
    let umts = ni::Umts {
        text: Octets(&[4; 64]),
        client: Octets(&[3; 20]),
        requester: part,
        codeword: part,
        ..Default::default()
    };
    let req = ni::Verify {
        kind: 4,
        vx: Some(vx),
        supl: Some(supl),
        umts: Some(umts),
        interaction: Some(ni::Interaction {
            request: vx,
            kind: 1,
        }),
        extension: Some(ni::Extension::default()),
        emergency: Some(ni::Emergency {
            url: Octets(&[2; 255]),
        }),
    };
    let n = loc::Verification.write(&mut b, 0, req).unwrap();
    let m = checked(&b, n, 1338);
    let yr = loc::Verification.read(m).unwrap();
    let end = loc::Respond.write(&mut out, 5, yr.answer(2)).unwrap();
    let answer = loc::Respond
        .request(Message::parse(&out[..end]).unwrap())
        .unwrap();
    assert_eq!(answer.response, 2);
    assert_eq!(answer.kind, 4);
    assert_eq!(&out[21..end], &b[14..n]);
}
#[test]
fn visible_and_measurements() {
    let mut b = [0; 2500];
    let sv = gnss::Satellite {
        valid: 255,
        id: 0x1103,
        system: 4,
        ..Default::default()
    };
    let list = [sv; 80];
    let sky = gnss::Sky {
        assumed: false,
        satellites: Some(Sequence::new(&list)),
    };
    let n = loc::Visible.write(&mut b, 8, sky).unwrap();
    let m = checked(&b, n, 2248);
    assert_eq!(
        loc::Visible
            .read(m)
            .unwrap()
            .satellites
            .unwrap()
            .iter()
            .nth(79)
            .unwrap()
            .id,
        0x1103
    );
    let measurement = gnss::Measurement {
        status: 1 << 54,
        latency: -7,
        id: 0x4422,
        phase: 1 << 37,
        ..Default::default()
    };
    let rows = [measurement; 16];
    let bias = Some(gnss::Bias::default());
    let block = gnss::Epoch {
        sequence: 1,
        total: 2,
        system: 1,
        clock: Some(gnss::Clock::default()),
        leap: Some(gnss::Leap::default()),
        gps_glonass: bias,
        gps_beidou: bias,
        gps_galileo: bias,
        beidou_glonass: bias,
        galileo_glonass: bias,
        galileo_beidou: bias,
        time: Some(gnss::Time::default()),
        glonass: Some(gnss::Glonass::default()),
        reference: Some(gnss::Reference::default()),
        measurements: Some(Sequence::new(&rows)),
        resets: Some(1),
    };
    let n = loc::Measurements.write(&mut b, 9, block).unwrap();
    let m = checked(&b, n, 1617);
    let row = loc::Measurements
        .read(m)
        .unwrap()
        .measurements
        .unwrap()
        .iter()
        .next()
        .unwrap();
    assert_eq!(row.latency, -7);
    assert_eq!(row.phase, 1 << 37);
    assert!(row.excluded());
    let where_count = n - 7 - m.bytes(0x1b).unwrap().len();
    b[where_count] = 17;
    assert!(
        loc::Measurements
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn polynomial_lengths() {
    let mut b = [0; 350];
    let x = gnss::Polynomial {
        id: 3,
        reference: 19,
        valid: 1,
        flags: 1,
        xyz: Some([1; 24]),
        position: Some([2; 72]),
        clock: Some([3; 16]),
        frequency: Some(7),
        issue: Some(2),
        enhanced_issue: Some(4),
        error: Some(3),
        ionosphere: Some(11),
        ionosphere_rate: Some(1),
        sbas: Some(22),
        sbas_rate: Some(1),
        troposphere: Some(9),
        elevation: Some(1),
        elevation_rate: Some(2),
        elevation_error: Some(4),
        velocity: Some([5; 96]),
    };
    let n = loc::Polynomial.write(&mut b, 0, x).unwrap();
    let parsed = loc::Polynomial.read(checked(&b, n, 325)).unwrap();
    assert_eq!(parsed.velocity, x.velocity);
    assert_eq!(parsed.position, x.position);
}
#[test]
fn burst_and_thermal_samples() {
    let mut b = [0; 2800];
    let samples = [inertial::Sample {
        offset: 32,
        x: 1,
        y: 2,
        z: 3,
    }; 50];
    let temp = [inertial::Reading {
        offset: 7,
        value: 4,
    }; 50];
    let vector = Some(inertial::Vector {
        first: 18,
        flags: 4,
        samples: Sequence::new(&samples),
    });
    let temperature = Some(inertial::Temperatures {
        source: 1,
        first: 1,
        samples: Sequence::new(&temp),
    });
    let x = inertial::Sensors {
        token: Some(9),
        acceleration: vector,
        rotation: vector,
        acceleration_source: Some(1),
        rotation_source: Some(1),
        acceleration_temp: temperature,
        rotation_temp: temperature,
        field: vector,
        field_source: Some(1),
    };
    let n = loc::InjectSensors.write(&mut b, 6, x).unwrap();
    let req = loc::InjectSensors.request(checked(&b, n, 2779)).unwrap();
    assert_eq!(
        req.acceleration.unwrap().samples.iter().last().unwrap().z,
        3
    );
    assert_eq!(req.rotation_temp.unwrap().samples.iter().count(), 50);
}
#[test]
fn packed_batch() {
    let mut b = [0; 500];
    let positions = [batch::Record {
        valid: 3,
        latitude: 1,
        longitude: 2,
        ..Default::default()
    }; 5];
    let list = batch::Records {
        status: 0,
        token: 33,
        count: Some(5),
        records: Some(Sequence::new(&positions)),
    };
    let n = Done(loc::ReadBatch).write(&mut b, 0, list).unwrap();
    let m = checked(&b, n, 460);
    let event = Done(loc::ReadBatch).read(m).unwrap();
    assert_eq!(event.records.unwrap().iter().last().unwrap().longitude, 2);
}
#[test]
fn circular_region_and_dwell() {
    let mut b = [0; 1300];
    let input = fence::Add {
        token: 5,
        area: fence::Circle {
            latitude: 3,
            longitude: 4,
            radius: 9,
        },
        breaches: 1,
        include: false,
        ..Default::default()
    };
    let n = loc::AddFence.write(&mut b, 3, input).unwrap();
    let q = loc::AddFence
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(q.area.radius, 9);
    let ranges = [fence::Interval { first: 3, last: 8 }; 80];
    let ids = [9; 80];
    let used = [7; 80];
    let fields = fence::Dwell {
        kind: 2,
        intervals: Some(Sequence::new(&ranges)),
        ids: Some(Sequence::new(&ids)),
        point: Some(batch::Point::default()),
        heading_error: Some(4),
        vertical_error: Some(7),
        speed_error: Some(1),
        horizontal: Some(98),
        vertical: Some(94),
        dop: Some(fix::Dilution::default()),
        used: Some(Sequence::new(&used)),
    };
    let n = loc::Dwell.write(&mut b, 0, fields).unwrap();
    let m = checked(&b, n, 1247);
    assert_eq!(
        loc::Dwell
            .read(m)
            .unwrap()
            .intervals
            .unwrap()
            .iter()
            .last()
            .unwrap()
            .last,
        8
    );
}
proptest! {
#[test] fn wire_degrees(latitude in any::<u64>(),longitude in any::<u64>(),session in any::<u8>()){
let mut b=[0;80];
let q=fix::Report{session,latitude:Some(latitude),longitude:Some(longitude),..Default::default()};
let n=loc::Position.write(&mut b,42,q).unwrap();
let parsed=loc::Position.read(Message::parse(&b[..n]).unwrap()).unwrap();
prop_assert_eq!(parsed.session,session);
prop_assert_eq!(parsed.latitude,Some(latitude));
prop_assert_eq!(parsed.longitude,Some(longitude));
}
#[test] fn station_data(word in any::<u32>(),n in 0usize..34){
let mut b=[0;45];let addr=assist::Ipv6{address:[1;16],port:word};
let q=assist::Server{kind:3,v6:Some(addr),..Default::default()};
let len=loc::SetServer.write(&mut b,31,q).unwrap();
prop_assert_eq!(len,37);
let msg=Message::parse(&b[..len]).unwrap();
let req=loc::SetServer.request(msg).unwrap();
prop_assert_eq!(req.v6,Some(addr));
b[n]^=2;
if let Ok(m)=Message::parse(&b[..len]){let _=loc::SetServer.request(m);}
}
}
