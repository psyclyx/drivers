//! Correlation, endpoint and transfer invariants.
use crate::{
    Notice, Payload, Stream, Ticket,
    protocol::{Disposition, classify},
};
use apr::{Header, Packet, service};
use hw::{BusAddr, dma::HostDma};
use q6::{Direction, Reply, asm};

#[kani::proof]
fn basic_result_requires_token_port_and_operation() {
    let request = Header::adsp(service::ADM, 0xb030, 4, kani::any(), 0x0001_0328);
    let ticket = Ticket {
        generation: 1,
        header: request,
        reply: Reply::Basic,
    };
    let mut header = request.response(apr::BASIC_RSP_RESULT);
    header.token = kani::any();
    header.source.port = kani::any();
    header.destination.port = kani::any();
    let bytes: [u8; 8] = kani::any();
    let packet = Packet {
        header,
        version: 0,
        extension: &[],
        payload: &bytes,
    };
    let accepted = matches!(classify(&packet, Some(ticket)), Ok(Disposition::Complete));
    let matched = header.token == request.token
        && header.source.port == 4
        && header.destination.port == 0xb030
        && bytes[0..4] == request.opcode.to_le_bytes()
        && bytes[4..8] == [0; 4];
    assert_eq!(accepted, matched);
}
#[kani::proof]
fn rendered_event_is_scoped_to_the_original_sender() {
    let request = Header::adsp(
        service::ASM,
        0x0201,
        0x0201,
        kani::any(),
        asm::ASM_DATA_CMD_EOS,
    );
    let op = asm::ASM_DATA_EVENT_RENDERED_EOS;
    let ticket = Ticket {
        generation: 1,
        header: request,
        reply: Reply::Event(op),
    };
    let mut header = request.response(op);
    header.kind = apr::Kind::Event;
    header.token = kani::any();
    header.destination.port = kani::any();
    let packet = Packet {
        header,
        version: 0,
        extension: &[],
        payload: &[],
    };
    let complete = matches!(classify(&packet, Some(ticket)), Ok(Disposition::Complete));
    assert_eq!(
        complete,
        header.token == request.token && header.destination == request.source
    );
}
#[kani::proof]
fn data_rejection_is_never_a_command_success() {
    let request = Header::adsp(service::ASM, 0x0102, 0x0102, 1, asm::ASM_DATA_CMD_WRITE_V2);
    let header = request.response(apr::BASIC_RSP_RESULT);
    let mut bytes = [0; 8];
    let status: u32 = kani::any();
    bytes[..4].copy_from_slice(&request.opcode.to_le_bytes());
    bytes[4..].copy_from_slice(&status.to_le_bytes());
    let packet = Packet {
        header,
        version: 0,
        extension: &[],
        payload: &bytes,
    };
    match classify(&packet, None) {
        Ok(Disposition::Notify(Payload::Rejected(op, code))) => {
            assert_ne!(status, 0);
            assert_eq!(code, status);
            assert_eq!(op, request.opcode);
        }
        Ok(Disposition::Skip) => assert_eq!(status, 0),
        _ => assert!(false),
    }
}
#[kani::proof]
fn stream_notice_endpoint() {
    let service: u8 = kani::any();
    let port: u16 = kani::any();
    let notice = Notice {
        generation: 1,
        header: Header::adsp(service, port, port, 0, 0)
            .response(asm::ASM_SESSION_EVENT_RX_UNDERFLOW),
        payload: Payload::Stream(asm::Event::Underrun),
    };
    let decoded = notice.stream();
    assert_eq!(
        decoded.is_some(),
        service == apr::service::ASM && asm::Stream::from_port(port).is_ok()
    );
    if let Some(v) = decoded {
        assert_eq!(v.port(), port);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn period_alignment_bounds_the_last_slot() {
    let period: usize = kani::any();
    let storage = HostDma::new([0; 4096], BusAddr(4096));
    let id = asm::Stream::new(1, 1).unwrap();
    let r = Stream::<_, 4>::new(storage, id, Direction::Playback, period);
    assert_eq!(r.is_ok(), period > 0 && period <= 1024);
    if let Ok(periods) = r {
        let stride = period.next_multiple_of(64);
        assert!(3 * stride + period <= 4096);
        assert_eq!(periods.period() as usize, period);
        assert_eq!(periods.occupied(), 0);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn tdm_slot_map() {
    use serial_audio::{Frame, Timing};
    let physical = crate::serial::Tdm {
        frame: Frame::new(Timing::DSP_A, 48_000, 32, 24).unwrap(),
        provider: true,
        drive: true,
        lsb: false,
    };
    let slots: [u8; 2] = kani::any();
    if let Ok(plan) = physical.plan(16, &slots) {
        assert!(slots[0] < 32 && slots[1] < 32 && slots[0] != slots[1]);
        let map = plan.mapping(3).unwrap().unwrap();
        assert_eq!(map.offsets[0], u16::from(slots[0]) * 3);
        assert_eq!(map.offsets[1], u16::from(slots[1]) * 3);
        let end = plan.endpoint(q6::Direction::Capture);
        assert_eq!(end.rx, (1 << slots[0]) | (1 << slots[1]));
        assert_eq!(end.tx, 0);
    }
}
#[kani::proof]
#[kani::unwind(22)]
fn mi2s_rate() {
    let lines: u8 = kani::any();
    let channels: u16 = kani::any();
    let media = q6::afe::Media {
        rate: 48_000,
        bits: 24,
        channels,
        data: q6::afe::Data::Pcm,
    };
    if let Ok(plan) = crate::serial::Plan::mi2s(media, lines, true) {
        assert_eq!(plan.clock(1).hz, 3_072_000);
        assert_eq!(plan.lines().unwrap(), lines);
        assert!(channels > 0);
        assert_eq!(u32::from(channels.max(2)), lines.count_ones() * 2);
    }
}
