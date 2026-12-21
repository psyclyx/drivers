//! Serialize and inspect a two-line image with a damaged header.
use csi2::{
    Lanes, PacketId, Phy, Raw,
    frame::{Frame, Layout},
};

fn main() {
    let lanes = Lanes::new(Phy::Dphy, &[1, 0]).unwrap();
    let id = PacketId::new(5, Raw::Bits10.dt()).unwrap();
    let layout = Layout {
        lanes,
        id,
        rows: 2,
        word_count: 5,
        markers: true,
    };
    let image = [1, 32, 512, 1023, 1022, 511, 31, 0];
    let mut payload = [0; 10];
    Raw::Bits10.pack_wire(&image, &mut payload).unwrap();
    let mut bytes = [0; 46];
    let count = layout.write(400, &payload, &mut bytes).unwrap();
    bytes[10] ^= 8;
    let (frame, rest) = Frame::read(lanes, id, &bytes[..count]).unwrap();
    assert_eq!(rest, []);
    let summary = frame.report();
    assert_eq!(summary.stats.repaired, 1);
    let mut received = [0; 8];
    for (src, dst) in frame.rows().zip(received.as_chunks_mut::<4>().0) {
        Raw::Bits10.unpack_wire(src, dst).unwrap();
    }
    assert_eq!(received, image);
    println!(
        "VC {}, frame {}, {} packets, {} header repair, {} pixels",
        summary.id.vc(),
        summary.number,
        summary.stats.packets,
        summary.stats.repaired,
        received.len()
    );
}
