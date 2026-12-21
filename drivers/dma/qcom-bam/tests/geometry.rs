//! FIFO byte arithmetic and register map consistency.
use proptest::prelude::*;
use qcom_bam::{Cursor, Layout, regs};

#[test]
fn pipe_window_bounds() {
    for (layout, first) in [
        (Layout::V1_4, 0x1000),
        (Layout::V1_7, 0x13000),
        (Layout::V2_0, 0xc000),
    ] {
        assert_eq!(layout.channel(0).ctrl.offset, first);
        for n in 0..regs::PIPES {
            let reg = layout.channel(n as u8);
            let base = first + n * 4096;
            assert_eq!(reg.high.offset, base + 0x914);
            assert_eq!(reg.event.offset, base + 0x818);
            assert_eq!(
                hw::regmap::lookup(layout.map(), reg.event.offset)
                    .unwrap()
                    .reg
                    .name,
                "P_EVNT_REG"
            );
        }
    }
}
#[test]
fn minimum_and_maximum_fifos() {
    for invalid in [0, 7, 8, 15, 17, 0xffff] {
        assert!(Cursor::new(invalid).is_none());
    }
    for size in [16u16, 24, 65528] {
        let mut cursor = Cursor::new(size).unwrap();
        assert_eq!(cursor.pop(), None);
        let capacity = cursor.free();
        for _ in 0..2 {
            let start = usize::from(cursor.head());
            for i in 0..capacity {
                assert_eq!(
                    cursor.push(),
                    Some(((start + i * 8) % usize::from(size)) as u16)
                );
            }
            assert_eq!(cursor.push(), None);
            assert_eq!(cursor.completed(cursor.tail()), Some(capacity));
            for _ in 0..capacity {
                cursor.pop().unwrap();
            }
            assert_eq!(cursor.free(), capacity);
        }
    }
}
proptest! {
    #[test]
    fn host_and_device_wrap(slots in 2u16..=8191,ops in proptest::collection::vec(any::<bool>(),1..190)){
        let mut cursor=Cursor::new(slots*8).unwrap();
        let mut queue=std::collections::VecDeque::new();
        let mut next=0;
        for enqueue in ops{
            if enqueue{
                let expected=if queue.len()==usize::from(slots-1){None}else{
                    let off=next*8;
                    queue.push_back(off);
                    next=(next+1)%slots;
                    Some(off)
                };
                prop_assert_eq!(cursor.push(),expected);
            }else{
                prop_assert_eq!(cursor.pop(),queue.pop_front());
            }
            prop_assert_eq!(cursor.pending(),queue.len());
            prop_assert_eq!(cursor.pending()+cursor.free()+1,usize::from(slots));
            prop_assert_eq!(cursor.completed(cursor.head()),Some(0));
            prop_assert_eq!(cursor.completed(cursor.tail()),Some(queue.len()));
            prop_assert_eq!(cursor.completed(cursor.tail()+1),None);
        }
    }
    #[test]
    fn invalid_device_cursors(slots in 2u16..512,posted in 0u16..256,offset:u16){
        let mut cursor=Cursor::new(slots*8).unwrap();
        let posted=posted.min(slots-1);
        for _ in 0..posted{cursor.push().unwrap();}
        let expected=(offset.is_multiple_of(8)&&offset<=posted*8).then_some(usize::from(offset/8));
        prop_assert_eq!(cursor.completed(offset),expected);
    }
}
