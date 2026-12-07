use quat_automotive::can::CanId;
use quat_automotive::quad::Quad;
use quat_automotive::quad::QuadArray;
use quat_automotive::std_protocols::build_isotp_first_frame;
use quat_automotive::std_protocols::encode_uds_quad_request;
use quat_automotive::std_protocols::UdsQuadSid;
use quat_automotive::transport_diag::{decode_diag_request, encode_diag_request, DiagService, QuadTransportTx,};

fn main() {
    println!("=== Example 2: Quaternary Transport & Diagnostics ===");

    let mut array = QuadArray::<4>::new(Quad::Q00);
    array.set(0, Quad::Q00).expect("set slot 0");
    array.set(1, Quad::Q01).expect("set slot 1");
    array.set(2, Quad::Q10).expect("set slot 2");
    array.set(3, Quad::Q11).expect("set slot 3");
    array.set(4, Quad::Q01).expect("set slot 4");
    array.set(5, Quad::Q11).expect("set slot 5");

    let mut tx = QuadTransportTx::new(CanId::standard(0x410).expect("valid TX ID"));
    let part_a = tx.build_frame(&array, 0, 4).expect("build transport frame A");
    let part_b = tx.build_frame(&array, 4, 2).expect("build transport frame B");

    println!("Multi-frame A -> seq={:02b}, payload={:02X?}", part_a.payload()[0] & 0b11, part_a.payload());
    println!("Multi-frame B -> seq={:02b}, payload={:02X?}", part_b.payload()[0] & 0b11, part_b.payload());

    let iso_tp_ff = build_isotp_first_frame(CanId::standard(0x420).expect("valid ISO-TP ID"), &array)
        .expect("build ISO-TP first frame");
    println!("ISO-TP First Frame -> DLC={}, payload={:02X?}", iso_tp_ff.dlc, iso_tp_ff.payload());

    let diag_req = encode_diag_request(
        CanId::standard(0x7E0).expect("valid diag ID"),
        DiagService::ReadQuadStatus,
        Quad::Q11,
    )
    .expect("encode diag request");
    let (service, slot_quad) = decode_diag_request(&diag_req).expect("decode diag request");
    println!("Diag request -> service={service:?}, slot_quad={slot_quad:?}, raw={:02X?}", diag_req.payload());

    let uds_req = encode_uds_quad_request(
        CanId::standard(0x7E1).expect("valid UDS ID"),
        UdsQuadSid::ReadDataByIdentifier,
        0xF1,
        0x90,
        Quad::Q10,
    )
    .expect("encode UDS request");
    println!("UDS quad request -> raw={:02X?}", uds_req.payload());
}