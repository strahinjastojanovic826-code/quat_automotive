use quat_automotive::can::CanFrame;
use quat_automotive::can::CanId;
use quat_automotive::ecu::EcuCommand;
use quat_automotive::ecu::EcuNode;
use quat_automotive::quad::Quad;
use quat_automotive::signal_map::QuadSignalSpec;
use quat_automotive::std_protocols::DbcQuadSignal;

fn main() {
    println!("=== Example 1: Quaternary Signals & ECU Node ===");

    let frame_id = CanId::standard(0x210).expect("valid standard CAN ID");
    let signal_spec = QuadSignalSpec::new(0, 4, 25.0, 0.0, 0.0, 75.0)
        .expect("valid quaternary signal spec");
    let dbc_temp = DbcQuadSignal::new(0x210, 4, 2, 15.0, 20.0)
        .expect("valid DBC-like quaternary signal");

    let tx_quads = [Quad::Q00, Quad::Q01, Quad::Q10, Quad::Q11];
    let mut frame = CanFrame::empty(frame_id);
    signal_spec
        .encode_quads(&mut frame, &tx_quads)
        .expect("encode quaternary values");
    dbc_temp
        .encode_value(&mut frame, 0, Quad::Q10)
        .expect("encode DBC-like temperature quad");

    let mut rx_quads = [Quad::Q00; 4];
    signal_spec
        .decode_quads(&frame, &mut rx_quads)
        .expect("decode quaternary values");
    let temp_c = dbc_temp
        .decode_value(&frame, 0)
        .expect("decode temperature value");

    println!("Frame ID: 0x{:X}, DLC: {}, Bytes: {:02X?}",
        frame.id.raw(), frame.dlc, frame.payload());
    for (i, q) in rx_quads.iter().enumerate() {
        let phys = signal_spec.quad_to_physical(*q).expect("physical value in bounds");
        println!("  Signal quad[{i}] = {:?} ({:02b}) -> physical = {phys:.1}", q, q.as_bits());
    }
    println!("Decoded DBC-like temperature: {temp_c:.1} C");

    let mut ecu = EcuNode::new(CanId::standard(0x301).expect("valid ECU ID"));
    ecu.apply_command(0, EcuCommand::Wake).expect("wake slot 0");
    ecu.apply_command(0, EcuCommand::Run).expect("run slot 0");
    ecu.set_fault_level(1, Quad::Q11).expect("set critical fault Q11 on slot 1");

    let status_frame = ecu.to_status_frame().expect("build status frame");
    println!("ECU 0x{:X} -> slot0={:?}, slot1={:?}, has_any_fault={}",
        ecu.id.raw(),
        ecu.get_slot(0).expect("slot 0"),
        ecu.get_slot(1).expect("slot 1"),
        ecu.has_any_fault());
    println!("Status frame payload (states, faults): {:02X?}", status_frame.payload());
}