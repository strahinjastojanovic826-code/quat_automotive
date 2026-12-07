# quat_automotive

A `no_std` Rust library for automotive ECU and CAN bus communication built around quaternary logic (`00`, `01`, `10`, `11` — 2 bits per symbol) for compact state, fault, signal, and sequence representation without heap allocations.

## Features

- **Quaternary primitives (`quad`)**: 4-state `Quad` symbols (`Q00 = 0b00`, `Q01 = 0b01`, `Q10 = 0b10`, `Q11 = 0b11`), bit-level packing/unpacking (`get_quad`, `set_quad`, `read_quads`, `write_quads`, `max_quad`), and fixed-byte `QuadArray<const PACKED_BYTES: usize>` containers.
- **CAN framing & IDs (`can`)**: Standard (11-bit) and extended (29-bit) `CanId` validation, arbitration priority helpers, mask matching, `FrameFlags`, and `CanFrame` payloads up to 8 bytes.
- **Signal encoding & quantization (`signal`)**: `QuadSignal` for packing and decoding quaternary arrays inside `CanFrame` payloads, plus `quantize_u8_to_quad` and `dequantize_quad_to_u8`.
- **ECU modeling (`ecu`)**: `EcuState`, `EcuCommand`, and `EcuNode` tracking slot states and fault levels with status frame serialization.
- **Bus & registry (`bus`)**: `CanBus` trait abstraction, `CanFilter`, `EcuRegistry` for lookup and status broadcast, and `QuadSequenceTracker` for 4-step (`00` -> `01` -> `10` -> `11`) sequence tracking.
- **Error handling (`error`)**: Explicit `AutomotiveError` variants for `no_std` operation.
- **CAN-FD support (`can_fd`)**: `CanFdFrame` with BRS support and packing/extraction of quaternary symbols up to 64-byte payloads.
- **Physical signal scaling (`signal_map`)**: `QuadSignalSpec` for encoding, decoding, and physical range scaling/quantization of quaternary signals.
- **Transport & diagnostics (`transport_diag`)**: `QuadTransportTx` for multi-frame quaternary transfers along with `DiagService`, `encode_diag_request`, and `decode_diag_request`.
- **Standard protocols (`std_protocols`)**: `DbcQuadSignal` for DBC-like quaternary signals, `build_isotp_first_frame`, and `UdsQuadSid` / `encode_uds_quad_request`.
- **Safety FSM & watchdog (`safety_fsm`)**: `SafeEcuFsm` and `SafetyConfig` with state transition validation, missed-heartbeat watchdog handling, and documented `unsafe` fast-path telemetry access.
- **HAL & loopback driver (`hal_driver`)**: `CanHalDevice` trait and `LoopbackCanHal` for hardware-agnostic testing on Windows without Linux or WSL.
- **Property-based & practical examples (`examples/`, `proptest`)**: Standalone `examples/` binaries and `proptest` suites verifying roundtrip and state invariants.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_automotive` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## Safety & `unsafe` Invariants

`quat_automotive` is designed for `no_std` environments and keeps raw-pointer operations isolated behind explicit bounds and state checks with documented `// SAFETY:` invariants.

* **`SafeEcuFsm::record_slot_fast` (`src/safety_fsm.rs`)**: Encodes a `Quad` value into a 4-slot telemetry buffer using raw pointer read/write after checking `slot < 4` and handling `enter_fault_on_q11` fault transitions.
* **`LoopbackCanHal::push_raw_unchecked` (`src/hal_driver.rs`)**: Writes a `CanFrame` directly into a fixed-capacity ring buffer (`CAP`) via `core::ptr::write` after verifying `self.count < CAP`.

See `src/safety_fsm.rs` for full safety rules, failure modes, and verification guidelines.

## 📊 Benchmark

| Benchmark / Test Case | Iterations | Total Time | Avg / Iter | Category / Workload |
| :--- | ---: | ---: | ---: | :--- |
| `04_can_frame_payload_handling` | 100,000 | 10,807,800 ns (~10.81 ms) | 108.08 ns | CAN frame creation, DLC/payload slicing & bounds check |
| `03_can_id_validation_and_priority` | 100,000 | 12,434,200 ns (~12.43 ms) | 124.34 ns | Standard/Extended CAN ID validation & priority calculation |
| `safety_fsm_watchdog_and_unsafe_fast_path` | 10,000 | 1.4751 ms (1,475,100 ns) | 147 ns | Safe ECU FSM transitions, watchdog ticks & unsafe fast path |
| `09_filter_and_sequence_tracker` | 50,000 | 8,738,800 ns (~8.74 ms) | 174.78 ns | CAN ID filter mask matching & quaternary sequence wrap-around |
| `01_quad_basic_conversion` | 200,000 | 37,296,700 ns (~37.30 ms) | 186.48 ns | Quaternary `Quad` bit/bool-pair roundtrip conversion |
| `02_single_get_set_quad` | 100,000 | 25,181,100 ns (~25.18 ms) | 251.81 ns | Single-slot `set_quad` & `get_quad` byte packing |
| `06_quad_array_packing` | 50,000 | 16,312,500 ns (~16.31 ms) | 326.25 ns | Fixed-byte `QuadArray` packing & byte slice roundtrip |
| `08_ecu_node_lifecycle_and_frames` | 50,000 | 28,733,200 ns (~28.73 ms) | 574.66 ns | ECU node commands, fault injection, reset & status frame |
| `signal_map_quad_scaling_and_frame` | 10,000 | 6.493 ms (6,493,000 ns) | 649 ns | Quaternary signal encoding/decoding & physical scaling |
| `05_batch_quad_operations` | 50,000 | 54,463,800 ns (~54.46 ms) | 1,089.28 ns | Batch `write_quads`, `read_quads` & `max_quad` scan |
| `10_ecu_registry_ingest_and_broadcast` | 25,000 | 28,257,600 ns (~28.26 ms) | 1,130.30 ns | ECU registry lookup/ingestion & bus status broadcast |
| `transport_and_diag_quaternary` | 10,000 | 11.6374 ms (11,637,400 ns) | 1,163 ns | Multi-frame quaternary transport & diagnostic codec |
| `07_quad_signal_encode_decode_quantize` | 50,000 | 69,620,200 ns (~69.62 ms) | 1,392.40 ns | `QuadSignal` slice/array encode/decode & `u8` quantization |
| `hal_can_fd_and_std_protocols` | 10,000 | 47.8054 ms (47,805,400 ns) | 4,780 ns | Loopback HAL, CAN-FD quad packing & standard protocols |
| `11_stress_multi_ecu_fleet_simulation` | 5,000 | 151,536,800 ns (~151.54 ms) | 30,307.36 ns | Multi-ECU fleet stress simulation with signals & faults |
| `12_stress_boundaries_errors_and_heavy_buffer` | 2,000 | 134,821,200 ns (~134.82 ms) | 67,410.60 ns | Heavy 256-byte buffer stress & boundary/error checks |

# With release:

| Benchmark / Test Case | Iterations | Total Time | Avg / Iter | Category / Workload |
| :--- | ---: | ---: | ---: | :--- |
| `01_quad_basic_conversion` | 200,000 | 0 ns | 0.00 ns | Quaternary `Quad` bit/bool-pair roundtrip conversion |
| `02_single_get_set_quad` | 100,000 | 0 ns | 0.00 ns | Single-slot `set_quad` & `get_quad` byte packing |
| `05_batch_quad_operations` | 50,000 | 0 ns | 0.00 ns | Batch `write_quads`, `read_quads` & `max_quad` scan |
| `08_ecu_node_lifecycle_and_frames` | 50,000 | 0 ns | 0.00 ns | ECU node commands, fault injection, reset & status frame |
| `03_can_id_validation_and_priority` | 100,000 | 0 ns | 0.00 ns | Standard/Extended CAN ID validation & priority calculation |
| `06_quad_array_packing` | 50,000 | 100 ns | 0.00 ns | Fixed-byte `QuadArray` packing & byte slice roundtrip |
| `07_quad_signal_encode_decode_quantize` | 50,000 | 0 ns | 0.00 ns | `QuadSignal` slice/array encode/decode & `u8` quantization |
| `04_can_frame_payload_handling` | 100,000 | 0 ns | 0.00 ns | CAN frame creation, DLC/payload slicing & bounds check |
| `09_filter_and_sequence_tracker` | 50,000 | 0 ns | 0.00 ns | CAN ID filter mask matching & quaternary sequence wrap-around |
| `safety_fsm_watchdog_and_unsafe_fast_path` | 10,000 | 0 ns | 0 ns/iter | Safe ECU FSM transitions, watchdog ticks & unsafe fast path |
| `signal_map_quad_scaling_and_frame` | 10,000 | 100 ns | 0 ns/iter | Quaternary signal encoding/decoding & physical scaling |
| `10_ecu_registry_ingest_and_broadcast` | 25,000 | 1,432,100 ns (~1.43 ms) | 57.28 ns | ECU registry lookup/ingestion & bus status broadcast |
| `hal_can_fd_and_std_protocols` | 10,000 | 766 µs (766,000 ns) | 76 ns/iter | Loopback HAL, CAN-FD quad packing & standard protocols |
| `transport_and_diag_quaternary` | 10,000 | 0 ns | 0 ns/iter | Multi-frame quaternary transport & diagnostic codec |
| `11_stress_multi_ecu_fleet_simulation` | 5,000 | 2,088,700 ns (~2.09 ms) | 417.74 ns | Multi-ECU fleet stress simulation with signals & faults |
| `12_stress_boundaries_errors_and_heavy_buffer` | 2,000 | 4,640,600 ns (~4.64 ms) | 2,320.30 ns | Heavy 256-byte buffer stress & boundary/error checks |

## Practical Examples (`examples/`)

Each example in `examples/` demonstrates a specific capability of `quat_automotive` on Windows using standalone `println!` output, quaternary (`Quad` / `QuadArray`) encoding, CAN/CAN-FD frames, ECU state and fault handling, diagnostics, and a loopback HAL.

### 1. `examples/signals_and_ecu.rs` — Quaternary Signals & ECU Lifecycle
* Encodes quaternary values (`Q00`, `Q01`, `Q10`, `Q11`) into a standard CAN frame (`0x210`) using `QuadSignalSpec` and maps them to physical values (`0.0` to `75.0`).
* Encodes and decodes a DBC-style quaternary temperature signal (`50.0 C`) inside the frame payload.
* Models an `EcuNode` (`0x301`) transitioning slots to `Active`, injecting a critical `Q11` fault on slot `1`, and serializing slot states and faults into a status frame.

### 2. `examples/transport_and_diag.rs` — Multi-Frame Transport & Diagnostics
* Splits a `QuadArray` stream into sequential frames (`seq=00`, `seq=01`) via `QuadTransportTx`.
* Constructs an ISO-TP first frame carrying quaternary data (`build_isotp_first_frame`).
* Encodes and decodes diagnostic service requests (`DiagService::ReadQuadStatus`) and builds a UDS-style quaternary request (`encode_uds_quad_request`).

### 3. `examples/can_fd_and_hal.rs` — CAN-FD Packing & Loopback HAL
* Packs quaternary symbols into an extended-ID `CanFdFrame` (`0x18FEF100`, `DLC=10`, `16` active bytes, BRS enabled) and reads back individual quaternary slots (`q[0]`, `q[1]`, `q[12]`).
* Transmits and receives a `CanFrame` (`0x123`) through `LoopbackCanHal` to verify bus readiness, queue length, and loopback payload integrity.

### 4. `examples/safety_fsm_demo.rs` — Safety FSM, Watchdog & Unsafe Fast Path
* Drives `SafeEcuFsm` through valid startup states (`Off` -> `Standby` -> `Active`) and verifies that invalid transitions such as `Active` -> `Off` return `Err(SequenceMismatch)`.
* Simulates missed heartbeats (`watchdog_tick(false)`) until entering `Fault`, then recovers back to `Standby` when heartbeats resume.
* Demonstrates direct raw-pointer access on `fsm.slot_telemetry` inside an `unsafe` block with explicit `// SAFETY:` invariants.

## Library Structure (`quat_automotive`)

```text
quat_automotive/
├── Cargo.toml
├── README.md
├── src/
│   ├── lib.rs
│   ├── quad.rs
│   ├── can.rs
│   ├── can_fd.rs
│   ├── bus.rs
│   ├── ecu.rs
│   ├── error.rs
│   ├── signal_map.rs
│   ├── transport_diag.rs
│   ├── std_protocols.rs
│   ├── safety_fsm.rs
│   ├── hal_driver.rs
│   └── quaternary_props.rs
└── examples/
    ├── signals_and_ecu.rs
    ├── transport_and_diag.rs
    ├── can_fd_and_hal.rs
    └── safety_fsm_demo.rs
```

### Core & Protocol Modules (`src/`)

| Module | Responsibility | Key Types & Functions |
| :--- | :--- | :--- |
| `src/lib.rs` | Crate root, public module declarations/re-exports (`can_fd`, `safety_fsm`, `signal_map`, `transport_diag`, `bus`, `can`, `ecu`, `error`, `quad`, `std_protocols`) & unit/benchmark test suite (`mod tests`) | `CanBus`, `CanFilter`, `EcuRegistry`, `QuadSequenceTracker`, `CanFrame`, `CanId`, `FrameFlags`, `EcuCommand`, `EcuNode`, `EcuState`, `AutomotiveError`, `Quad`, `QuadArray`, `get_quad`, `max_quad`, `read_quads`, `set_quad`, `write_quads` |
| `src/quad.rs` | 2-bit quaternary representation (`00`, `01`, `10`, `11`), bit/bool conversion & packed arrays | `Quad`, `QuadArray`, `get_quad`, `set_quad`, `read_quads`, `write_quads`, `max_quad` |
| `src/can.rs` | Standard/extended CAN identifiers, frame flags & payload handling | `CanId`, `CanFrame`, `FrameFlags` |
| `src/can_fd.rs` | CAN-FD frame construction, BRS flags & quaternary packing/extraction | `CanFdFrame` |
| `src/bus.rs` | Bus-level filtering, sequence tracking & ECU registry/broadcasting | `CanBus`, `CanFilter`, `EcuRegistry`, `QuadSequenceTracker` |
| `src/ecu.rs` | ECU node slot lifecycle, commands, fault levels & status frames | `EcuNode`, `EcuCommand`, `EcuState` |
| `src/error.rs` | Unified automotive & protocol error definitions | `AutomotiveError` |
| `src/signal_map.rs` | Quaternary signal layout, encoding/decoding & physical scaling/quantization | `QuadSignalSpec` |
| `src/transport_diag.rs` | Multi-frame quaternary transport & diagnostic service framing | `QuadTransportTx`, `DiagService`, `encode_diag_request`, `decode_diag_request` |
| `src/std_protocols.rs` | DBC-like quaternary signals, ISO-TP first frames & UDS-style requests | `DbcQuadSignal`, `UdsQuadSid`, `build_isotp_first_frame`, `encode_uds_quad_request` |
| `src/safety_fsm.rs` | Safe ECU state machine, watchdog monitoring & documented `unsafe` fast path | `SafeEcuFsm`, `SafetyConfig` |
| `src/hal_driver.rs` | Hardware abstraction layer & Windows-compatible loopback driver | `CanHalDevice`, `LoopbackCanHal` |
| `src/quaternary_props.rs` | Property-based testing (`proptest`) module for quaternary invariants | `proptest!` suites |

### Standalone Examples (`examples/`)

* `examples/signals_and_ecu.rs`: Quaternary signal scaling, DBC-style encoding & `EcuNode` status frame generation.
* `examples/transport_and_diag.rs`: Multi-frame quaternary transport, ISO-TP first frames & diagnostic/UDS requests.
* `examples/can_fd_and_hal.rs`: CAN-FD quaternary frame packing & `LoopbackCanHal` transmit/receive flow.
* `examples/safety_fsm_demo.rs`: `SafeEcuFsm` state transitions, watchdog ticks & documented `unsafe` fast path.

## Usage Example

```rust
use quat_automotive::{
    CanFrame, CanId, EcuCommand, EcuNode, EcuState, Quad, QuadArray, QuadSignal,
};

let id = CanId::standard(0x500).unwrap();
let mut ecu = EcuNode::new(id);

ecu.apply_command(0, EcuCommand::Wake).unwrap();
ecu.apply_command(0, EcuCommand::Run).unwrap();
assert_eq!(ecu.get_slot(0).unwrap(), EcuState::Active);

let sig = QuadSignal::new(0, 4).unwrap();
let values = [Quad::Q00, Quad::Q01, Quad::Q10, Quad::Q11];
let mut frame = CanFrame::empty(id);
sig.encode_from_slice(&mut frame, &values).unwrap();

let packed: QuadArray<1> = sig.decode_array(&frame).unwrap();
assert_eq!(packed.get(3).unwrap(), Quad::Q11);
```

### CAN-FD & Safety FSM Example

```rust
use quat_automotive::{
    can::CanId,
    can_fd::CanFdFrame,
    hal_driver::{CanHalDevice, LoopbackCanHal},
    quad::{Quad, QuadArray},
    safety_fsm::{SafeEcuFsm, SafetyConfig},
};

let mut fsm = SafeEcuFsm::new(SafetyConfig::default());
fsm.step_to_active().unwrap();
assert!(!fsm.watchdog_tick(false));

let mut quads = QuadArray::<4>::new();
quads.set(0, Quad::Q00).unwrap();
quads.set(1, Quad::Q11).unwrap();

let fd_id = CanId::extended(0x18FEF100).unwrap();
let mut fd_frame = CanFdFrame::new(fd_id, 10, true).unwrap();
fd_frame.pack_quads(&quads).unwrap();

let mut hal = LoopbackCanHal::new();
let tx_frame = fd_frame.to_can_frame_prefix().unwrap();
hal.send(&tx_frame).unwrap();
let rx_frame = hal.recv().unwrap().unwrap();
assert_eq!(rx_frame.id(), tx_frame.id());
```

## Building and Running Tests

Check `no_std` compilation:

```bash
cargo check
```

Run the test suite with benchmark output:

```bash
cargo test -- --nocapture
```

```bash
cargo test 
```