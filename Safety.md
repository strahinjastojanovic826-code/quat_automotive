## Detailed Safety Documentation — `src/safety_fsm.rs`

### 1. Safety Model & Scope
`SafeEcuFsm` manages safety-critical ECU state, watchdog fault escalation, and fast quaternary slot telemetry updates without heap allocation (`no_std`). All `unsafe` memory operations are restricted to bounded, single-threaded mutable access (`&mut self`) and must satisfy strict preconditions before entering an `unsafe` block.

### 2. Fast-Path Telemetry: `SafeEcuFsm::record_slot_fast`
`record_slot_fast(&mut self, slot: usize, val: Quad) -> Result<(), AutomotiveError>` updates one of 4 quaternary slots (`slot` in `0..4`) packed into a single byte (`2` bits per slot, shifts `{0, 2, 4, 6}`).

#### Preconditions & `// SAFETY:` Invariants
1. **Bounds & index validity**: `slot < 4` is validated prior to pointer arithmetic, guaranteeing `byte_idx == 0` and `shift` is strictly in `{0, 2, 4, 6}` (within `u8` bit width).
2. **Exclusive mutable borrow**: `&mut self` ensures exclusive mutable access to `self.slot_telemetry` (`QuadArray<4>`, backed by a 1-byte `[u8; 1]` representation) for the duration of the call, preventing aliasing or data races.
3. **Valid pointer & non-uninit write**: `bytes_mut` points to valid, aligned allocated memory, and `core::ptr::read` / `core::ptr::write` perform masked bit-insertion (`(current & mask) | bits`) without creating invalid references or reading uninitialized memory.
4. **Fault escalation policy**: If `self.config.enter_fault_on_q11` is enabled and `val == Quad::Q11`, `self.state` transitions to `EcuState::Fault`.

### 3. Companion Raw-Pointer Pattern in `LoopbackCanHal::push_raw_unchecked` (`src/hal_driver.rs`)
For consistency across the crate, `LoopbackCanHal<CAP>::push_raw_unchecked` applies the same discipline to the ring buffer (`self.queue: [Option<CanFrame>; CAP]`):
* Rejects full buffers up front (`if self.count >= CAP { return Err(AutomotiveError::BufferTooSmall); }`), ensuring `slot_idx = self.tail` is within `[0, CAP)`.
* Uses `&mut self` for exclusive access to `self.queue`.
* Uses `core::ptr::write(target, Some(frame))` to initialize/overwrite the `Option<CanFrame>` slot without reading uninitialized memory, then updates `self.tail` and `self.count`.

### 4. Failure Modes & Verification Checklist
* **Out-of-range `slot`**: Must return an error before any raw pointer offset is computed.
* **Critical `Quad::Q11` telemetry**: When `enter_fault_on_q11` is active, verify the FSM enters `EcuState::Fault` rather than remaining in normal operation.
* **Testing**: Cover boundary slot indices (`0..3`), out-of-bounds slots, `Q11` fault triggers, and full-buffer rejection with unit tests and `proptest` invariants, and run Miri (`cargo +nightly miri test`) where available to check pointer provenance and alignment.