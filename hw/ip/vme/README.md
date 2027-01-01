# Vector Matrix Engine

VME is the matrix execution IP used by Spatz. The initial extracted
configuration targets FP16 operands and FP32 accumulation with a 16 x 16
logical tile, an 8 x 8 compute edge, and four resident FP32 accumulator tiles.

## Spatz integration

Generate the package with `make -C hw config CFG="$PWD/hw/cfg/spatz_cluster.vme.dram.hjson"`.
Select Bender targets `-t spatz -t vme` and defines `-DVME -DDOUBLE_BW -DBUF_FPU`.
Use FPnew `pulp-v0.2.3`. The cluster supplies Snitch instruction offload and
the matching memory configuration. The default configuration uses packed
FP16 pairs. Leave `VME_IMPLICIT_K_ROWS` undefined for the packed benchmarks.
Run `make -C hw config` to regenerate the default package.

### Floating-point formats

The Spatz integration supports standard FP16 inputs for widening SDOTP
and FP32 inputs for FMA. It does not implement alternate input formats.
Following the [Zvt v0.4 configuration rules](https://github.com/riscv/riscv-isa-manual/blob/7a30fdcd48e54f858543c1bf01d8e1d7f87ffc01/src/unpriv/zvt.adoc#L356-L401),
an unsupported `altfmt=1` request through `msetmtype` or `msetmtypei`
sets `vtype.vill`, clears the other `vtype` fields and clears `mtype`.
A supported configuration clears `vill`. The decoder rejects `vtfmm.alt.tvv`.

## Parameter model

VME separates parameters according to what they are allowed to change. Values
that affect commands or packed interfaces are constants in `vme_pkg`; only
implementation choices are module parameters.

| Class | Parameters | Baseline | Where configured |
| --- | --- | ---: | --- |
| Architectural command contract | logical tile count, maximum K steps | 16, 4 | `vme_pkg.sv` |
| Host integration contract | in-flight IDs, VLEN, vector-register count, VRF word width | 8, 512, 32, 256 bits | `vme_pkg.sv` and checked by the host adapter |
| Propagated structure | tile edge, accumulator-word width, compute edge, maximum VRF-group words, MAC pipeline registers, optional FP16/FP32 FMA datapaths | 16, 32, 8, 16, 4, disabled/disabled | adapter and `vme` module parameters |
| Derived | VRF words, accumulator banks/depth, spatial beats, address and mask widths | computed | never overridden independently |

For example, changing `ComputeEdge` changes the number of PEs and causes
spatial-beat count and accumulator depth to be recomputed locally. The wrapper
derives `AccWordBytes` from `AccWordWidth` and passes it to the array and tile LSU.
The package defaults still size packed host-interface types, so a non-default
integration must provide a matching package and adapter configuration.

The physical accumulator word has a fixed elaboration-time width. Its write
enable has one lane per byte, while `msetmtype.tew` dynamically groups those
lanes into one, two, or four-byte elements. For a 32-bit accumulator word the
runtime number of element masks is therefore `AccWordWidth / TEW`: four for
TEW8, two for TEW16, and one for TEW32. The SystemVerilog port remains four
byte enables wide because a signal width cannot change at runtime.

`FullWordMacOnly` defaults to zero. Spatz enables it when FP16 FMA is
disabled because its controller accepts only aligned TEW32 MAC destinations.
Both FP32 FMA and widening FP16 SDOTP then use the whole accumulator word.
Tile loads, stores, moves and clears retain TEW8, TEW16 and TEW32 views.
Hosts that issue narrow MACs must leave this parameter disabled.

The host supplies the vector element width in `request_t.sew`. The mover
generates VRF addresses locally. Both directions share one accumulator slice
and element range, with tile reads taking priority. The controller bounds the requested length by
the selected row or column, the tile edge and `vl` before enqueueing a move.
It clamps `vstart` to the tile edge so a large starting index keeps every
byte disabled. A 16-element slice at TEW32 spans at most two 256-bit VRF
words. Each direction therefore uses one bit for the current word and one
for the last word. The mover computes the last index from the final element
at dispatch. Empty slices complete without requesting VRF read data.

The mover can buffer a VRF response while a tile read is active. Reset
clears the pending flag. The data register loads only on a response and
its contents are meaningful only while pending. The mover writes the
accumulator when the tile read path is idle. Both directions share one
address decoder for the first lane and one byte mask derived from the
slice length and `vstart`. The tile LSU has its own decoder and can access
a different tile concurrently.

For the 16 × 16 tile and 256-bit VRF port, the mover selects adjacent
physical rows for row transfers and groups of four physical columns for
column transfers. The following mapping applies to one VRF word.

| TEW | Elements | Row transfer | Column transfer |
| --- | ---: | --- | --- |
| 8 | 16 | Four packed words from one row | One byte from each of two columns across eight rows |
| 16 | 16 | Four pairs of words from adjacent rows | One halfword from each of four columns across four alternating rows |
| 32 | 8 | Eight consecutive words from one row | One word from each of eight rows in one column |

A full TEW32 slice uses two VRF words. The second word starts at element
eight. Narrow column writes align each lane once before distributing the
data and byte mask to the selected PEs.

`src/vme_pkg.sv` owns the command, completion, VRF, and tile-memory types.
`src/vme.sv` does not import
`spatz_pkg` or `rvv_pkg`. The adapter at
`hw/src/spatz_vme.sv` translates decoded Spatz requests into the
smaller VME command and converts the completion and tile-transfer channels
back to Spatz types. Elaboration-time checks reject mismatched architectural
or integration contracts before simulation.

## Area and storage trends

The first standalone IP used 86,530 bits of RTL state. At the end of the
storage study below, the packed configuration used 82,991 bits (4.09%
less) and implicit K rows used 84,015 bits (2.91% less).

### Full VME mapped estimates

The packed configuration uses 16×16 tiles, an 8×8 compute array, four
pipeline stages, FP32 FMA and widening FP16 SDOTP. FP16 FMA is disabled.
The comparison includes the entire `vme` hierarchy and excludes the
Spatz wrapper, VRF and L1.

| Metric | `a4fc719d1f25` | Shared products and row isolation | Reduction |
| --- | ---: | ---: | ---: |
| Mapped cell area (µm²) | 1,490,475 | 1,317,256 | 11.62% |
| Clock power (mW) | 22.56 | 3.11 | 86.22% |
| Sequential power (mW) | 30.13 | 27.96 | 7.19% |
| Combinational power (mW) | 52.08 | 43.68 | 16.12% |
| Total estimated power (mW) | 104.78 | 74.77 | 28.64% |

Yosys 0.35 mapped the design hierarchically to Nangate45 typical cells
with an ABC delay target of 1,053 ps. Each clock gate is counted as one
`CLKGATETST_X1` in both area and power. OpenSTA 2.4 used a 1.05263 ns
clock and per-bit activity and duty cycles from the VME inputs during
the 472-cycle request-to-response window of the M16×N16×K64 widening
MatMul. Both versions took 536 benchmark cycles. The input traces gave
identical activity annotations.

Power depends strongly on activity propagation. A sensitivity check
that also annotated selected internal register outputs reversed the
trend (173 mW to 867 mW). Neither estimate models all internal switching.
Use gate-level activity and a buffered, routed design before drawing
conclusions about silicon power. The unbuffered timing model has negative
slack in both builds and does not establish operation at 0.95 GHz.

### RTL state by revision

Verilator 5.020 elaboration used a 16×16 tile, an 8×8 compute array,
32-bit accumulator words, 256-bit VRF ports, eight in-flight IDs and four
pipeline stages. FP32 FMA and FP16 SDOTP were enabled, with FP16 FMA
disabled. Counts include the bits targeted by clocked nonblocking
assignments across all instances, before synthesis pruning. They exclude
the clock-gating latch. Every row includes 44,544 FPU pipeline bits and
32,768 accumulator data bits.

| RTL revision | Configuration or milestone | Total bits | Other state (bits) | Change from first IP |
| --- | --- | ---: | ---: | ---: |
| `d9418f608d92` | First standalone IP | 86,530 | 9,218 | Baseline |
| `87a011cb978d` | Dedicated tile LSU and cross-TEW tile punning | 88,024 | 10,712 | +1.73% |
| `65a52b53251c` | Distributed tile access and separate dispatch | 83,626 | 6,314 | -3.36% |
| `0a907038f816` | Implicit K rows before full-row buffering | 83,267 | 5,955 | -3.77% |
| `9439bf5332dc` | Implicit K rows with operand reuse | 84,035 | 6,723 | -2.88% |
| `e3403b8a540f` | Implicit K rows with K0 prefetch | 84,035 | 6,723 | -2.88% |
| `e3403b8a540f` | Packed SDOTP | 83,011 | 5,699 | -4.07% |
| `025289dccadd` | Shared slice length, implicit K rows | 84,015 | 6,703 | -2.91% |
| `025289dccadd` | Shared slice length, packed SDOTP | 82,991 | 5,679 | -4.09% |

The controller clips the selected row or column length once. This saves
10 bits in the two-entry LSU queue and 10 bits in the active request.
The 512-bit payload is initialized on request acceptance and needs no reset.

For a comparison that includes the dedicated tile LSU and tile punning
on both sides, use `87a011cb978d` as the baseline. Packed SDOTP saves
5,033 bits (5.72%) and implicit K rows save 4,009 bits (4.55%). The
accumulator zero flags alone fell from 4,096 to 1,024 bits, and pipeline
tags fell from 316 to 124 bits. The implicit operand buffer grew from
256 to 1,024 bits. K0 prefetch reuses that buffer.

### Generic synthesis

Yosys 0.35 with ABC produced the following generic cell counts. The tile
LSU was synthesized separately with eight memory ports and flattened
hierarchy. The full packed VME used hierarchical synthesis with FP32 FMA
enabled. The two scopes overlap and must not be added together.

| Scope | `87a011cb978d` | `e3403b8a540f` | Cell count reduction |
| --- | ---: | ---: | ---: |
| Tile LSU only | 313,689 | 21,097 | 93.27% |
| Full packed VME | Unavailable | 1,552,807 | Unavailable |

The full packed VME comparison uses a 16×16 tile, 8×8 PEs, four
pipeline stages, eight memory ports, FP32 FMA and FP16 SDOTP. Both
the reference and optimized builds use the same hierarchical flow
with FP16 FMA disabled.

| Full VME | Generic cells | Reduction from `e3403b8a540f` |
| --- | ---: | ---: |
| `e3403b8a540f` | 1,552,807 | — |
| `98daf8995406` | 1,464,029 | 5.72% |
| `39e709f6e2ec` | 1,420,989 | 8.49% |
| Optimized OPE datapaths | 1,273,213 | 18.01% |

The OPE changes save 147,776 generic cells (10.40%) relative to
`39e709f6e2ec`. The mapped flip-flop count drops from 81,135 to 80,175.
Each of the 64 PEs saves six SDOTP bits and nine FP32 FMA bits.
Both builds contain one clock-gating latch. Generic cell counts do
not measure physical area, clock frequency or energy.

#### Full VME cell breakdown

Each generic cell is counted once. The arithmetic and accumulator
rows include all 64 instances and their submodules. The remaining
compute-array logic includes routing, address decoding and feedback.

| Block | `39e709f6e2ec` | Optimized OPE datapaths | Share after optimization |
| --- | ---: | ---: | ---: |
| FP16 SDOTP | 599,616 | 460,224 | 36.15% |
| FP32 FMA | 459,776 | 451,392 | 35.45% |
| Accumulator tiles | 243,456 | 243,456 | 19.12% |
| Remaining compute array | 86,874 | 86,873 | 6.82% |
| Tile LSU | 21,343 | 21,343 | 1.68% |
| Controller, queues and scoreboard | 6,127 | 6,128 | 0.48% |
| MAC scheduler | 3,314 | 3,314 | 0.26% |
| Mover control and buffer | 390 | 390 | 0.03% |
| VME wrapper | 93 | 93 | 0.01% |
| **Total** | **1,420,989** | **1,273,213** | **100%** |

#### Isolated block measurements

For FP16 products accumulated in FP32, SDOTP normalization uses one
shifted sum for the mantissa and sticky reduction. The exponent is
adjusted in parallel. Yosys SAT proved all normalization outputs
equivalent for every binary input combination in this configuration.

| Synthesis scope | Before | After | Generic cell reduction |
| --- | ---: | ---: | ---: |
| Standalone normalization | 771 | 644 | 16.47% |
| One hierarchical SDOTP with three distributed pipeline registers | 9,291 | 9,080 | 2.27% |

The standalone normalization path fell from 29 to 25 generic logic
levels. Both SDOTP builds contain 416 flip-flops. These measurements
use separate synthesis tops and are outside the full VME comparison
at `39e709f6e2ec`.

The first SDOTP addition orders the two products once and inserts
the accumulator according to its exponent. Byte-grouped prefix ORs
provide the sticky bits for both alignment shifts. Yosys SAT verified
all outputs for each of the six reachable exponent orderings with
all other inputs unrestricted. Comparison codes `010` and `101` violate
transitivity and had unspecified outputs in the reference RTL.

| Synthesis scope | Before | After | Generic cell reduction |
| --- | ---: | ---: | ---: |
| Standalone first shift and add | 2,102 | 1,486 | 29.31% |
| One SDOTP with the normalization change above | 9,080 | 8,470 | 6.72% |

The standalone first shift and add path fell from 55 to 42 generic
logic levels. The SDOTP retains 416 flip-flops and the same three
pipeline stages.

Exponent preparation shares the product bias correction and uses the
same comparisons for exponent ordering, sign selection, zero detection
and subtraction control. Equal exponents preserve X, Y, Z order. The
format bias table uses constants derived from FPnew at elaboration.
Yosys SAT verified all outputs for unrestricted binary inputs in the
FP16-to-FP32 configuration.

| Synthesis scope | Before | After | Generic cell reduction |
| --- | ---: | ---: | ---: |
| Standalone exponent preparation | 1,128 | 626 | 44.50% |
| One SDOTP with both changes above | 8,470 | 7,958 | 6.04% |

The exponent preparation path fell from 61 to 40 generic logic levels.
The VME wrapper fixes the operation to SDOTP and disables sign inversion.
The specialized datapath omits the vector-sum selections and uses a
constant overflow threshold per enabled destination format. The second
adder reuses the minimum sign selected during exponent preparation.
This removes six pipeline bits without changing the register enables.

FMA aligns only the retained mantissa bits and computes the sticky bit
from a prefix OR. The middle stage carries a one-bit normalization
decision instead of the exponent difference. Both normalization
directions share the reduction of the low bits.

| Standalone unit, three distributed registers | Before | After | Reduction | Flip-flops |
| --- | ---: | ---: | ---: | ---: |
| FP16 → FP32 SDOTP after exponent preparation | 7,958 | 7,136 | 10.33% | 416 → 410 |
| FP32 FMA | 7,222 | 6,954 | 3.71% | 251 → 242 |
| FP16 FMA (optional) | 2,592 | 2,484 | 4.17% | 138 → 132 |

Across all SDOTP changes, the standalone count fell from 9,291 to
7,136 cells (23.19%). The standalone counts use separate synthesis
tops. Use the full hierarchy above for the integrated cost.

Yosys proved sequential equivalence for all six FMA formats with three
distributed pipeline registers. For the SDOTP wrapper, SAT compared all
eight supported format configurations both without registers and with
three distributed registers. The pipelined check covered five cycles
starting from reset with unrestricted register enables.
A 20,000-cycle Questa comparison exercised FP16 and FP32 FMA and FP16 →
FP32 SDOTP with randomized operands, special values, resets and stalls.

For one PE with 16 accumulator words, two transfer ports and 32-bit
words, selecting the data and zero flag in parallel reduced the standalone
`local_accumulator` count from 4,704 to 3,805 generic cells (19.11%).
The longest combinational path in the generic netlist fell from 18 to 6
logic levels. Both versions use 512 data bits and 16 zero flags.

For a 16×16 tile on an 8×8 PE array, each physical column shares a
write-data and byte-mask selector across its rows. TEW16 routes two
distinct words to a row pair. TEW8 and TEW32 enable one row. The
isolated `tile_word_routes` block in `compute_array.sv` dropped from
53,142 to 22,848 generic cells (57.01%) with the longest path unchanged
at 14 logic levels. Yosys SAT proved equivalent read data, write data
and byte enables for all binary inputs. This block sits outside the
standalone tile LSU.

With the same 16×16 tile and 8×8 PE array, `mover_routes` shares
row-move source selection across each physical column. Column moves
reuse the same four-column pattern across groups. Only the selected
group receives the data and byte enables. Isolated synthesis of the
combined read and write routes reduced the count from 78,732 to 52,983
generic cells (32.70%). The longest path stayed at 14 logic levels.
This measurement excludes lane alignment and the accumulator banks.

The mover and tile LSU can read different accumulator addresses in the
same cycle. Each read path independently selects a pair of adjacent
rows per column, then selects the column within each four-column group
for narrow elements. Column moves select the group directly. These
selectors add no pipeline registers or arbitration.

| Isolated routing block | Before read selection change | After | Cell reduction | Logic levels |
| --- | ---: | ---: | ---: | ---: |
| `tile_word_routes` | 22,848 | 17,729 | 22.40% | 14 → 9 |
| `mover_routes` | 52,983 | 43,792 | 17.35% | 14 → 10 |

Yosys SAT proved both blocks equivalent to their respective versions
before the read change for all binary inputs at the 16×16 tile and
8×8 PE configuration. Each row covers both read and write routing.

The separate `tile_pack` and `tile_unpack` logic in `compute_array.sv`
formats column writes once per 32-bit word and uses a balanced OR
reduction for column reads. Row reads apply the byte enables and read
qualifier together. With a 512-bit tile interface, isolated synthesis
of these two blocks together dropped from 7,413 to 3,319 generic cells
(55.23%) and from 30 to 18 logic levels. Yosys SAT verified the read
data, write data and write mask for all binary inputs, including
arbitrary lane selections.

For one row of eight SDOTP PEs, the accumulator read path selects the
halfword in parallel with element-width decoding, then masks the data
before the final byte shift. Forwarding bypasses both shifts. The
pipeline tag retains the write mask in physical byte positions.
Isolated synthesis of the feedback logic and tag mask generation
reduced the count from 1,902 to 1,811 generic cells (4.78%) and the
longest path from 17 to 7 logic levels. This scope excludes arithmetic
units, accumulator storage and pipeline registers. Yosys SAT verified
the addends, write data, byte enables and tag mask for all binary inputs.

Generic cells have different physical sizes. A physical area comparison
requires mapping both revisions to the same standard-cell library with
the same timing constraints.

## Integration boundary

The host processor owns ISA decode, vector-register dependencies, and
architectural retirement. VME owns matrix execution, resident tile state,
unit issue, and local resource hazards. `compute_array.sv` is a distributed PE
array: every PE contains its FPU/SDOTP datapath and local accumulator, keeping
the feedback path local as `accumulator -> FPU addend -> FPU result ->
accumulator`. There is no centralized tile-register-file wrapper or
accumulator broadcast back into the compute array.

`mover.sv` owns tile-to-vector and vector-to-tile request lifetime,
word sequencing, VRF response buffering, and retirement. `tile_lsu.sv`
aligns each tile slice once and distributes fixed-width words across the
memory ports. An unaligned 64-byte row spans nine 64-bit words. With eight
ports, port zero issues the ninth word after all first-group responses
arrive. Each port tracks acceptance and completion independently. A zero-length
slice completes without accessing memory or the accumulator. TCDM,
AXI, cache, and virtual-memory protocols remain in the host-side adapter.

`compute_array.sv` steers bank accesses. Each PE keeps one zero flag per
32-bit word in `local_accumulator.sv`. In the default configuration each PE
holds 16 words. The mover and tile LSU each select one of eight aligned
word pairs using a three-bit group address. Port 0 accesses the even word
and port 1 the odd word. The FPU retains separate read and write addresses.
The LSU transfers a row prefix starting at column zero or one column
element per beat. A single decoder maps column zero to the base physical
row and column. Each group of four logical columns then uses the same
mapping within its own group of physical columns. TEW8 packs all four
elements into one word. TEW16 packs two elements per word in adjacent
rows of one physical column. TEW32 uses four words in one physical row.
Reads and writes share a byte mask for partial rows and single elements.

The mover crosses the compute-array boundary with request metadata and one VRF word.
Mover and tile-LSU writes decode directly into bank-local enables, so partial
updates do not read and rewrite an entire accumulator slice. The expanded
per-PE accumulator buses therefore do not pass through `vme.sv`.

Compute, move, tile memory, and control operations enter independent `stream_fifo`
instances. `tile_scoreboard.sv` records logical-tile
readers and writers at dispatch and tracks RAW, WAR and WAW dependencies
by host instruction ID. Consecutive MACs use queue order and accumulator
forwarding. Other consumers wait for the final MAC writeback. Independent tiles can therefore issue to different
units in the same cycle. In the current Spatz integration, `matrix_enable_i[id]`
is a second tile-ordering check issued by the host matrix table. The host
checks vector-register dependencies separately at the shared VRF ports.

### Shared ports

Spatz arbitrates the two MAC reads as one pair against the VFU. It qualifies
`vrf_rvalid_i[1:0]` with the winner, so the scheduler consumes the pair only
when both data words are valid. The mover uses the third read port separately.
`vrf_rgnt_i[2]` acknowledges capture of the request. The mover waits for
`vrf_rvalid_i[2]` before consuming data, even when the grant has dropped.
The tile-to-vector path advances on the shared write port's acknowledgment.

The tile LSU drives memory requests through the VME boundary. In the
double-bandwidth configuration, Spatz arbitrates each memory port independently
between the VLSU and tile LSU. Each port gives the other client priority after
an accepted request and holds its selection under backpressure. A per-port
FIFO tracks the owner of each accepted request until its in-order response
returns. Both clients can issue concurrently on different ports.
`tile_mem_finished_o` and `tile_mem_store_finished_o` feed host memory
completion accounting.

For a future Ara integration, keep host-specific decode, VRF protocol
conversion, and memory-system protocol conversion in an Ara adapter. The VME
side should use decoded commands, tagged completions, VME-owned VRF channels,
and a generic tile-memory request/response interface. It must not contain a
second architectural decoder or architectural vector-register scoreboard.

## RTL structure

The host drives decoded commands into `vme.sv`. The wrapper connects the
execution units and exposes the VRF and memory ports. `vme_controller.sv`
dispatches each accepted command into one FIFO. An entry advances only
when its host enable, tile dependencies and destination unit permit issue.

| Queue | Depth | Bits per command | Payload bits |
| --- | ---: | ---: | ---: |
| MAC | 4 | 36 | 144 |
| Move | 4 | 31 | 124 |
| Zero or discard | 2 | 11 | 22 |
| Tile memory | 2 | 58 | 116 |

The scoreboard holds an 8-bit wait mask for each of the eight host IDs.
The host must keep each ID unique while its command is queued. The
controller checks this contract in simulation. Dispatch replaces the
consumer's mask and excludes its own ID. All six completion ports clear
producer bits in parallel, including in a mask written on the same edge.
A stalled consumer stays ready when a completed producer's ID is reused.
Only registered masks drive issue readiness.

For TEW8, TEW16 and TEW32, two tile ranges overlap when their IDs match
after ignoring the low bits discarded by either view. MAC ownership is
tracked in four groups of four TEW8 slices. The clear port expands its
selected group to a 16-bit mask for the accumulator banks.

The MAC scheduler fetches operands on VRF ports 0 and 1 and selects the
active lanes. Stalls hold the registered read addresses. The scheduler
computes offsets only for the next beat of the current command. In parallel
it selects the base addresses of the next command for a bubble-free handoff.
One MAC read enable requests both ports. Port 0 reads VS2 (rows) and
port 1 reads VS1 (columns). Both responses must be valid in the same cycle.
The mover reads on port 2 for vector-to-tile (`v2t_`) and writes on port 3
for tile-to-vector (`t2v_`). The tile LSU transfers a row or column slice.
A column transfer walks the accumulator one row at a time. The compute array owns accumulator
addressing and forwarding. The controller checks overlaps in TEW8 slices
until the final writeback, including after a host instruction ID is released.
An empty MAC can complete in the same cycle as an older MAC writes back.

A spatial beat updates one `ComputeEdge` by `ComputeEdge` region.
`BeatsPerEdge = TileEdge / ComputeEdge` and `BeatsPerTile = BeatsPerEdge²`.
For a nonempty tile, each reduction step visits
`ceil(tm / ComputeEdge) × ceil(tn / ComputeEdge)` regions. A full 16×16 tile
on an 8×8 array takes four spatial beats per step. The four-stage arithmetic
latency is configured independently. A partial tile may revisit an accumulator
before its result is available, so the scheduler checks each beat.

For a full tile, beats 0 through 3 start at (row, column) coordinates
(0, 0), (0, 8), (8, 0), and (8, 8). Each source address adds a shared
K offset and its own spatial offset to its base. With 256-bit VRF words,
eight 32-bit lanes occupy one word. Eight 16-bit lanes occupy half a word,
so advancing eight lanes can change the lane selection without changing the
word address.

### FP16 operand layout

Use implicit K rows for general-purpose integrations. Define
`VME_IMPLICIT_K_ROWS` for both the Spatz controller and the VME scheduler
and run software that supplies separate FP16 rows. The packed SDOTP option
places two K values in each 32-bit lane. Existing packed benchmarks use
the default build with the define omitted. Layout selection is fixed at
build time.

With `VME_IMPLICIT_K_ROWS`, the scheduler reads
FP16 groups four vector registers apart. When a full edge fits in a VRF
word, each port buffers the K rows once per instruction. The last response
feeds beat zero directly. Remaining beats use the saved words.
For TK=1 only K0 is read. For TK=2 a full tile takes five
unstalled cycles including the initial K0 read and four SDOTP issues.

On the last buffered beat, the scheduler can request K0 for the next
queued FP16 widening instruction with TK=2. The VRF uses the next ID
while the compute array and completion logic retain the current ID.
Only a complete pair on the retiring edge replaces K0. Otherwise, the
next instruction retries its normal K0 read. With a successful prefetch
and no stalls, consecutive full tiles start four cycles apart.

Both layouts feed the same SDOTP datapath. The host scoreboard, MAC
scheduler, and software must agree on the layout.

For `vtfmm.tvv mt0, v0, v16` with TM=TN=16 and TK=2, VS2 starts at v0
and VS1 at v16. Each 512-bit register spans two 256-bit VRF words.
The table lists (VS2, VS1) word addresses in request order within each beat.

| Tile beat | Packed pair | Implicit K0 | Implicit K1 | FP16 lanes within each implicit word (VS2, VS1) |
| --- | --- | --- | --- | --- |
| 0 | (0, 32) | (0, 32) | (8, 40) | low, low |
| 1 | (0, 33) | buffered | buffered | low, high |
| 2 | (1, 32) | buffered | buffered | high, low |
| 3 | (1, 33) | buffered | buffered | high, high |

### Shared VRF read ports in implicit mode

The Spatz cluster runs the same unpacked ELF for each revision, between
the first two retired `mcycle` reads. Counts are in cycles. The two
denial columns count simultaneous requests on ports 0/1 where the named
client lost arbitration. A denial can coincide with another stall.
Issue overlap counts `i_vfu.word_issued` and an accepted SDOTP beat in the
same cycle. Busy overlap counts VFU FPU or IPU busy together with an occupied
VME compute pipeline. All matrix beats in these windows were SDOTP.

| Kernel | Revision | Cycles | VFU denied | VME denied | Issue overlap | Busy overlap |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| FlashAttention Tq16 T64 D64 Dv64 | 0a907038f816 | 7,290 | 4 | 3 | 0 | 4 |
| FlashAttention Tq16 T64 D64 Dv64 | 9439bf5332dc | 6,902 | 0 | 0 | 0 | 0 |
| FlashAttention Tq16 T64 D64 Dv64 | e3403b8a540f | 6,902 | 0 | 0 | 0 | 0 |
| GEMM-ReLU M192 N64 K128 | 0a907038f816 | 73,446 | 0 | 0 | 0 | 0 |
| GEMM-ReLU M192 N64 K128 | 9439bf5332dc | 64,521 | 0 | 0 | 0 | 0 |
| GEMM-ReLU M192 N64 K128 | e3403b8a540f | 64,521 | 0 | 0 | 0 | 0 |

K-row buffering reduced kernel cycles in both workloads. K0 prefetch
gave no further cycle reduction. Neither unpacked schedule showed
increased overlap between VFU and SDOTP.

## Compute pipeline tags

The arithmetic result produced by an FMA or SDOTP lane does not retain the
identity of the command that generated it. `compute_array.sv` therefore shifts
one shared `pipe_tag` alongside the complete PE array. This is a metadata
pipeline, not an additional arithmetic-data pipeline and not one copy per PE.

The baseline four-stage compute pipeline consists of one shared
operand/addend stage followed by three arithmetic stages. The first
arithmetic stage registers X once per row and W once per column for each
format. Each PE retains its local addend. The tag has the same total depth:

```text
arithmetic: operand register -> FPU stage 1 -> FPU stage 2 -> FPU stage 3 -> result
metadata:   tag stage 0     -> tag stage 1 -> tag stage 2 -> tag stage 3
```

With four stages and FP32 FMA enabled, each PE shares two 12-bit
multipliers between FP32 FMA and the two FP16 products of SDOTP.
The FP32 cross products use operands held by the FP32 clock. A registered
enable per row isolates the FP32 product adder from the shared multipliers
on SDOTP beats and inactive rows. The FP16 products remain available to
SDOTP. Tag stage 2 selects the FP32 FMA or SDOTP result before the shared
writeback register. FP16 FMA retains a separate output register.

The final tag qualifies forwarding and accumulator writes with the row
and column masks. Configurations without shared products select the
arithmetic result at this stage.

The operand and addend registers capture only valid input beats. During
bubbles the tags continue to advance until the last result retires. In a
mixed-format array, each arithmetic clock runs only while a matching tag
is upstream of the final stage. Reset clears the tags, so the operand and
addend registers need no reset.

The array sets `GatedPipeline` only for the shared FP32 FMA and SDOTP
paths. Their register enables are tied high and their clocks stop when
idle. Leave this parameter disabled for a standalone unit that needs
`reg_enable_i` to hold data. Widening SDOTP carries the sign and quiet
bit of a special FP32 result through the middle stage. The exponent is
all ones and the remaining fraction bits are zero for both infinity and
canonical quiet NaN.

Each tag carries the following state for one spatial beat:

| Field | Purpose |
| --- | --- |
| `valid` | Marks an occupied compute-pipeline stage. |
| `completion` | Marks the final beat of the matrix instruction. |
| `id` | Identifies the instruction completed by the result. |
| `tile` | Selects the destination logical accumulator tile. |
| `beat` | Selects the destination spatial beat within that tile. |
| `mask` | Carries the byte lanes selected by the command's runtime TEW. |
| `row_active`, `col_active` | Select the active rows and columns of the current spatial beat. |

At the final stage, `tile` and `beat` select the local-accumulator write
address. PE (r, c) writes only when both `row_active[r]` and `col_active[c]`
are set. A matching
result tag also enables direct accumulator forwarding to the next MAC on the
same tile beat. All valid tags are reduced into `pipe_tile_busy_o`, which
prevents the mover, tile LSU, and incompatible compute accesses from touching
an in-flight tile beat. The scoreboard is notified with `id` only when a tag
marked `completion` reaches the result stage.

Keeping this identity in an explicit shared pipeline allows bubbles,
back-to-back operations on different tiles, partial shapes, and result
forwarding without deriving destination state from a timing counter.

## Zvt v0.4 tile-punning verification

The supported architectural views are TEW8, TEW16, and TEW32.  Their fixed
byte layout follows the Zvt v0.4 `punning()` algorithm.  TEW64 is outside the
current ELEN=32 implementation.  Arithmetic currently accumulates only into
the TEW32 view; narrower views remain available to tile load/store, move, and
zero instructions.

The controller uses a 16-bit mask for both dependency checks and `VTZERO`.
Each bit selects a 256-byte raw tile. For a 16 × 16 tile, the active TEW
determines how many aligned raw tiles one instruction clears.

| TEW | Independent tiles | Example | Raw tiles cleared | Words cleared |
| --- | ---: | --- | --- | ---: |
| 8 | 16 | `vtzero mt5` | 5 | 64 |
| 16 | 8 | `vtzero mt6` | 6–7 | 128 |
| 32 | 4 | `vtzero mt8` | 8–11 | 256 |

The raw tile index depends on the bank and physical row and column.
All four bytes of a word share that index. A cleared word reads as zero.
On its first partial write, the compute array supplies zeros for disabled
bytes and the PE writes the whole word. Later writes use byte enables.
`VTDISCARD` invalidates the entire tile context. Use `VTZERO` to initialize
selected tiles while preserving the rest of the context.

The cluster ISA test `sw/vme/isaTests/tile_punning.c` compares RTL readback
against an independent software implementation of the specification mapping.
The current coverage is:

| Requirement | Coverage |
| --- | --- |
| Fixed byte mapping between TEW8, TEW16, and TEW32 | Complete 3 x 3 write/read view matrix over the full tile state |
| TSS ignored tile-specifier bits | All 16 encodings for TEW16 and TEW32, with both row and column stores |
| Tile load/store instruction EEW | Mismatched instruction-EEW and `mtype.TEW` case |
| Vector/tile moves across TEW views | Both transfer directions on representative TEW pairs |
| Tile zero aliases | TEW8, TEW16, and TEW32 views with TEW8 full-state readback |
| Context save and restore | TEW8 state saved/restored through the mandatory TEW32 view, then checked through all three views |
| `vl`, `vstart`, and tail behavior | Not yet covered by the tile-punning test |
| Reserved encodings and illegal-instruction behavior | Not yet covered by the tile-punning test |

Simulation assertions at both the Spatz controller and VME ingress verify
that wider-TEW TSS aliases are canonical at the integration boundary and that
full-tile destinations are naturally aligned.  Mover and tile-LSU accumulator
accesses share `tile_address_decoder.sv`, eliminating independent copies of
the punning equations.  Its standalone test exhaustively checks all 12,288
TEW/tile/row/column combinations.  The combinational formal harness under
`formal/` proves the same mapping for arbitrary supported inputs with Yosys
SAT, without requiring a separate SymbiYosys installation.

Run the proof from `hw/ip/vme/formal` with:

```sh
yosys-0.25 yosys -q -s tile_address_decoder.ys
```

## Standalone smoke test

The standalone test models eight memory ports with one-cycle responses.
It checks all 28 aligned TEW8/16/32 zero operations by reading every raw tile
row, partial writes to cleared and live words, every LSU row prefix and all columns with independent
row readback, empty transfers, unaligned rows at all seven nonzero byte
offsets with guard bytes, context discard, a VRF round
trip with delayed grant and response, every mover row and column at all
three widths, partial moves with nonzero `vstart`, two dependent FP16 SDOTP commands with FP32 accumulation, and a 1 × 9
MAC that spans two spatial beats.
The scoreboard test checks cross-width aliases, concurrent completions,
MAC forwarding, and ID reuse while a consumer remains queued.

Run these commands from the IP directory with a configured Questa license.

```sh
mkdir -p build
cd build
vlib work
bender -d .. script vsim -t vme_test --vlog-arg="-sv -svinputport=compat -work work" > compile.tcl
vsim -c -do 'source compile.tcl; quit -f'
for top in tb_vme tb_vme_scoreboard tb_tile_address_decoder; do
  vsim -c "$top" -do 'run -all; quit -f'
done
```
