# BriansArch changes

## Hierarchical units: logic duplication; 12 exports per cluster by default

* `sim/group_mapper_hier.hpp`: when a gate's cluster has no export left for a
  reader in another cluster, the compiler copies the gate (the same NAND of
  the same operands, written to a fresh bit) into the reader's cluster,
  following the chain back through operands that are starved too; every try
  is undone if the copy and its reader do not both fit. `Mapping::duplicated`
  counts the copies.
* With duplication, 12 exports per cluster fits everything 16 does (adders,
  random circuits local and long-distance), so the default is now 12
  (`nand_unit_hier.sv` `E`, `nand_group.sv` `HE`, `Params::E`): about 9% fewer
  transistors (0.28 billion per 256-unit group).
* `tb/tb_group_hier.cpp`: adds 1,500-gate circuits with 20% long-distance
  wiring (they failed to map with 12 exports before duplication).

## Hierarchical units: spilling, and the switch measured

* `sim/group_mapper_hier.hpp`: a gate that fits no cluster of its unit spills
  to the units holding its operands, then to the nearest units with room. A
  256-unit group now fits 15 64-bit adders (was 8), and random circuits of
  mostly local wiring up to about 4,500 gates on 32 units (was about 3,500).
* `sim/tests/hier_bench.cpp` (built by CMake as `hier_bench`): capacity and
  size for exports per cluster and network ports per unit. A two-stage unit
  switch with shared lanes was tried and dropped: at the lane count adders
  need it costs as much as the crossbar.
* `nand_group.sv`: `HE` sets the hierarchical units' exports per cluster
  (16, or 12 for 9% fewer transistors with mostly local programs).
* `tb/tb_group_hier.cpp`: random circuits up to 4,500 gates; `TB_E` matches `HE`.
* `sim/tests/sim_tests.cpp`: 15 adders on 256 hierarchical units.

## Hierarchical units: 16 one-cycle choices per gate

* `rtl/group/nand_unit_hier.sv`: 16 clusters of 16 gates; each gate operand
  chooses among a 16-entry window; other clusters +1 cycle, inputs +1, other
  units +2 (+2 per relay hop). `nand_group.sv` takes `HIER = 1` to use it.
  Lints clean at 32 and 256 units.
* `sim/group_mapper_hier.hpp`: compiler (unit assignment, cluster packing,
  ports, relays, Beneš routing) and cycle model.
* `tb/tb_group_hier.cpp`: the RTL at 32 units: 64-bit adder, random circuits,
  process ownership; exact and cycle-exact. Both group testbenches now reset
  and write only nonzero configuration words, and read results 32 at a time.
* `sim/tests/sim_tests.cpp`: adders on 32 and 256 hierarchical units.
* The size estimate for crossbar units is corrected: with the 512 shared
  bits, each operand selector has 930 sources, so a 256-unit group is about
  0.86 billion transistors (it was given as about half a billion).

## Groups of interconnected 256-NAND units

* `rtl/group/`: crossbar unit, Beneš network and group (256 units, 65,536
  NAND gates, in the architecture) with shared process bits and a process ID.
  Lints clean with `-Wall` at 4, 16 and 256 units.
* `sim/group_mapper.hpp`: group compiler (placement, port allocation, Beneš
  routing, configuration writes) and a cycle-level model of the group.
* `tb/tb_group.cpp`: Verilator testbench: a 64-bit adder spread over the
  group, random circuits up to the whole group, process ownership. Every gate
  is checked against the dataflow simulator and every run's cycle count
  against the model.
* `sim/tests/sim_tests.cpp`: 146 more tests: Beneš routing up to 32,768
  ports, adders on 16- and 256-unit groups, refusal of programs that do not fit.
* CI: the workflow file was not valid YAML (a step without a command, a
  misindented step, a step with two `run:` keys), so it could not run. Rewritten
  with every step, plus the group lint and testbench.

# BriansArch fixes

Before these changes, every CI run failed: the simulator did not compile, its
self-test never finished, and the RTL failed `verilator --lint-only -Wall`.
Now the lint passes clean, the simulator and its tests pass, and a cycle-level
testbench drives the PCIe bridge and tile and checks every result bit.

## Simulator (`sim/`)

1. **Did not compile** (`brians_arch_sim.cpp`): `mem.is_clean(inst_l: prog[i].l_addr)`
   is not C++. Fixed.
2. **Self-test never finished**: every write-back bit was marked DIRTY before
   execution, and `ADD RAX, RCX` writes RAX, so the adder waited forever for RAX's
   input bits. In Release builds `assert` is compiled out, so the loop spun until
   CI timed out (40 to 80 minutes per run). Now:
   - the lifters give each result fresh bits and remap the guest register to them
     (single assignment), so an instruction reads its sources before they are replaced;
   - the executor (`sim/nand_executor.hpp`) builds the dependency graph once, fires
     instructions in waves of up to 65,536 per cycle as before, and reports a bit
     written twice or a dependency cycle as an error instead of hanging;
   - checks use real errors, not `assert`, so Release builds still check.
3. **Kogge-Stone adder gave wrong sums for long carries** (`isa_lifter.hpp`): the
   group-propagate update was skipped when `i + d >= W`, but the next stage reads
   `p[i]` itself. With the original line, 229 of 2,560 adder tests fail; the
   self-test's 0xFFFFFFFF + 1 did not reach the affected bits.
4. **x86-64 lifter** now lifts `48 01 /r` only in its register form (ModRM mod = 11).
5. **Netlist loader**: gates with a constant output were never written (execution
   stalled), and a truth-table row of a gate with no inputs consumed the next line.
   Both fixed; constant gates use optional constant-0 and constant-1 bits.

## RTL (`rtl/`)

1. **Lint errors** (`nand_unit_256.sv`): each operator's 64-bit `next_ip` and
   176-bit `cache_out` were connected to single bits. They are now per-operator arrays.
2. **Instructions did not fit the bus**: a 320-bit instruction cannot travel in one
   256-bit beat, so `cond_branch_ip` was never loaded, and operand data bits were
   never loaded at all (all zero). The unit now uses the `PROTO_LOAD_CACHE` state:
   256 instruction beats, then 256 cache beats carrying the branch target, block
   tag, 16 data bits and 16 clean flags.
3. **Upper tree levels fired too early**: every operator saw an all-CLEAN cache
   block, so levels 1 to 7 fired on the first cycle using cache bits instead of
   their children's results. Operators now know which operands are wired to a child
   (`cascade_*_wired`) and wait for it.
4. **Result could change after firing**: an operator whose operand is also its
   write-back bit overwrote that operand when it fired, and its combinational output
   then changed. The result is now latched at firing (`result_reg`).
5. **Bridge deadlock** (`pcie_tile_bridge.sv`): beats were refused while the target
   unit was busy, but a unit is busy from its first load beat, so the remaining
   beats were never accepted. The bridge now accepts beats while the unit is idle or
   loading (`unit_accept`).
6. **Results were never drained**: a unit left DRAIN only when selected with the
   single line low, which the bridge never did, and the tile reported "done" only
   for the currently selected column. The tile now reports which unit in each lane
   holds a result (`lane_unit_done`, `lane_done_col`); the bridge points the lane at
   it, sends the result on `m_axis` with a proper `tready` handshake, and then
   releases the unit to IDLE.
7. `compute_tile_16x16` and `pcie_tile_bridge` take `ROWS`/`COLS` parameters
   (default 16 x 16) so a testbench can build a small tile.

## Tests

    # simulator (also run by ctest)
    cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build

    # RTL testbench (Verilator 5)
    verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style --top-module tb_tile \
      rtl/pkg/brians_arch_pkg.sv rtl/core/nand_operator.sv rtl/core/nand_unit_256.sv \
      rtl/tile/compute_tile_16x16.sv rtl/io/pcie_tile_bridge.sv tb/tb_tile.sv -o tb_tile
    ./obj_dir/tb_tile

- `sim/tests/sim_tests.cpp`: 3,205 checks, all passing. Adders of every width from
  1 to 64 bits; chains of x86-64, RISC-V and SPIR-V adds against a reference; a BLIF
  full adder, inverter and constant gates; executor error cases.
- `tb/tb_tile.sv`: loads random 256-instruction programs into several units at once
  through the bridge, with random host backpressure, and checks all 256 result bits
  of each against a reference model of the NAND tree. It also checks reuse of a
  drained unit and that beats for another tile or a missing lane are dropped.
  Passes with 8 different random seeds; 11 to 13 cycles from the last load beat to
  the third result being handed to the host.
