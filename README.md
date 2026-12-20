# BriansArch
next generation (post von Neumann) computer processor architecture ICPU and GPU)

## Groups of interconnected units (`rtl/group/`)

A group joins UNITS units (256 in the architecture: 65,536 NAND gates) so
that all of them can work on one process:

* **Unit** (`nand_unit_xbar.sv`): 256 NAND gates behind a crossbar. Each gate
  operand can read any of the unit's gate outputs, its 128 network inputs, its
  32 data bits, a constant, or any of the group's 512 shared process bits.
  Gates fire dataflow style: once, in the first cycle both operands are valid;
  results are registered, so any wiring is safe.
* **Network** (`benes_network.sv`): a Beneš network over all units' ports
  (128 out and 128 in per unit; 32,768 ports and 475,136 switches at 256
  units). Any gate can feed any gate of the group; values travel with their
  valid flags, so the dataflow rule works across units.
* **Group** (`nand_group.sv`): the units, the network, the shared process
  bits (inputs every unit reads directly, without a network port), a run
  control and a process ID: the group belongs to one process, and
  configuration writes from any other process are ignored.
* **Compiler** (`sim/group_mapper.hpp`): places a NAND program on a group
  (gates next to their operands, spread evenly), puts the most-read inputs in
  the shared bits, gives every signal that crosses units a port pair, routes
  all of them as one permutation (looping algorithm) and produces the
  configuration writes. It also models the group cycle by cycle.

Results (`tb/tb_group.cpp`, RTL at 16 units; every gate checked against the
dataflow simulator, every run's cycle count against the model):

| program | gates | cross-unit signals | peak ports used (of 128) | cycles |
|---|---|---|---|---|
| 64-bit carry-lookahead adder, 24 additions | 2,887 | 1,021 | 106 | 28 |
| random, mostly local wiring | 4,096 (whole group) | 212-239 | 39 | 749-866 |
| random, 20% long-distance wiring | 700 | 283-316 | 52 | 94-111 |

At full size (256 units, compiler and model): 18 independent 64-bit adders
(51,966 gates, 79% of the group) route and give the right sums in 28 cycles;
20 adders (88%) do not route, because the adders' long carry wires need more
than 128 ports in some units. The full-size RTL lints clean
(`--unroll-count 100000 -GUNITS=256`).

Rough size at 256 units: about 133 million 2-to-1 multiplexer equivalents
(each gate operand chooses among 930 sources; these selectors are 92% of
the total) and 2.4 million flip-flops of configuration and state, for
65,536 NAND gates: roughly 0.86 billion transistors. A cycle as written
passes a port selector, 29 network stages and an operand selector; a fast
clock needs pipeline registers in the network, which the valid flags make
safe.

    verilator --cc --exe --build -O2 -Wno-fatal -Wno-lint -Wno-style --Mdir obj_group -GUNITS=16 \
      --top-module nand_group rtl/group/*.sv tb/tb_group.cpp \
      -CFLAGS "-O1 -std=c++20 -I$PWD/sim -DTB_UNITS=16" -o tb_group
    ./obj_group/tb_group

## Hierarchical units: 16 one-cycle choices per gate (`nand_unit_hier.sv`)

`nand_group` with `HIER = 1` uses units in which each gate operand chooses
among only 16 sources in one cycle, and everything farther away costs more
cycles, like levels of cache:

| level | path | extra cycles |
|---|---|---|
| same cluster (16 gates) | window entry = the gate | 0 |
| other cluster, same unit | export -> unit switch -> import register | +1 |
| input (data, shared bit, constant) | unit switch -> import register | +1 |
| other unit of the group | export -> unit switch -> network register -> Beneš network -> unit switch -> import register | +2 |
| relay through a third unit (when the source unit's network outputs are used up) | | +2 per hop |

A unit is 16 clusters of 16 gates. Each cluster has a 16-entry window (its
own gates or its 8 import registers) and exports any of its gates to the
unit switch, a registered crossbar (one value can feed many clusters) that
also drives the unit's 128 network ports. Valid flags travel through every
register, so the whole group still works on one process with the same
dataflow rule. The compiler (`sim/group_mapper_hier.hpp`) assigns units as
for crossbar units, packs each unit's clusters under the window, import and
export limits, and routes the network, using relays when needed. A gate that
fits no cluster of its unit spills to the units holding its operands, then to
the nearest units with room, instead of failing the whole program: up to 13
adders this moves only a handful of gates, and it nearly doubles what fits.

Tested on the RTL at 32 units (`tb/tb_group_hier.cpp`; every gate checked
against the dataflow simulator, every cycle count against the model): a
64-bit adder (24 additions, 53 cycles), random circuits up to 4,500 gates,
process ownership. The full 256-unit group lints clean, and the simulator
tests run 15 adders on it.

| per 256-unit group (65,536 gates) | crossbar units | hierarchical units |
|---|---|---|
| 2-to-1 multiplexer equivalents | 133 million | 36 million |
| flip-flops | 2.4 million | 2.6 million |
| transistors, roughly | 0.86 billion | 0.28 billion |
| 256 groups | ~219 billion (two-die package) | ~71 billion (one die) |
| 64-bit adders that fit (compiler + model) | 18 (79% of the gates), 28 cycles | 15 (66%), 53-58 cycles |
| random, mostly local wiring | the whole group | about 55% |
| random, 20% long-distance wiring | the whole group | about 35% |
| adder gates per billion transistors | about 60,000 | about 157,000 |

The 16-entry windows cut the operand selectors from 476,000 to 7,700
multiplexers per unit. Per transistor the hierarchical unit now holds about
2.6 times as many adder gates as the crossbar unit, and about 1.7 times as
many gates of mostly local random circuits, at about twice the latency.
(Hierarchical figures are for the default of 12 exports per cluster.)

### Making the unit switch cheaper

The unit switch (256 outputs, each choosing among 450 inputs) is 74% of a
hierarchical unit. `sim/tests/hier_bench.cpp` measures each option with the
compiler and model (64-bit adders on 256 units; size at 6 transistors per
2-to-1 multiplexer and 24 per flip-flop):

| unit switch | transistors per group | adders | adders per billion transistors |
|---|---|---|---|
| crossbar, 16 exports per cluster (`HE = 16`) | 0.304 billion | 15 | 49 |
| crossbar, 12 exports per cluster (default) | 0.276 billion | 15 | 54 |
| crossbar, 8 exports per cluster | 0.247 billion | 15 | 61 |
| two stages through 128 shared lanes | 0.270 billion | 11 | 41 |
| crossbar, 64 network ports per unit | 0.224 billion | 8 | 36 |

A two-stage switch does not pay: a busy unit sends about 150-200 different
values through its switch, and a two-stage switch with that many lanes costs
as much as the crossbar. Halving the network ports starves the adders of
connections between units. Fewer exports per cluster narrows the switch,
but a cluster whose gates are read from many other clusters runs out of
exports. The compiler answers that with logic duplication: when a gate's
cluster has no export left, it computes the gate again (the same NAND of the
same operands) in the reader's cluster, following the chain back when the
copy's own operands are starved too, and undoes any try that does not fit.
With duplication, 12 exports fits everything 16 does in every test above (a
few copies per circuit: 7 or 8 in a 2,500-gate circuit with 20% long-distance
wiring), so 12 is the default. With 8, adders still fit, but random circuits
with long-distance wiring need many copies and sometimes fail.

    cmake -S . -B build && cmake --build build && ./build/hier_bench 12 128

    verilator --cc --exe --build -O2 -Wno-fatal -Wno-lint -Wno-style --Mdir obj_group_hier -GUNITS=32 -GHIER=1 \
      --top-module nand_group rtl/group/*.sv tb/tb_group_hier.cpp \
      -CFLAGS "-O1 -std=c++20 -I$PWD/sim -DTB_UNITS=32" -o tb_group_hier
    ./obj_group_hier/tb_group_hier
