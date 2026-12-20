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
export limits, and routes the network, using relays when needed.

Tested on the RTL at 32 units (`tb/tb_group_hier.cpp`; every gate checked
against the dataflow simulator, every cycle count against the model): a
64-bit adder (24 additions, 53 cycles), random circuits up to 3,500 gates,
process ownership. The full 256-unit group lints clean.

| per 256-unit group (65,536 gates) | crossbar units | hierarchical units |
|---|---|---|
| 2-to-1 multiplexer equivalents | 133 million | 40 million |
| flip-flops | 2.4 million | 2.7 million |
| transistors, roughly | 0.86 billion | 0.30 billion |
| 256 groups | ~219 billion (two-die package) | ~78 billion (one die) |
| 64-bit adders that fit (compiler + model) | 18 (79% of the gates), 28 cycles | 8 (35%), 53 cycles |
| random, mostly local wiring | the whole group | about 45% |
| adder gates per billion transistors | about 60,000 | about 77,000 |

The 16-entry windows cut the operand selectors from 476,000 to 7,700
multiplexers per unit; most of what remains (74%) is the unit switch. Per
transistor the hierarchical unit holds about 1.3 times as many gates of
these programs, at about twice the latency. The compiler packs clusters
greedily; better packing would raise the fraction of gates used.

    verilator --cc --exe --build -O2 -Wno-fatal -Wno-lint -Wno-style --Mdir obj_group_hier -GUNITS=32 -GHIER=1 \
      --top-module nand_group rtl/group/*.sv tb/tb_group_hier.cpp \
      -CFLAGS "-O1 -std=c++20 -I$PWD/sim -DTB_UNITS=32" -o tb_group_hier
    ./obj_group_hier/tb_group_hier
