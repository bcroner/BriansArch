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

Rough size at 256 units: about 66 million 2-to-1 multiplexer equivalents
(96% of them the units' internal crossbars) and 2.4 million flip-flops of
configuration and state, for 65,536 NAND gates: on the order of half a
billion transistors. A cycle as written passes a port selector, 29 network
stages and an operand selector; a fast clock needs pipeline registers in
the network, which the valid flags make safe.

    verilator --cc --exe --build -O2 -Wno-fatal -Wno-lint -Wno-style --Mdir obj_group -GUNITS=16 \
      --top-module nand_group rtl/group/*.sv tb/tb_group.cpp \
      -CFLAGS "-O1 -std=c++20 -I$PWD/sim -DTB_UNITS=16" -o tb_group
    ./obj_group/tb_group
