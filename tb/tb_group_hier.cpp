// Testbench for rtl/group/nand_group.sv with hierarchical units (HIER = 1,
// nand_unit_hier.sv): programs are placed and routed by the hierarchical group
// compiler (sim/group_mapper_hier.hpp), loaded through the configuration
// bus, run, and every gate's result is read back. Each run is checked against
// the dataflow simulator (sim/nand_executor.hpp) and, cycle for cycle,
// against the compiler's model of the group.
//   1. a 64-bit carry-lookahead adder (emit_cla_adder) spread over the group
//   2. random circuits with NOT gates and long-distance connections (20% or
//      2% of connections to any earlier gate)
//   3. process ownership: configuration writes from another process are ignored
#include "Vnand_group.h"
#include "verilated.h"

#include "group_mapper_hier.hpp"
#include "isa_lifter.hpp"
#include "nand_executor.hpp"

#include <cstdio>
#include <memory>
#include <random>
#include <vector>

using namespace brians_arch;

#ifndef TB_UNITS
#define TB_UNITS 32
#endif
#ifndef TB_E
#define TB_E 12   // exports per cluster: must match the group's HE parameter
#endif

static std::unique_ptr<Vnand_group> top;
static uint64_t ticks = 0;
static int fails = 0, checks = 0;

static void tick() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    ++ticks;
}
static void write(uint32_t addr, uint32_t data, uint16_t pid) {
    top->cfg_we = 1; top->cfg_addr = addr; top->cfg_data = data; top->cfg_pid = pid;
    tick();
    top->cfg_we = 0;
}
static uint32_t read(uint32_t addr) { top->rd_addr = addr; top->eval(); return top->rd_data; }
static void check(bool ok, const char* what) { ++checks; if (!ok) { ++fails; if (fails < 20) std::printf("FAIL: %s\n", what); } }

// Starts a run and returns the cycles until done (UINT32_MAX on timeout).
static uint32_t run(uint16_t pid, uint32_t limit = 100000) {
    write((1u << 24) | 0xFF01, 1, pid);   // go is registered here ...
    tick();                                // ... and clears every fired flag here
    for (uint32_t c = 1; c <= limit; ++c) {
        tick();
        if (top->done) return c;
    }
    return UINT32_MAX;
}

static group_hier::Params make_prm() { group_hier::Params p; p.units = TB_UNITS; p.E = TB_E; return p; }
static const group_hier::Params kPrm = make_prm();

// A new program: reset the group (all configuration 0), claim it again and
// write only the words that are not 0.
static void load(const group_hier::Mapping& m, uint16_t pid) {
    top->rst_n = 0; tick(); top->rst_n = 1; tick();
    write((1u << 24) | 0xFF00, pid, 0);
    for (auto& [a, d] : m.config_writes()) if (d) write(a, d, pid);
}
static void load_data(const group_hier::Mapping& m, uint16_t pid) {   // data words only (new input values)
    for (auto& [a, d] : m.config_writes())
        if (((a >> 24) == 0 && (a & 0xFFFF) >= 0x440 && (a & 0xFFFF) < 0x460) || ((a >> 24) == 1 && (a & 0xFFFF) >= 0xE000 && (a & 0xFFFF) < 0xE200)) write(a, d, pid);
}
// gate results, read once per run, 32 at a time
static std::vector<uint32_t> g_words;
static void snapshot() {
    g_words.assign(size_t(kPrm.units) * 8, 0);
    for (uint32_t u = 0; u < kPrm.units; ++u)
        for (uint32_t w = 0; w < 8; ++w) g_words[u * 8 + w] = read((u << 16) | (0x800 + w));
}
static uint8_t gate_value(uint32_t u, uint32_t g) { return (g_words[u * 8 + g / 32] >> (g % 32)) & 1; }

// Runs a mapped program and checks every gate against the reference values (bit -> value).
static void run_and_check(const group_hier::Mapping& m, const std::vector<NandInst>& prog, ProcessBitMemory& ref,
                          uint16_t pid, const char* name, bool verbose) {
    const auto model = group_hier::run_model(m);
    const uint32_t cyc = run(pid);
    snapshot();
    check(cyc == model.cycles, name);
    size_t wrong = 0;
    for (const auto& inst : prog) {
        const auto [u, g] = m.gate_of.at(inst.wb_addr);
        const uint8_t hw = gate_value(u, g);
        if (hw != ref.read_bit(inst.wb_addr) || hw != model.gval[u][g]) ++wrong;
    }
    check(wrong == 0, name);
    if (verbose || wrong || cyc != model.cycles)
        std::printf("  %-26s %5zu gates in %4u clusters on %2u units; reads: same cluster %5u, other cluster %4u, other unit %5u, inputs %4u: %u cycles (model %u), %zu wrong\n",
                    name, prog.size(), m.clusters_used, m.units_used, m.local_reads, m.cluster_reads, m.unit_reads, m.input_reads,
                    cyc, model.cycles, wrong);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    top = std::make_unique<Vnand_group>();
    top->rst_n = 0; tick(); tick(); top->rst_n = 1; tick();
    std::mt19937_64 rng(2026);
    const uint16_t PID = 5;
    write((1u << 24) | 0xFF00, PID, 0);   // claim the free group
    check(read((1u << 24) | 0xFF00) == PID, "claim group");
    std::printf("group of hierarchical units: %u units x 16 clusters x 16 NAND gates, 16-entry windows, %u imports and %u exports per cluster,\n"
                "  %u network ports per unit, Benes network of %u ports, %u shared process bits\n", kPrm.units, kPrm.I, kPrm.E, kPrm.P,
                kPrm.net_ports(), kPrm.SH);

    // 1. 64-bit adder across the group
    {
        std::vector<uint64_t> A(64), B(64);
        for (int i = 0; i < 64; ++i) { A[i] = uint64_t(i); B[i] = uint64_t(64 + i); }
        uint64_t next = 1000;
        std::vector<NandInst> prog;
        const auto sum = MultiIsaLifter::emit_cla_adder(prog, PID, A, B, 128, [&] { return next++; });
        const uint64_t pats[] = {0, 1, ~0ull, 0x8000000000000000ull, 0x5555555555555555ull, 0xAAAAAAAAAAAAAAAAull};
        int bad = 0;
        for (int t = 0; t < 24; ++t) {
            const uint64_t a = t < 6 ? pats[t] : rng(), b = t < 6 ? pats[(t * 5 + 2) % 6] : (t == 6 ? ~a : rng());
            auto val = [&](uint64_t x) -> uint8_t { return x < 64 ? (a >> x) & 1 : x < 128 ? (b >> (x - 64)) & 1 : 0; };
            const auto m = group_hier::map_program(prog, val, kPrm);
            if (t == 0) load(m, PID); else load_data(m, PID);
            ProcessBitMemory ref;
            for (uint64_t x = 0; x <= 128; ++x) ref.write_bit(x, val(x));
            execute_turing_program(ref, prog);
            run_and_check(m, prog, ref, PID, "64-bit adder", t == 0);
            uint64_t got = 0;
            for (int i = 0; i < 64; ++i) { const auto [u, g] = m.gate_of.at(sum[size_t(i)]); got |= uint64_t(gate_value(u, g)) << i; }
            if (got != a + b) ++bad;
            check(got == a + b, "adder sum");
        }
        std::printf("  64-bit adder: 24 additions, %d wrong sums\n", bad);
    }

    // 2. random circuits
    {
        struct Case { uint32_t n, global_pct; };
        // sizes that fit 32 hierarchical units (see README: about 55% of the gates
        // for mostly local wiring, about 30% with 20% long-distance wiring)
        const std::vector<Case> cases = {{64, 20}, {700, 20}, {1500, 20}, {2500, 20}, {2000, 2}, {4500, 2}};
        for (auto [n, gp] : cases)
            for (int t = 0; t < 3; ++t) {
                std::vector<NandInst> prog;
                const uint64_t inputs = 200;
                for (uint32_t i = 0; i < n; ++i) {
                    auto pick = [&]() -> uint64_t {
                        const uint32_t r = uint32_t(rng() % 100);
                        if (i == 0 || r < 15) return rng() % inputs;                                // a primary input
                        if (r < 100 - gp) return 1000 + i - 1 - rng() % std::min<uint32_t>(i, 12);   // a recent gate
                        return 1000 + rng() % i;                                                     // any earlier gate
                    };
                    const uint64_t l = pick(), r = rng() % 10 == 0 ? l : pick();                    // some NOT gates
                    prog.push_back(NandInst{PID, l, r, 1000 + i, 0});
                }
                std::vector<uint8_t> in(inputs);
                for (auto& v : in) v = uint8_t(rng() & 1);
                auto val = [&](uint64_t x) -> uint8_t { return x < inputs ? in[x] : 0; };
                group_hier::Mapping m;
                try { m = group_hier::map_program(prog, val, kPrm); }
                catch (const group_hier::MapError& e) { std::printf("  random %u gates, %u%% global: does not map (%s)\n", n, gp, e.what()); check(false, "random circuit maps"); continue; }
                load(m, PID);
                ProcessBitMemory ref;
                for (uint64_t x = 0; x < inputs; ++x) ref.write_bit(x, in[x]);
                execute_turing_program(ref, prog);
                char name[64];
                std::snprintf(name, sizeof name, "random, %u%% global, #%d", gp, t + 1);
                run_and_check(m, prog, ref, PID, name, true);
            }
    }

    // 3. process ownership
    {
        const uint32_t w0 = (1u << 24) | 0;
        const uint32_t before = read(w0);
        write(w0, ~before, 9);                       // another process: ignored
        check(read(w0) == before, "write from another process is ignored");
        write((1u << 24) | 0xFF00, 9, 9);            // cannot take the group either
        check(read((1u << 24) | 0xFF00) == PID, "another process cannot take the group");
        write(w0, ~before, PID);                     // the owner can
        check(read(w0) == ~before, "owner writes");
        write(w0, before, PID);
        write((1u << 24) | 0xFF00, 0, PID);          // release
        check(read((1u << 24) | 0xFF00) == 0, "owner releases the group");
        write((1u << 24) | 0xFF00, 9, 9);            // now another process can claim it
        check(read((1u << 24) | 0xFF00) == 9, "free group can be claimed");
        std::printf("  process ownership: checked\n");
    }

    std::printf("%d checks, %d failures, %llu cycles simulated\n", checks, fails, (unsigned long long)ticks);
    if (!fails) std::printf("ALL TESTS PASSED\n");
    top->final();
    top.reset();
    return fails ? 1 : 0;
}
