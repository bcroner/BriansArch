// Tests for the NAND dataflow simulator, the ISA lifters and the netlist loader.
// Build: g++ -std=c++20 -O2 -Isim sim/tests/sim_tests.cpp -o sim_tests
#include "isa_lifter.hpp"
#include "group_mapper.hpp"
#include "group_mapper_hier.hpp"
#include "nand_executor.hpp"
#include "netlist_loader.hpp"
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

using namespace brians_arch;

static int tests = 0, fails = 0;
static void check(bool ok, const std::string& what) {
    ++tests;
    if (!ok) { ++fails; if (fails <= 20) std::printf("FAIL: %s\n", what.c_str()); }
}

struct Machine {
    ProcessBitMemory mem;
    GuestRegisterFile rf;
    Machine(uint32_t regs, uint32_t width) {
        rf = MultiIsaLifter::init_guest_regs(regs, width, [&]() { return mem.alloc_stack_bits(1); },
                                             [&](uint64_t a, uint8_t v) { mem.write_bit(a, v); });
    }
    auto alloc() { return [this]() { return mem.alloc_stack_bits(1); }; }
    uint64_t get(uint32_t r) const {
        uint64_t v = 0;
        for (uint32_t b = 0; b < rf.reg_width; ++b) v |= uint64_t(mem.read_bit(rf.reg_bits[r][b])) << b;
        return v;
    }
    void set(uint32_t r, uint64_t v) {
        for (uint32_t b = 0; b < rf.reg_width; ++b) mem.write_bit(rf.reg_bits[r][b], uint8_t((v >> b) & 1));
    }
};

static uint64_t mask(uint32_t w) { return w == 64 ? ~0ULL : ((1ULL << w) - 1); }

int main() {
    std::mt19937_64 rng(2026);
    const uint64_t patterns[] = {0, 1, 2, 0x7FFFFFFFFFFFFFFFULL, 0x8000000000000000ULL, ~0ULL,
                                 0x00000000FFFFFFFFULL, 0xFFFFFFFF00000000ULL, 0x5555555555555555ULL,
                                 0xAAAAAAAAAAAAAAAAULL, 0x0F0F0F0F0F0F0F0FULL};

    // 1. Adder at every width 1..64, special patterns and random values.
    for (uint32_t w = 1; w <= 64; ++w) {
        for (int t = 0; t < 40; ++t) {
            const uint64_t a = (t < 11 ? patterns[t] : rng()) & mask(w);
            const uint64_t b = (t < 11 ? patterns[(t * 7 + 3) % 11] : rng()) & mask(w);
            Machine m(2, w);
            m.set(0, a); m.set(1, b);
            std::vector<NandInst> prog;
            auto sum = MultiIsaLifter::emit_cla_adder(prog, 1, m.rf.reg_bits[0], m.rf.reg_bits[1],
                                                      m.rf.zero_bit, m.alloc());
            execute_turing_program(m.mem, prog);
            uint64_t got = 0;
            for (uint32_t i = 0; i < w; ++i) got |= uint64_t(m.mem.read_bit(sum[i])) << i;
            check(got == ((a + b) & mask(w)), "adder width " + std::to_string(w));
        }
    }
    std::printf("adder, widths 1-64:      %d tests, %d failures\n", tests, fails);

    // 2. x86-64: ADD r/m64, r64 between all register pairs, including ADD RAX, RAX,
    //    and a chain where later instructions read earlier results.
    int before = tests;
    for (int t = 0; t < 200; ++t) {
        Machine m(8, 64);
        uint64_t ref[8];
        for (int r = 0; r < 8; ++r) { ref[r] = (t < 11 && r < 2) ? patterns[(t + r) % 11] : rng(); m.set(r, ref[r]); }
        std::vector<uint8_t> code;
        for (int k = 0; k < 4; ++k) {
            const uint8_t src = uint8_t(rng() % 8), dst = uint8_t(rng() % 8);
            code.insert(code.end(), {0x48, 0x01, uint8_t(0xC0 | (src << 3) | dst)});
            ref[dst] += ref[src];
        }
        auto prog = MultiIsaLifter::lift_x86_64(code, 1, m.rf, m.alloc());
        execute_turing_program(m.mem, prog);
        bool ok = true;
        for (int r = 0; r < 8; ++r) ok = ok && m.get(r) == ref[r];
        check(ok, "x86-64 chain of 4 ADDs, trial " + std::to_string(t));
    }
    {   // Memory-form ModRM (mod != 11) is not a register ADD and must be skipped.
        Machine m(8, 64);
        m.set(0, 5); m.set(1, 7);
        std::vector<uint8_t> code = {0x48, 0x01, 0x08};  // ADD [RAX], RCX
        auto prog = MultiIsaLifter::lift_x86_64(code, 1, m.rf, m.alloc());
        check(prog.empty() && m.get(0) == 5, "x86-64 memory operand form is not lifted as a register ADD");
    }
    std::printf("x86-64 lifter:           %d tests\n", tests - before);

    // 3. RISC-V RV32 ADD, 32-bit registers, x0 stays zero.
    before = tests;
    for (int t = 0; t < 200; ++t) {
        Machine m(32, 32);
        uint64_t ref[32] = {0};
        for (int r = 1; r < 32; ++r) { ref[r] = rng() & 0xFFFFFFFFULL; m.set(r, ref[r]); }
        std::vector<uint32_t> code;
        for (int k = 0; k < 4; ++k) {
            const uint32_t rd = uint32_t(rng() % 32), rs1 = uint32_t(rng() % 32), rs2 = uint32_t(rng() % 32);
            code.push_back((rs2 << 20) | (rs1 << 15) | (0u << 12) | (rd << 7) | 0x33u);
            if (rd != 0) ref[rd] = (ref[rs1] + ref[rs2]) & 0xFFFFFFFFULL;
        }
        auto prog = MultiIsaLifter::lift_riscv32(code, 1, m.rf, m.alloc());
        execute_turing_program(m.mem, prog);
        bool ok = true;
        for (int r = 0; r < 32; ++r) ok = ok && m.get(uint32_t(r)) == ref[r];
        check(ok, "RV32 chain of 4 ADDs, trial " + std::to_string(t));
    }
    std::printf("RISC-V lifter:           %d tests\n", tests - before);

    // 4. GPU shader: SPIR-V OpIAdd (opcode 128, word count 5).
    before = tests;
    for (int t = 0; t < 200; ++t) {
        Machine m(16, 64);
        uint64_t ref[16];
        for (int r = 0; r < 16; ++r) { ref[r] = rng(); m.set(uint32_t(r), ref[r]); }
        std::vector<uint32_t> code;
        for (int k = 0; k < 4; ++k) {
            const uint32_t rd = uint32_t(rng() % 16), a = uint32_t(rng() % 16), b = uint32_t(rng() % 16);
            code.insert(code.end(), {(5u << 16) | 128u, 1u, rd, a, b});
            ref[rd] = ref[a] + ref[b];
        }
        auto prog = MultiIsaLifter::lift_gpu_shader(code, 1, m.rf, m.alloc());
        execute_turing_program(m.mem, prog);
        bool ok = true;
        for (int r = 0; r < 16; ++r) ok = ok && m.get(uint32_t(r)) == ref[r];
        check(ok, "SPIR-V chain of 4 OpIAdd, trial " + std::to_string(t));
    }
    std::printf("GPU shader lifter:       %d tests\n", tests - before);

    // 5. BLIF netlists: full adder, OR of two cubes, inverted literal, constants.
    before = tests;
    {
        const std::string blif =
            ".model fa\n.inputs a b cin\n.outputs s cout k1 k0 nb\n"
            ".names a b t\n10 1\n01 1\n"
            ".names t cin s\n10 1\n01 1\n"
            ".names a b cin cout\n11- 1\n1-1 1\n-11 1\n"
            ".names k1\n1\n"
            ".names k0\n"
            ".names b nb\n0 1\n"
            ".end\n";
        for (int v = 0; v < 8; ++v) {
            ProcessBitMemory mem;
            auto alloc = [&]() { return mem.alloc_stack_bits(1); };
            uint64_t consts[2] = {alloc(), alloc()};
            mem.write_bit(consts[0], 0); mem.write_bit(consts[1], 1);
            std::unordered_map<std::string, uint64_t> wires;
            auto prog = NetlistLoader::load_blif(blif, 1, alloc, wires, consts);
            const int a = v & 1, b = (v >> 1) & 1, c = (v >> 2) & 1;
            mem.write_bit(wires["a"], uint8_t(a)); mem.write_bit(wires["b"], uint8_t(b)); mem.write_bit(wires["cin"], uint8_t(c));
            execute_turing_program(mem, prog);
            check(mem.read_bit(wires["s"]) == ((a + b + c) & 1), "full adder sum");
            check(mem.read_bit(wires["cout"]) == ((a + b + c) >> 1), "full adder carry");
            check(mem.read_bit(wires["k1"]) == 1, "constant 1 gate");
            check(mem.read_bit(wires["k0"]) == 0, "constant 0 gate");
            check(mem.read_bit(wires["nb"]) == (1 - b), "inverter gate");
        }
        bool threw = false;
        try {
            ProcessBitMemory mem;
            std::unordered_map<std::string, uint64_t> wires;
            NetlistLoader::load_blif(".names k\n1\n", 1, [&]() { return mem.alloc_stack_bits(1); }, wires);
        } catch (const std::runtime_error&) { threw = true; }
        check(threw, "constant gate without const_bits is reported");
    }
    std::printf("netlist loader:          %d tests\n", tests - before);

    // 6. Executor rules.
    before = tests;
    {
        ProcessBitMemory mem;
        std::vector<NandInst> two_writers = {{1, 0, 1, 5, 0}, {1, 2, 3, 5, 0}};
        bool threw = false;
        try { execute_turing_program(mem, two_writers); } catch (const ProgramError&) { threw = true; }
        check(threw, "a bit written twice is rejected");

        std::vector<NandInst> loop = {{1, 10, 0, 11, 0}, {1, 11, 0, 10, 0}};
        threw = false;
        try { execute_turing_program(mem, loop); } catch (const ProgramError&) { threw = true; }
        check(threw, "a dependency cycle is reported instead of hanging");

        Machine m(2, 64);
        m.set(0, 123); m.set(1, 456);
        std::vector<NandInst> prog;
        MultiIsaLifter::emit_cla_adder(prog, 1, m.rf.reg_bits[0], m.rf.reg_bits[1], m.rf.zero_bit, m.alloc());
        auto s = execute_turing_program(m.mem, prog, 1);
        check(s.cycles == prog.size() && s.max_parallel_nands == 1, "one gate per cycle when width is 1");
    }
    std::printf("executor rules:          %d tests\n", tests - before);

    // 7. Groups of crossbar units (rtl/group): Beneš routing, compiler, cycle model.
    before = tests;
    {
        std::mt19937 r32(3);
        for (uint32_t n = 2; n <= 32768; n *= 2)
            for (int t = 0; t < (n > 4096 ? 2 : 10); ++t) {
                std::vector<uint32_t> p(n);
                for (uint32_t i = 0; i < n; ++i) p[i] = i;
                std::shuffle(p.begin(), p.end(), r32);
                std::vector<uint8_t> bits;
                group::benes_route(p, bits);
                size_t at = 0;
                check(group::benes_apply(bits, at, n) == p && bits.size() == size_t(n / 2) * (2 * group::Params::log2(n) - 1),
                      "Benes routing of " + std::to_string(n) + " ports");
            }
        // 64-bit adders on a 16-unit group and on a full 256-unit group (18 adders, 79% of the gates)
        for (uint32_t units : {16u, 256u}) {
            const int nadd = units == 16 ? 1 : 18;
            std::vector<NandInst> prog;
            std::vector<std::vector<uint64_t>> sums;
            std::vector<std::pair<uint64_t, uint64_t>> ab;
            uint64_t next = 1u << 20;
            for (int k = 0; k < nadd; ++k) {
                std::vector<uint64_t> A(64), B(64);
                for (int i = 0; i < 64; ++i) { A[size_t(i)] = uint64_t(k * 200 + i); B[size_t(i)] = uint64_t(k * 200 + 64 + i); }
                sums.push_back(MultiIsaLifter::emit_cla_adder(prog, 1, A, B, 100000, [&] { return next++; }));
                ab.push_back({rng(), rng()});
            }
            auto val = [&](uint64_t x) -> uint8_t {
                if (x == 100000) return 0;
                const uint64_t k = x / 200, i = x % 200;
                return uint8_t(i < 64 ? (ab[k].first >> i) & 1 : (ab[k].second >> (i - 64)) & 1);
            };
            const auto m = group::map_program(prog, val, {units, 256, 128, 32, 512});
            const auto res = group::run_model(m);
            for (int k = 0; k < nadd; ++k) {
                uint64_t got = 0;
                for (int i = 0; i < 64; ++i) {
                    const auto [u, g] = m.gate_of.at(sums[size_t(k)][size_t(i)]);
                    got |= uint64_t(res.gval[u][g]) << i;
                }
                check(got == ab[size_t(k)].first + ab[size_t(k)].second, "adder on a group of " + std::to_string(units) + " units");
            }
        }
        // a program that does not fit is refused with a reason, not mis-mapped
        bool refused = false;
        try {
            std::vector<NandInst> big;
            for (uint64_t i = 0; i < 16 * 256 + 1; ++i) big.push_back(NandInst{1, 0, 1, 10 + i, 0});
            group::map_program(big, [](uint64_t) -> uint8_t { return 0; }, {16, 256, 128, 32, 512});
        } catch (const group::MapError&) { refused = true; }
        check(refused, "a program larger than the group is refused");
    }
    std::printf("unit groups:             %d tests\n", tests - before);

    // 8. Groups of hierarchical units (16-entry windows): compiler and cycle model.
    before = tests;
    for (uint32_t units : {32u, 256u}) {
        const int nadd = units == 32 ? 1 : 15;   // 15 adders: 66% of a 256-unit group (some gates spill to other units)
        std::vector<NandInst> prog;
        std::vector<std::vector<uint64_t>> sums;
        std::vector<std::pair<uint64_t, uint64_t>> ab;
        uint64_t next = 1u << 20;
        for (int k = 0; k < nadd; ++k) {
            std::vector<uint64_t> A(64), B(64);
            for (int i = 0; i < 64; ++i) { A[size_t(i)] = uint64_t(k * 200 + i); B[size_t(i)] = uint64_t(k * 200 + 64 + i); }
            sums.push_back(MultiIsaLifter::emit_cla_adder(prog, 1, A, B, 100000, [&] { return next++; }));
            ab.push_back({rng(), rng()});
        }
        auto val = [&](uint64_t x) -> uint8_t {
            if (x == 100000) return 0;
            const uint64_t k = x / 200, i = x % 200;
            return uint8_t(i < 64 ? (ab[k].first >> i) & 1 : (ab[k].second >> (i - 64)) & 1);
        };
        group_hier::Params prm;
        prm.units = units;
        const auto m = group_hier::map_program(prog, val, prm);
        const auto res = group_hier::run_model(m);
        for (int k = 0; k < nadd; ++k) {
            uint64_t got = 0;
            for (int i = 0; i < 64; ++i) {
                const auto [u, g] = m.gate_of.at(sums[size_t(k)][size_t(i)]);
                got |= uint64_t(res.gval[u][g]) << i;
            }
            check(got == ab[size_t(k)].first + ab[size_t(k)].second, "adder on " + std::to_string(units) + " hierarchical units");
        }
    }
    std::printf("hierarchical unit groups: %d tests\n", tests - before);

    std::printf("total: %d tests, %d failures\n", tests, fails);
    return fails ? 1 : 0;
}
