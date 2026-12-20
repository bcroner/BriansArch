// Capacity benchmark for the hierarchical-unit compiler (sim/group_mapper_hier.hpp):
// how many 64-bit adders fit a 256-unit group, how large a random circuit fits
// 32 units, cycles, and the most distinct values any unit's switch carries.
//   hier_bench [E [P]]   (E exports per cluster; P network ports per unit).
//   Prints a size estimate (6 transistors per 2-to-1 multiplexer, 24 per
//   flip-flop) and adders per billion transistors.
#include "group_mapper_hier.hpp"
#include "isa_lifter.hpp"
#include "nand_executor.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>

using namespace brians_arch;

static uint32_t gE = 12, gP = 128, g_dup = 0;
static group_hier::Params prm_for(uint32_t units, uint32_t = 0) {
    group_hier::Params p;
    p.units = units;
    p.E = gE;
    p.P = gP;
    return p;
}
static uint32_t lg(uint32_t x) { uint32_t r = 0; while ((1u << r) < x) ++r; return r; }
// transistors of one 256-unit group, roughly
static double group_transistors(const group_hier::Params& p) {
    const double G = p.C * p.K, NE = p.C * p.E, NI = p.C * p.I, XI = NE + p.D + p.S + p.P + 2, XO = NI + p.P;
    const double N = 256.0 * p.P, st = 2 * lg(uint32_t(N)) - 1;
    double mux = G * 2 * (p.W - 1) + p.C * 16 * (p.K + p.I - 1) + NE * (p.K - 1) + p.S * (p.SH - 1) + 2 * p.P * st;
    double ff = G * 9 + p.C * 16 * 5 + NE * lg(p.K) + p.S * 10 + 2 * p.D + 2 * G + 2 * NI + 2 * p.P + p.P / 2.0 * st;
    mux += XO * (XI - 1);                     // the unit switch
    ff += XO * (lg(uint32_t(XI)) + 1);
    return 256.0 * (6 * mux + 24 * ff);
}

static bool adders_fit(int nadd, uint32_t lanes, uint32_t* cycles, uint32_t* spilled, bool* correct) {
    std::mt19937_64 rng(7);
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
    try {
        const auto m = group_hier::map_program(prog, val, prm_for(256, lanes));
        const auto r = group_hier::run_model(m);
        bool ok = true;
        for (int k = 0; k < nadd; ++k) {
            uint64_t got = 0;
            for (int i = 0; i < 64; ++i) {
                const auto [u, g] = m.gate_of.at(sums[size_t(k)][size_t(i)]);
                got |= uint64_t(r.gval[u][g]) << i;
            }
            ok &= got == ab[size_t(k)].first + ab[size_t(k)].second;
        }
        *cycles = r.cycles; *spilled = m.spilled; *correct = ok;
        return true;
    } catch (const group::MapError&) { return false; }
}

static int random_fits(uint32_t n, uint32_t gp, uint32_t lanes, uint32_t seeds) {
    int ok = 0;
    for (uint32_t t = 0; t < seeds; ++t) {
        std::mt19937_64 rng(100 + t);
        std::vector<NandInst> prog;
        const uint64_t inputs = 200;
        for (uint32_t i = 0; i < n; ++i) {
            auto pick = [&]() -> uint64_t {
                const uint32_t r = uint32_t(rng() % 100);
                if (i == 0 || r < 15) return rng() % inputs;
                if (r < 100 - gp) return 1000 + i - 1 - rng() % std::min<uint32_t>(i, 12);
                return 1000 + rng() % i;
            };
            const uint64_t l = pick(), r = rng() % 10 == 0 ? l : pick();
            prog.push_back(NandInst{1, l, r, 1000 + i, 0});
        }
        std::vector<uint8_t> in(inputs);
        for (auto& v : in) v = uint8_t(rng() & 1);
        auto val = [&](uint64_t x) -> uint8_t { return x < inputs ? in[x] : 0; };
        try {
            const auto m = group_hier::map_program(prog, val, prm_for(32, lanes));
            const auto r = group_hier::run_model(m);
            ProcessBitMemory ref;
            for (uint64_t x = 0; x < inputs; ++x) ref.write_bit(x, in[x]);
            execute_turing_program(ref, prog);
            bool good = true;
            for (auto& ins : prog) {
                const auto [u, g] = m.gate_of.at(ins.wb_addr);
                good &= r.gval[u][g] == ref.read_bit(ins.wb_addr);
            }
            ok += good;
            if (!good) std::printf("  WRONG RESULT random %u/%u seed %u\n", n, gp, t);
            g_dup += m.duplicated;
        } catch (const group::MapError&) {}
    }
    return ok;
}

int main(int argc, char** argv) {
    const uint32_t lanes = 0;
    if (argc > 1) gE = uint32_t(std::atoi(argv[1]));
    if (argc > 2) gP = uint32_t(std::atoi(argv[2]));
    const auto t0 = std::chrono::steady_clock::now();
    const double tr = group_transistors(prm_for(256, lanes));
    std::printf("E %u, P %u: %.3f billion transistors per 256-unit group\n", gE, gP, tr / 1e9);
    int best = 0;
    for (int nadd = 6; nadd <= 24; nadd += 1) {
        uint32_t cyc = 0, ml = 0; bool ok = false;
        if (!adders_fit(nadd, lanes, &cyc, &ml, &ok)) { std::printf("adders %2d: does not map\n", nadd); if (nadd > best + 1) break; continue; }
        best = nadd;
        std::printf("adders %2d: %s, %u cycles, %u gates spilled\n", nadd, ok ? "correct" : "WRONG", cyc, ml);
    }
    std::printf("=> %d adders, %.1f adders per billion transistors\n", best, best / (tr / 1e9));
    for (uint32_t gp : {2u, 20u})
        for (uint32_t n : {2000u, 2500u, 3000u, 3500u, 4000u, 4500u, 5000u, 5500u, 6000u}) {
            const int ok = random_fits(n, gp, lanes, 3);
            std::printf("random %u gates (%u%% global) on 32 units: %d of 3 map (%u gates duplicated)\n", n, gp, ok, g_dup);
            g_dup = 0;
            if (!ok) break;
        }
    std::printf("%.0f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}
