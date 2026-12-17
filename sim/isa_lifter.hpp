#pragma once

#include "netlist_loader.hpp"
#include <cstdint>
#include <span>
#include <vector>

namespace brians_arch {

enum class GuestISA : uint8_t { RiscV32 = 1, X86_64 = 2, GpuShader = 3 };

struct GuestRegisterFile {
    uint32_t reg_width = 64;
    std::vector<std::vector<uint64_t>> reg_bits;
    uint64_t zero_bit = 0;
    uint64_t one_bit  = 0;
};

class MultiIsaLifter {
public:
    template <typename AllocFn, typename WriteBitFn>
    static GuestRegisterFile init_guest_regs(uint32_t num_regs, uint32_t bit_width,
                                             AllocFn&& alloc_bit, WriteBitFn&& write_bit) {
        GuestRegisterFile rf;
        rf.reg_width = bit_width;
        rf.zero_bit = alloc_bit();
        rf.one_bit  = alloc_bit();
        write_bit(rf.zero_bit, 0);
        write_bit(rf.one_bit, 1);

        rf.reg_bits.resize(num_regs, std::vector<uint64_t>(bit_width));
        for (uint32_t r = 0; r < num_regs; ++r) {
            for (uint32_t b = 0; b < bit_width; ++b) {
                rf.reg_bits[r][b] = alloc_bit();
                write_bit(rf.reg_bits[r][b], 0);
            }
        }
        return rf;
    }

    // O(log N) Kogge-Stone Parallel Prefix Carry-Lookahead Adder compiled into pure NANDs
    template <typename AllocFn>
    static void emit_cla_adder(std::vector<NandInst>& prog, uint64_t pid,
                               const std::vector<uint64_t>& a_bits,
                               const std::vector<uint64_t>& b_bits,
                               const std::vector<uint64_t>& dst_bits,
                               uint64_t zero_bit, AllocFn&& alloc_bit) {
        const uint32_t W = static_cast<uint32_t>(a_bits.size());
        auto nand = [&](uint64_t l, uint64_t r, uint64_t wb = UINT64_MAX) {
            if (wb == UINT64_MAX) wb = alloc_bit();
            prog.push_back(NandInst{pid, l, r, wb, 0});
            return wb;
        };
        auto inv = [&](uint64_t a) { return nand(a, a); };
        auto bit_and = [&](uint64_t a, uint64_t b) { return inv(nand(a, b)); };
        auto bit_or  = [&](uint64_t a, uint64_t b) { return nand(inv(a), inv(b)); };
        auto bit_xor = [&](uint64_t a, uint64_t b) {
            uint64_t n1 = nand(a, b);
            return nand(nand(a, n1), nand(b, n1));
        };

        std::vector<uint64_t> p_init(W), g(W), p(W);
        for (uint32_t i = 0; i < W; ++i) {
            p_init[i] = bit_xor(a_bits[i], b_bits[i]);
            p[i] = p_init[i];
            g[i] = bit_and(a_bits[i], b_bits[i]);
        }

        // Parallel prefix tree: strides d = 1, 2, 4, 8, 16, 32 (6 stages for 64-bit!)
        for (uint32_t d = 1; d < W; d <<= 1) {
            std::vector<uint64_t> g_next = g;
            std::vector<uint64_t> p_next = p;
            for (uint32_t i = d; i < W; ++i) {
                g_next[i] = bit_or(g[i], bit_and(p[i], g[i - d]));
                if (i + d < W) {
                    p_next[i] = bit_and(p[i], p[i - d]);
                }
            }
            g = std::move(g_next);
            p = std::move(p_next);
        }

        // Final parallel sum generation: S[i] = P_init[i] ^ Carry[i]
        for (uint32_t i = 0; i < W; ++i) {
            uint64_t carry_in = (i == 0) ? zero_bit : g[i - 1];
            uint64_t sum = bit_xor(p_init[i], carry_in);
            uint64_t s_inv = inv(sum);
            nand(s_inv, s_inv, dst_bits[i]);
        }
    }

    template <typename AllocFn>
    static std::vector<NandInst> lift_riscv32(std::span<const uint32_t> words, uint64_t pid,
                                              GuestRegisterFile& rf, AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;
        for (uint32_t inst : words) {
            const uint32_t opcode = inst & 0x7FU;
            const uint32_t rd     = (inst >> 7) & 0x1FU;
            const uint32_t funct3 = (inst >> 12) & 0x7U;
            const uint32_t rs1    = (inst >> 15) & 0x1FU;
            const uint32_t rs2    = (inst >> 20) & 0x1FU;
            if (opcode == 0x33U && funct3 == 0x0 && rd != 0) {
                emit_cla_adder(prog, pid, rf.reg_bits[rs1], rf.reg_bits[rs2],
                               rf.reg_bits[rd], rf.zero_bit, alloc_bit);
            }
        }
        return prog;
    }

    template <typename AllocFn>
    static std::vector<NandInst> lift_x86_64(std::span<const uint8_t> bytes, uint64_t pid,
                                             GuestRegisterFile& rf, AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;
        size_t i = 0;
        while (i + 2 < bytes.size()) {
            if (bytes[i] == 0x48U && bytes[i + 1] == 0x01U) {
                const uint32_t src = (bytes[i + 2] >> 3) & 0x7U;
                const uint32_t dst = bytes[i + 2] & 0x7U;
                emit_cla_adder(prog, pid, rf.reg_bits[dst], rf.reg_bits[src],
                               rf.reg_bits[dst], rf.zero_bit, alloc_bit);
                i += 3;
            } else {
                ++i;
            }
        }
        return prog;
    }

    template <typename AllocFn>
    static std::vector<NandInst> lift_gpu_shader(std::span<const uint32_t> spirv, uint64_t pid,
                                                 GuestRegisterFile& rf, AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;
        size_t i = 0;
        while (i < spirv.size()) {
            const uint32_t wc = spirv[i] >> 16;
            const uint32_t op = spirv[i] & 0xFFFFU;
            if (wc == 0 || i + wc > spirv.size()) break;
            if (op == 128U && wc >= 5) {
                const uint32_t rd  = spirv[i + 2] % rf.reg_bits.size();
                const uint32_t rs1 = spirv[i + 3] % rf.reg_bits.size();
                const uint32_t rs2 = spirv[i + 4] % rf.reg_bits.size();
                emit_cla_adder(prog, pid, rf.reg_bits[rs1], rf.reg_bits[rs2],
                               rf.reg_bits[rd], rf.zero_bit, alloc_bit);
            }
            i += wc;
        }
        return prog;
    }
};

} // namespace brians_arch
