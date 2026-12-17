#pragma once

#include "netlist_loader.hpp"
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

namespace brians_arch {

enum class GuestISA : uint8_t {
    RiscV32   = 1, // Standard RV32I machine code words
    X86_64    = 2, // x86-64 REX.W ALU & conditional branch machine bytes
    GpuShader = 3  // SPIR-V / KMVM 32-bit shader bytecode words
};

struct GuestRegisterFile {
    uint32_t reg_width = 32;
    std::vector<std::vector<uint64_t>> reg_bits; // [reg_idx][bit_idx] -> 1-bit memory address
    uint64_t zero_bit = 0;
    uint64_t one_bit  = 0;
};

class MultiIsaLifter {
public:
    template <typename AllocFn, typename WriteBitFn>
    static GuestRegisterFile init_guest_regs(uint32_t num_regs,
                                             uint32_t bit_width,
                                             AllocFn&& alloc_bit,
                                             WriteBitFn&& write_bit) {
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

    // Lift raw RISC-V RV32I binary words into 320-bit NandInst packets
    template <typename AllocFn>
    static std::vector<NandInst> lift_riscv32(std::span<const uint32_t> words,
                                              uint64_t pid,
                                              GuestRegisterFile& rf,
                                              AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;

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

        auto emit_add = [&](uint32_t rd, uint32_t rs1, uint32_t rs2) {
            if (rd == 0) return; // x0 is hardwired zero
            uint64_t carry = rf.zero_bit;
            for (uint32_t b = 0; b < rf.reg_width; ++b) {
                uint64_t a = (rs1 == 0) ? rf.zero_bit : rf.reg_bits[rs1][b];
                uint64_t c = (rs2 == 0) ? rf.zero_bit : rf.reg_bits[rs2][b];
                uint64_t axb = bit_xor(a, c);
                uint64_t sum = bit_xor(axb, carry);
                // Copy sum into rd[b]
                uint64_t s_inv = inv(sum);
                nand(s_inv, s_inv, rf.reg_bits[rd][b]);
                carry = bit_or(bit_and(a, c), bit_and(axb, carry));
            }
        };

        auto emit_bitwise = [&](uint32_t rd, uint32_t rs1, uint32_t rs2, uint32_t funct3) {
            if (rd == 0) return;
            for (uint32_t b = 0; b < rf.reg_width; ++b) {
                uint64_t a = (rs1 == 0) ? rf.zero_bit : rf.reg_bits[rs1][b];
                uint64_t c = (rs2 == 0) ? rf.zero_bit : rf.reg_bits[rs2][b];
                uint64_t res = (funct3 == 0x7) ? bit_and(a, c)
                             : (funct3 == 0x6) ? bit_or(a, c)
                                               : bit_xor(a, c);
                uint64_t r_inv = inv(res);
                nand(r_inv, r_inv, rf.reg_bits[rd][b]);
            }
        };

        for (uint32_t inst : words) {
            const uint32_t opcode = inst & 0x7FU;
            const uint32_t rd     = (inst >> 7) & 0x1FU;
            const uint32_t funct3 = (inst >> 12) & 0x7U;
            const uint32_t rs1    = (inst >> 15) & 0x1FU;
            const uint32_t rs2    = (inst >> 20) & 0x1FU;

            if (opcode == 0x33U) { // R-type ALU (ADD, XOR, OR, AND)
                if (funct3 == 0x0) emit_add(rd, rs1, rs2);
                else if (funct3 == 0x4 || funct3 == 0x6 || funct3 == 0x7) {
                    emit_bitwise(rd, rs1, rs2, funct3);
                }
            } else if (opcode == 0x63U && funct3 == 0x1U) { // BNE rs1, rs2, target
                uint64_t any_diff = rf.zero_bit;
                for (uint32_t b = 0; b < rf.reg_width; ++b) {
                    uint64_t diff = bit_xor(rf.reg_bits[rs1][b], rf.reg_bits[rs2][b]);
                    any_diff = bit_or(any_diff, diff);
                }
                // Emit conditional branch packet jumping to IP 1 when any_diff == 1
                uint64_t br_wb = alloc_bit();
                uint64_t not_diff = inv(any_diff);
                prog.push_back(NandInst{pid, not_diff, not_diff, br_wb, /*cond_branch_ip=*/1});
            }
        }
        return prog;
    }

    // Lift x86-64 REX.W machine bytes (0x48 0x01 = ADD r/m64, r64; 0x48 0x31 = XOR r/m64, r64)
    template <typename AllocFn>
    static std::vector<NandInst> lift_x86_64(std::span<const uint8_t> bytes,
                                             uint64_t pid,
                                             GuestRegisterFile& rf,
                                             AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;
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

        size_t i = 0;
        while (i + 2 < bytes.size()) {
            if (bytes[i] == 0x48U) { // REX.W 64-bit prefix
                const uint8_t op = bytes[i + 1];
                const uint8_t modrm = bytes[i + 2];
                const uint32_t src = (modrm >> 3) & 0x7U;
                const uint32_t dst = modrm & 0x7U;

                if (op == 0x01U) { // ADD dst, src
                    uint64_t carry = rf.zero_bit;
                    for (uint32_t b = 0; b < rf.reg_width; ++b) {
                        uint64_t a = rf.reg_bits[dst][b];
                        uint64_t c = rf.reg_bits[src][b];
                        uint64_t axb = bit_xor(a, c);
                        uint64_t sum = bit_xor(axb, carry);
                        uint64_t sinv = inv(sum);
                        nand(sinv, sinv, rf.reg_bits[dst][b]);
                        carry = bit_or(bit_and(a, c), bit_and(axb, carry));
                    }
                } else if (op == 0x31U) { // XOR dst, src
                    for (uint32_t b = 0; b < rf.reg_width; ++b) {
                        uint64_t x = bit_xor(rf.reg_bits[dst][b], rf.reg_bits[src][b]);
                        uint64_t xinv = inv(x);
                        nand(xinv, xinv, rf.reg_bits[dst][b]);
                    }
                }
                i += 3;
            } else {
                ++i;
            }
        }
        return prog;
    }

    // Lift GPU Shader (SPIR-V / KMVM) 32-bit vector ALU words (OpIAdd = 128, OpBitwiseXor = 198)
    template <typename AllocFn>
    static std::vector<NandInst> lift_gpu_shader(std::span<const uint32_t> spirv_words,
                                                 uint64_t pid,
                                                 GuestRegisterFile& rf,
                                                 AllocFn&& alloc_bit) {
        std::vector<NandInst> prog;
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

        size_t i = 0;
        while (i < spirv_words.size()) {
            const uint32_t word0 = spirv_words[i];
            const uint32_t wc = word0 >> 16;
            const uint32_t op = word0 & 0xFFFFU;
            if (wc == 0 || i + wc > spirv_words.size()) break;

            if (op == 128U && wc >= 5) { // SPIR-V OpIAdd: [word0, type_id, res_id, op1, op2]
                const uint32_t rd  = spirv_words[i + 2] % rf.reg_bits.size();
                const uint32_t rs1 = spirv_words[i + 3] % rf.reg_bits.size();
                const uint32_t rs2 = spirv_words[i + 4] % rf.reg_bits.size();
                uint64_t carry = rf.zero_bit;
                for (uint32_t b = 0; b < rf.reg_width; ++b) {
                    uint64_t a = rf.reg_bits[rs1][b];
                    uint64_t c = rf.reg_bits[rs2][b];
                    uint64_t axb = bit_xor(a, c);
                    uint64_t sum = bit_xor(axb, carry);
                    uint64_t sinv = inv(sum);
                    nand(sinv, sinv, rf.reg_bits[rd][b]);
                    carry = bit_or(bit_and(a, c), bit_and(axb, carry));
                }
            }
            i += wc;
        }
        return prog;
    }
};

} // namespace brians_arch

