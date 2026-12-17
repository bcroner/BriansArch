#include "netlist_loader.hpp"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace brians_arch {

struct MemoryBlock16 {
    uint16_t data = 0;
    uint16_t clean = 0xFFFF;
    uint16_t read_ack = 0xFFFF;
};

class ProcessBitMemory {
public:
    uint64_t alloc_stack_bits(uint64_t count) {
        uint64_t base = stack_ptr_;
        stack_ptr_ += count;
        return base;
    }

    uint64_t alloc_heap_bits(uint64_t count) {
        heap_ptr_ -= count;
        return heap_ptr_ + 1;
    }

    void write_bit(uint64_t addr, uint8_t val) {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        auto& blk = blocks_[blk_id];
        if (val & 1U) blk.data |= (1U << bit_off);
        else          blk.data &= ~(1U << bit_off);
        blk.clean |= (1U << bit_off);
    }

    uint8_t read_bit(uint64_t addr) const {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        auto it = blocks_.find(blk_id);
        return (it == blocks_.end()) ? 0 : ((it->second.data >> bit_off) & 1U);
    }

    void mark_dirty(uint64_t addr) {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        blocks_[blk_id].clean &= ~(1U << bit_off);
        blocks_[blk_id].read_ack &= ~(1U << bit_off);
    }

    bool is_clean(uint64_t addr) const {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        auto it = blocks_.find(blk_id);
        return (it == blocks_.end()) ? true : (((it->second.clean >> bit_off) & 1U) != 0);
    }

    void mark_read_ack(uint64_t addr) {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        blocks_[blk_id].read_ack |= (1U << bit_off);
    }

private:
    uint64_t stack_ptr_ = 0;
    uint64_t heap_ptr_  = ~0ULL;
    std::unordered_map<uint64_t, MemoryBlock16> blocks_;
};

struct SimStats {
    uint64_t cycles = 0;
    uint64_t total_nands_executed = 0;
    uint64_t branches_taken = 0;
};

// Turing-complete execution engine supporting conditional branch IP jumps
SimStats execute_turing_program(ProcessBitMemory& mem,
                                const std::vector<NandInst>& prog,
                                uint64_t max_steps = 100000) {
    SimStats stats{};
    uint64_t ip = 0;
    const uint64_t prog_len = static_cast<uint64_t>(prog.size());

    while (ip < prog_len && stats.total_nands_executed < max_steps) {
        // Group consecutive non-branching instructions into a parallel wavefront
        size_t wave_end = static_cast<size_t>(ip);
        while (wave_end < prog.size() &&
               prog[wave_end].cond_branch_ip == 0 &&
               (wave_end - static_cast<size_t>(ip)) < 65536) {
            ++wave_end;
        }
        // Include a single conditional branch instruction at the tail of the wavefront if present
        if (wave_end < prog.size() && prog[wave_end].cond_branch_ip != 0 &&
            wave_end == static_cast<size_t>(ip)) {
            ++wave_end;
        }

        const size_t wave_len = wave_end - static_cast<size_t>(ip);
        std::vector<uint8_t> done(wave_len, 0);
        for (size_t k = 0; k < wave_len; ++k) {
            mem.mark_dirty(prog[ip + k].wb_addr);
        }

        size_t completed = 0;
        bool jumped = false;
        while (completed < wave_len) {
            std::vector<size_t> ready;
            for (size_t k = 0; k < wave_len; ++k) {
                if (done[k]) continue;
                const auto& inst = prog[ip + k];
                if (mem.is_clean(inst.l_addr) && mem.is_clean(inst.r_addr)) {
                    ready.push_back(k);
                }
            }
            assert(!ready.empty() && "NAND dependency deadlock!");
            stats.cycles++;
            stats.total_nands_executed += ready.size();

            for (size_t k : ready) {
                const auto& inst = prog[ip + k];
                const uint8_t l = mem.read_bit(inst.l_addr);
                const uint8_t r = mem.read_bit(inst.r_addr);
                const uint8_t out = (~(l & r)) & 1U;
                mem.mark_read_ack(inst.l_addr);
                mem.mark_read_ack(inst.r_addr);
                mem.write_bit(inst.wb_addr, out);
                done[k] = 1;
                ++completed;

                if (inst.cond_branch_ip != 0 && out == 1U) {
                    ip = inst.cond_branch_ip - 1; // Jump to target IP (1-based target -> 0-based index)
                    stats.branches_taken++;
                    jumped = true;
                }
            }
        }

        if (!jumped) {
            ip = wave_end;
        }
    }
    return stats;
}

} // namespace brians_arch

int main() {
    using namespace brians_arch;

    // 1. Test Gate-Level Silicon Netlist (.blif) Emulation (XOR + AND Half-Adder)
    ProcessBitMemory mem1;
    std::unordered_map<std::string, uint64_t> wires;
    const std::string half_adder_blif =
        ".model half_adder\n"
        ".inputs a b\n"
        ".outputs sum carry\n"
        ".names a b sum\n"
        "10 1\n"
        "01 1\n"
        ".names a b carry\n"
        "11 1\n"
        ".end\n";

    auto blif_prog = NetlistLoader::load_blif(
        half_adder_blif, /*pid=*/100, [&]() { return mem1.alloc_stack_bits(1); }, wires);

    mem1.write_bit(wires["a"], 1);
    mem1.write_bit(wires["b"], 1);
    SimStats blif_stats = execute_turing_program(mem1, blif_prog);
    const uint8_t sum_bit = mem1.read_bit(wires["sum"]);
    const uint8_t carry_bit = mem1.read_bit(wires["carry"]);
    assert(sum_bit == 0 && carry_bit == 1);

    // 2. Test Turing-Complete Conditional Branch IP Loop (4-iteration shift-register counter)
    ProcessBitMemory mem2;
    uint64_t bit0 = mem2.alloc_stack_bits(1);
    uint64_t bit1 = mem2.alloc_stack_bits(1);
    uint64_t bit2 = mem2.alloc_stack_bits(1);
    uint64_t one  = mem2.alloc_stack_bits(1);
    uint64_t tmp0 = mem2.alloc_stack_bits(1);
    uint64_t tmp1 = mem2.alloc_stack_bits(1);
    uint64_t loop_cond = mem2.alloc_stack_bits(1);

    // Initialize 3-bit shift counter = 111; shifts 0 in from left until bit0 becomes 0
    mem2.write_bit(bit0, 1);
    mem2.write_bit(bit1, 1);
    mem2.write_bit(bit2, 1);
    mem2.write_bit(one,  1);

    // Program (1-based jump target 1 = index 0):
    // IP 0: tmp0 = NOT(bit1)
    // IP 1: bit0 = NOT(tmp0)  [bit0 <- bit1]
    // IP 2: tmp1 = NOT(bit2)
    // IP 3: bit1 = NOT(tmp1)  [bit1 <- bit2]
    // IP 4: bit2 = NAND(one, one) [bit2 <- 0]
    // IP 5: tmp0 = NOT(bit0)
    // IP 6: loop_cond = NOT(tmp0); if (loop_cond == 1) jump to IP 1 (index 0)
    std::vector<NandInst> loop_prog = {
        {200, bit1, bit1, tmp0, 0},
        {200, tmp0, tmp0, bit0, 0},
        {200, bit2, bit2, tmp1, 0},
        {200, tmp1, tmp1, bit1, 0},
        {200, one,  one,  bit2, 0},
        {200, bit0, bit0, tmp0, 0},
        {200, tmp0, tmp0, loop_cond, /*cond_branch_ip=*/1}
    };

    SimStats loop_stats = execute_turing_program(mem2, loop_prog);
    assert(mem2.read_bit(bit0) == 0 && loop_stats.branches_taken == 2);

    std::cout << "BriansArch Silicon Netlist & Turing Branch Verification\n"
              << "  [1] .blif Half-Adder (1+1): sum=" << int(sum_bit) << " carry=" << int(carry_bit)
              << " (" << blif_stats.total_nands_executed << " NANDs) [PASS]\n"
              << "  [2] cond_branch_ip Loop:    branches_taken=" << loop_stats.branches_taken
              << " total_NANDs=" << loop_stats.total_nands_executed << " [PASS]\n"
              << "  [3] Target Hardware Scaling:\n"
              << "      - Single-Board Computer (16 Tiles):   1,048,576 NAND gates\n"
              << "      - PCIe Plugin Card (256 Tiles):      16,777,216 NAND gates\n"
              << "      - Multi-Socket Mobo (2048 Tiles):   134,217,728 NAND gates\n";
    return 0;
}
