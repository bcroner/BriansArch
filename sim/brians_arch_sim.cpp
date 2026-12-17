#include "netlist_loader.hpp"
#include "isa_lifter.hpp"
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
    std::unordered_map<uint64_t, MemoryBlock16> blocks_;
};

struct SimStats {
    uint64_t cycles = 0;
    uint64_t total_nands_executed = 0;
    uint64_t branches_taken = 0;
};

SimStats execute_turing_program(ProcessBitMemory& mem,
                                const std::vector<NandInst>& prog,
                                uint64_t max_steps = 200000) {
    SimStats stats{};
    uint64_t ip = 0;
    const uint64_t prog_len = static_cast<uint64_t>(prog.size());

    while (ip < prog_len && stats.total_nands_executed < max_steps) {
        size_t wave_end = static_cast<size_t>(ip);
        while (wave_end < prog.size() &&
               prog[wave_end].cond_branch_ip == 0 &&
               (wave_end - static_cast<size_t>(ip)) < 65536) {
            ++wave_end;
        }
        if (wave_end < prog.size() && prog[wave_end].cond_branch_ip != 0 &&
            wave_end == static_cast<size_t>(ip)) {
            ++wave_end;
        }

        const size_t wave_len = wave_end - static_cast<size_t>(ip);
        std::vector<uint8_t> done(wave_len, 0);
        for (size_t k = 0; k < wave_len; ++k) mem.mark_dirty(prog[ip + k].wb_addr);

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
                    ip = inst.cond_branch_ip - 1;
                    stats.branches_taken++;
                    jumped = true;
                }
            }
        }
        if (!jumped) ip = wave_end;
    }
    return stats;
}

uint64_t read_guest_reg(const ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r) {
    uint64_t val = 0;
    for (uint32_t b = 0; b < rf.reg_width; ++b) {
        val |= (static_cast<uint64_t>(mem.read_bit(rf.reg_bits[r][b])) << b);
    }
    return val;
}

void write_guest_reg(ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r, uint64_t val) {
    for (uint32_t b = 0; b < rf.reg_width; ++b) {
        mem.write_bit(rf.reg_bits[r][b], (val >> b) & 1ULL);
    }
}

} // namespace brians_arch

int main() {
    using namespace brians_arch;

    // 1. Lift & execute real RISC-V machine code: ADD x3, x1, x2 (0x002081B3)
    ProcessBitMemory mem_rv;
    auto rf_rv = MultiIsaLifter::init_guest_regs(
        8, 16, [&]() { return mem_rv.alloc_stack_bits(1); },
        [&](uint64_t a, uint8_t v) { mem_rv.write_bit(a, v); });
    write_guest_reg(mem_rv, rf_rv, 1, 1200);
    write_guest_reg(mem_rv, rf_rv, 2, 345);
    std::vector<uint32_t> rv_bin = {0x002081B3U}; // ADD x3, x1, x2
    auto rv_prog = MultiIsaLifter::lift_riscv32(
        rv_bin, /*pid=*/10, rf_rv, [&]() { return mem_rv.alloc_stack_bits(1); });
    auto rv_stats = execute_turing_program(mem_rv, rv_prog);
    const uint64_t rv_res = read_guest_reg(mem_rv, rf_rv, 3);
    assert(rv_res == 1545);

    // 2. Lift & execute real x86-64 machine bytes: ADD RAX, RCX (0x48 0x01 0xC8)
    ProcessBitMemory mem_x86;
    auto rf_x86 = MultiIsaLifter::init_guest_regs(
        8, 16, [&]() { return mem_x86.alloc_stack_bits(1); },
        [&](uint64_t a, uint8_t v) { mem_x86.write_bit(a, v); });
    write_guest_reg(mem_x86, rf_x86, 0, 5000); // RAX = 5000
    write_guest_reg(mem_x86, rf_x86, 1, 2750); // RCX = 2750
    std::vector<uint8_t> x86_bin = {0x48, 0x01, 0xC8}; // ADD RAX, RCX
    auto x86_prog = MultiIsaLifter::lift_x86_64(
        x86_bin, /*pid=*/20, rf_x86, [&]() { return mem_x86.alloc_stack_bits(1); });
    auto x86_stats = execute_turing_program(mem_x86, x86_prog);
    const uint64_t x86_res = read_guest_reg(mem_x86, rf_x86, 0);
    assert(x86_res == 7750);

    // 3. Lift & execute GPU Shader (SPIR-V OpIAdd: r3 = r1 + r2)
    ProcessBitMemory mem_gpu;
    auto rf_gpu = MultiIsaLifter::init_guest_regs(
        8, 16, [&]() { return mem_gpu.alloc_stack_bits(1); },
        [&](uint64_t a, uint8_t v) { mem_gpu.write_bit(a, v); });
    write_guest_reg(mem_gpu, rf_gpu, 1, 1920);
    write_guest_reg(mem_gpu, rf_gpu, 2, 1080);
    std::vector<uint32_t> spirv_bin = {(5U << 16) | 128U, 1, 3, 1, 2}; // OpIAdd %3 = %1 + %2
    auto gpu_prog = MultiIsaLifter::lift_gpu_shader(
        spirv_bin, /*pid=*/30, rf_gpu, [&]() { return mem_gpu.alloc_stack_bits(1); });
    auto gpu_stats = execute_turing_program(mem_gpu, gpu_prog);
    const uint64_t gpu_res = read_guest_reg(mem_gpu, rf_gpu, 3);
    assert(gpu_res == 3000);

    std::cout << "BriansArch Multi-ISA Binary-to-NAND Lifter Verification\n"
              << "  [1] RISC-V ADD x3,x1,x2 (1200+345):   " << rv_res
              << " (" << rv_stats.total_nands_executed << " NANDs) [PASS]\n"
              << "  [2] x86-64 ADD RAX,RCX (5000+2750):   " << x86_res
              << " (" << x86_stats.total_nands_executed << " NANDs) [PASS]\n"
              << "  [3] GPU SPIR-V OpIAdd (1920+1080):    " << gpu_res
              << " (" << gpu_stats.total_nands_executed << " NANDs) [PASS]\n";
    return 0;
}

