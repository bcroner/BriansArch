#include "netlist_loader.hpp"
#include "isa_lifter.hpp"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iostream>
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
    uint64_t max_parallel_nands = 0;
};

SimStats execute_turing_program(ProcessBitMemory& mem, const std::vector<NandInst>& prog) {
    SimStats stats{};
    const size_t n = prog.size();
    std::vector<uint8_t> done(n, 0);
    for (const auto& inst : prog) mem.mark_dirty(inst.wb_addr);

    size_t completed = 0;
    while (completed < n) {
        std::vector<size_t> ready;
        for (size_t i = 0; i < n; ++i) {
            if (done[i]) continue;
            if (mem.is_clean(inst_l: prog[i].l_addr) && mem.is_clean(prog[i].r_addr)) {
                ready.push_back(i);
                if (ready.size() == 65536) break;
            }
        }
        assert(!ready.empty());
        stats.cycles++;
        stats.total_nands_executed += ready.size();
        stats.max_parallel_nands = std::max<uint64_t>(stats.max_parallel_nands, ready.size());

        for (size_t idx : ready) {
            const auto& inst = prog[idx];
            const uint8_t out = (~(mem.read_bit(inst.l_addr) & mem.read_bit(inst.r_addr))) & 1U;
            mem.mark_read_ack(inst.l_addr);
            mem.mark_read_ack(inst.r_addr);
            mem.write_bit(inst.wb_addr, out);
            done[idx] = 1;
            ++completed;
        }
    }
    return stats;
}

uint64_t read_guest_reg(const ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r) {
    uint64_t val = 0;
    for (uint32_t b = 0; b < rf.reg_width; ++b)
        val |= (static_cast<uint64_t>(mem.read_bit(rf.reg_bits[r][b])) << b);
    return val;
}

void write_guest_reg(ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r, uint64_t val) {
    for (uint32_t b = 0; b < rf.reg_width; ++b)
        mem.write_bit(rf.reg_bits[r][b], (val >> b) & 1ULL);
}

} // namespace brians_arch

int main() {
    using namespace brians_arch;

    // 64-bit Kogge-Stone CLA Addition on x86-64 (ADD RAX, RCX)
    ProcessBitMemory mem_x86;
    auto rf_x86 = MultiIsaLifter::init_guest_regs(
        8, 64, [&]() { return mem_x86.alloc_stack_bits(1); },
        [&](uint64_t a, uint8_t v) { mem_x86.write_bit(a, v); });

    const uint64_t big_a = 0x00000000FFFFFFFFULL; // Full 32-bit carry propagation test!
    const uint64_t big_b = 0x0000000000000001ULL;
    write_guest_reg(mem_x86, rf_x86, 0, big_a);
    write_guest_reg(mem_x86, rf_x86, 1, big_b);

    std::vector<uint8_t> x86_bin = {0x48, 0x01, 0xC8}; // 64-bit ADD RAX, RCX
    auto x86_prog = MultiIsaLifter::lift_x86_64(
        x86_bin, /*pid=*/20, rf_x86, [&]() { return mem_x86.alloc_stack_bits(1); });
    auto stats = execute_turing_program(mem_x86, x86_prog);
    const uint64_t res = read_guest_reg(mem_x86, rf_x86, 0);
    assert(res == 0x0000000100000000ULL);

    std::cout << "BriansArch 64-Bit O(log N) Kogge-Stone Parallel Adder Verification\n"
              << "  64-Bit Carry-Chain Test:  0x" << std::hex << big_a << " + 0x" << big_b
              << " = 0x" << res << std::dec << " [PASS]\n"
              << "  Wavefront Cycles:         " << stats.cycles << " cycles (vs 128+ for ripple-carry)\n"
              << "  Peak Parallel NAND Width: " << stats.max_parallel_nands << " gates/cycle\n";
    return 0;
}
