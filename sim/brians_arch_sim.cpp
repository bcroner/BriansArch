#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <unordered_map>
#include <vector>

namespace brians_arch {

// 320-bit uniform NAND instruction packet
struct NandInst {
    uint64_t pid = 1;
    uint64_t l_addr = 0;
    uint64_t r_addr = 0;
    uint64_t wb_addr = 0;
    uint64_t cond_branch_ip = 0;
};

// 16-bit memory block with Clean/Dirty & Read-Ack dependency scoreboard
struct MemoryBlock16 {
    uint16_t data = 0;
    uint16_t clean = 0xFFFF;    // 1 = CLEAN (ready to read), 0 = DIRTY (pending write)
    uint16_t read_ack = 0xFFFF; // 1 = Read consumed
};

// Per-process 1-bit addressable memory space (Stack grows UP from 0, Heap grows DOWN from ~0ULL)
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
        if (it == blocks_.end()) return 0;
        return (it->second.data >> bit_off) & 1U;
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
        if (it == blocks_.end()) return true;
        return ((it->second.clean >> bit_off) & 1U) != 0;
    }

    void mark_read_ack(uint64_t addr) {
        const uint64_t blk_id = addr >> 4;
        const uint8_t bit_off = static_cast<uint8_t>(addr & 15ULL);
        blocks_[blk_id].read_ack |= (1U << bit_off);
    }

private:
    uint64_t stack_ptr_ = 0;         // Stack at lowest addresses growing upward
    uint64_t heap_ptr_  = ~0ULL;     // Heap at highest addresses growing downward
    std::unordered_map<uint64_t, MemoryBlock16> blocks_;
};

// Auto-parallelizing NAND Graph Compiler (compiles arithmetic/logic into pure 320-bit NAND packets)
class NandNetlistCompiler {
public:
    explicit NandNetlistCompiler(ProcessBitMemory& mem, uint64_t pid = 1)
        : mem_(mem), pid_(pid) {}

    uint64_t emit_nand(uint64_t l, uint64_t r, uint64_t wb = UINT64_MAX) {
        if (wb == UINT64_MAX) wb = mem_.alloc_stack_bits(1);
        program_.push_back(NandInst{pid_, l, r, wb, 0});
        return wb;
    }

    // Universal logic gates built strictly from NAND primitives
    uint64_t emit_not(uint64_t a) { return emit_nand(a, a); }
    uint64_t emit_and(uint64_t a, uint64_t b) { return emit_not(emit_nand(a, b)); }
    uint64_t emit_or(uint64_t a, uint64_t b) { return emit_nand(emit_not(a), emit_not(b)); }
    uint64_t emit_xor(uint64_t a, uint64_t b) {
        uint64_t n1 = emit_nand(a, b);
        uint64_t n2 = emit_nand(a, n1);
        uint64_t n3 = emit_nand(b, n1);
        return emit_nand(n2, n3);
    }

    // Full 1-bit Adder compiled into 9 parallelizable NAND gates
    std::pair<uint64_t, uint64_t> emit_full_adder(uint64_t a, uint64_t b, uint64_t cin) {
        uint64_t axb = emit_xor(a, b);
        uint64_t sum = emit_xor(axb, cin);
        uint64_t c1  = emit_and(a, b);
        uint64_t c2  = emit_and(axb, cin);
        uint64_t cout = emit_or(c1, c2);
        return {sum, cout};
    }

    // N-bit Ripple/Parallelizable Adder
    std::vector<uint64_t> emit_adder(const std::vector<uint64_t>& a, const std::vector<uint64_t>& b) {
        std::vector<uint64_t> sum(a.size());
        uint64_t carry = mem_.alloc_stack_bits(1);
        mem_.write_bit(carry, 0);
        for (size_t i = 0; i < a.size(); ++i) {
            auto [s, c] = emit_full_adder(a[i], b[i], carry);
            sum[i] = s;
            carry = c;
        }
        return sum;
    }

    const std::vector<NandInst>& program() const { return program_; }

private:
    ProcessBitMemory& mem_;
    uint64_t pid_;
    std::vector<NandInst> program_;
};

// Simulates the 16x16 Compute Tile (65,536 NAND operators) with Clean/Dirty hazard scheduling
struct SimStats {
    uint64_t cycles = 0;
    uint64_t total_nands_executed = 0;
    uint64_t max_parallel_nands_in_cycle = 0;
};

SimStats execute_on_tile(ProcessBitMemory& mem, const std::vector<NandInst>& prog) {
    SimStats stats{};
    const size_t n = prog.size();
    std::vector<uint8_t> done(n, 0);

    // Mark all target write-back bits DIRTY prior to execution wave
    for (const auto& inst : prog) {
        mem.mark_dirty(inst.wb_addr);
    }

    size_t completed = 0;
    while (completed < n) {
        std::vector<size_t> ready_wave;
        for (size_t i = 0; i < n; ++i) {
            if (done[i]) continue;
            if (mem.is_clean(prog[i].l_addr) && mem.is_clean(prog[i].r_addr)) {
                ready_wave.push_back(i);
                if (ready_wave.size() == 65536) break; // 16x16 x 256 NAND operators max per wave
            }
        }

        assert(!ready_wave.empty() && "Deadlock detected in NAND dependency graph!");
        stats.cycles++;
        stats.total_nands_executed += ready_wave.size();
        stats.max_parallel_nands_in_cycle = std::max<uint64_t>(
            stats.max_parallel_nands_in_cycle, ready_wave.size());

        // Fire all independent NAND gates simultaneously across the 128->1 reduction trees
        for (size_t idx : ready_wave) {
            const auto& inst = prog[idx];
            const uint8_t l = mem.read_bit(inst.l_addr);
            const uint8_t r = mem.read_bit(inst.r_addr);
            const uint8_t out = (~(l & r)) & 1U;
            mem.mark_read_ack(inst.l_addr);
            mem.mark_read_ack(inst.r_addr);
            mem.write_bit(inst.wb_addr, out);
            done[idx] = 1;
            ++completed;
        }
    }
    return stats;
}

} // namespace brians_arch

int main() {
    using namespace brians_arch;

    ProcessBitMemory proc_mem;
    NandNetlistCompiler compiler(proc_mem, /*pid=*/42);

    // Allocate two 16-bit numbers on the upward-growing stack, and output buffer on downward-growing heap
    std::vector<uint64_t> a_bits(16), b_bits(16);
    const uint16_t val_a = 1337;
    const uint16_t val_b = 2026;

    for (int i = 0; i < 16; ++i) {
        a_bits[i] = proc_mem.alloc_stack_bits(1);
        b_bits[i] = proc_mem.alloc_stack_bits(1);
        proc_mem.write_bit(a_bits[i], (val_a >> i) & 1U);
        proc_mem.write_bit(b_bits[i], (val_b >> i) & 1U);
    }

    auto sum_bits = compiler.emit_adder(a_bits, b_bits);
    uint64_t heap_out_base = proc_mem.alloc_heap_bits(16);
    std::vector<uint64_t> heap_out_bits(16);
    for (int i = 0; i < 16; ++i) {
        // Copy stack result to heap via double-NAND (NOT -> NOT)
        uint64_t inv = compiler.emit_not(sum_bits[i]);
        heap_out_bits[i] = compiler.emit_nand(inv, inv, heap_out_base + i);
    }

    SimStats stats = execute_on_tile(proc_mem, compiler.program());

    uint16_t result = 0;
    for (int i = 0; i < 16; ++i) {
        result |= (static_cast<uint16_t>(proc_mem.read_bit(heap_out_bits[i])) << i);
    }

    std::cout << "BriansArch 16x16x256 NAND Tile Simulation\n"
              << "  Compiled NAND Gates:  " << stats.total_nands_executed << "\n"
              << "  Wavefront Cycles:     " << stats.cycles << "\n"
              << "  Max Parallel Gates:   " << stats.max_parallel_nands_in_cycle << " gates/cycle\n"
              << "  Stack Input A + B:    " << val_a << " + " << val_b << "\n"
              << "  Heap Output Result:   " << result
              << (result == (val_a + val_b) ? " [PASS - Bit-Exact]\n" : " [FAIL]\n");

    return (result == (val_a + val_b)) ? 0 : 1;
}
