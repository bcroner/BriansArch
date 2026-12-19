#include "netlist_loader.hpp"
#include "isa_lifter.hpp"
#include "nand_executor.hpp"
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace brians_arch {

uint64_t read_guest_reg(const ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r) {
    uint64_t val = 0;
    for (uint32_t b = 0; b < rf.reg_width; ++b)
        val |= (static_cast<uint64_t>(mem.read_bit(rf.reg_bits[r][b])) << b);
    return val;
}

void write_guest_reg(ProcessBitMemory& mem, const GuestRegisterFile& rf, uint32_t r, uint64_t val) {
    for (uint32_t b = 0; b < rf.reg_width; ++b)
        mem.write_bit(rf.reg_bits[r][b], static_cast<uint8_t>((val >> b) & 1ULL));
}

} // namespace brians_arch

// Checks hold in Release builds too (assert is compiled out under NDEBUG).
static void require(bool ok, const char* what) {
    if (!ok) {
        std::cerr << "FAIL: " << what << "\n";
        std::exit(1);
    }
}

int main() {
    using namespace brians_arch;
    try {
        // 64-bit Kogge-Stone CLA Addition on x86-64 (ADD RAX, RCX)
        ProcessBitMemory mem_x86;
        auto alloc = [&]() { return mem_x86.alloc_stack_bits(1); };
        auto rf_x86 = MultiIsaLifter::init_guest_regs(
            8, 64, alloc, [&](uint64_t a, uint8_t v) { mem_x86.write_bit(a, v); });

        const uint64_t big_a = 0x7FFFFFFFFFFFFFFFULL; // carry ripples through all 63 low bits
        const uint64_t big_b = 0x0000000000000001ULL;
        write_guest_reg(mem_x86, rf_x86, 0, big_a);
        write_guest_reg(mem_x86, rf_x86, 1, big_b);

        std::vector<uint8_t> x86_bin = {0x48, 0x01, 0xC8}; // 64-bit ADD RAX, RCX
        auto x86_prog = MultiIsaLifter::lift_x86_64(x86_bin, /*pid=*/20, rf_x86, alloc);
        auto stats = execute_turing_program(mem_x86, x86_prog);
        const uint64_t res = read_guest_reg(mem_x86, rf_x86, 0);
        require(res == 0x8000000000000000ULL, "64-bit carry chain");
        require(read_guest_reg(mem_x86, rf_x86, 1) == big_b, "source register unchanged");

        std::cout << "BriansArch 64-Bit O(log N) Kogge-Stone Parallel Adder Verification\n"
                  << "  64-Bit Carry-Chain Test:  0x" << std::hex << big_a << " + 0x" << big_b
                  << " = 0x" << res << std::dec << " [PASS]\n"
                  << "  NAND instructions:        " << x86_prog.size() << "\n"
                  << "  Wavefront Cycles:         " << stats.cycles << " cycles (vs 128+ for ripple-carry)\n"
                  << "  Peak Parallel NAND Width: " << stats.max_parallel_nands << " gates/cycle\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
