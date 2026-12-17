module nand_operator
    import brians_arch_pkg::*;
(
    input  logic           clk,
    input  logic           rst_n,

    // Configuration / load interface from Unit Mux/Demux Fabric
    input  logic           load_en,
    input  nand_inst_t     inst_in,
    input  cache_block16_t cache_in,

    // Tree cascade bypass inputs from previous reduction level
    input  logic           cascade_l_valid,
    input  logic           cascade_l_bit,
    input  logic           cascade_r_valid,
    input  logic           cascade_r_bit,

    // Execution control & outputs
    input  logic           exec_en,
    output logic           ready_to_fire,
    output logic           fired_done,
    output logic           nand_result_bit,
    output logic           branch_taken,
    output logic [63:0]    next_ip,
    output cache_block16_t cache_out
);

    nand_inst_t     inst_reg;
    cache_block16_t cache_reg;

    wire [3:0] l_off  = inst_reg.l_addr[3:0];
    wire [3:0] r_off  = inst_reg.r_addr[3:0];
    wire [3:0] wb_off = inst_reg.wb_addr[3:0];

    // Check dependency scoreboard: both L and R bits must be CLEAN (or supplied via tree cascade)
    wire l_ready = cascade_l_valid || cache_reg.clean[l_off];
    wire r_ready = cascade_r_valid || cache_reg.clean[r_off];

    wire l_val = cascade_l_valid ? cascade_l_bit : cache_reg.data[l_off];
    wire r_val = cascade_r_valid ? cascade_r_bit : cache_reg.data[r_off];

    // Core NAND gate evaluation: ~(L & R)
    wire nand_out = ~(l_val & r_val);

    assign ready_to_fire   = exec_en && !fired_done && l_ready && r_ready;
    assign nand_result_bit = nand_out;
    assign branch_taken    = fired_done && nand_out;
    assign next_ip         = nand_out ? inst_reg.cond_branch_ip : 64'd0;
    assign cache_out       = cache_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            inst_reg   <= '0;
            cache_reg  <= '0;
            fired_done <= 1'b0;
        end else if (load_en) begin
            inst_reg   <= inst_in;
            cache_reg  <= cache_in;
            // Mark destination write-back bit DIRTY until this NAND gate fires
            cache_reg.clean[inst_in.wb_addr[3:0]]    <= 1'b0;
            cache_reg.read_ack[inst_in.wb_addr[3:0]] <= 1'b0;
            fired_done <= 1'b0;
        end else if (ready_to_fire) begin
            // Write result bit, mark destination CLEAN, and mark source operands READ_ACK
            cache_reg.data[wb_off]     <= nand_out;
            cache_reg.clean[wb_off]    <= 1'b1;
            cache_reg.read_ack[l_off]  <= 1'b1;
            cache_reg.read_ack[r_off]  <= 1'b1;
            fired_done                 <= 1'b1;
        end
    end

endmodule : nand_operator
