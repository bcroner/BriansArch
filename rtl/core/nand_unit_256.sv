module nand_unit_256
    import brians_arch_pkg::*;
(
    input  logic                      clk,
    input  logic                      rst_n,

    // Two-phase tile selection + single-line serial trigger protocol
    input  logic                      unit_selected,
    input  logic                      single_line_sig, // 1-bit control/strobe line

    // 256-bit bidirectional I/O bus to StripperOS RISC-V lane controller
    input  logic [UNIT_IO_WIDTH-1:0]  io_data_in,
    input  logic                      io_write_en,
    output logic [UNIT_IO_WIDTH-1:0]  io_data_out,
    output logic                      unit_busy,
    output logic                      unit_done
);

    unit_proto_state_t state;
    logic [7:0]        shift_idx;
    logic [255:0]      io_out_reg;

    // 256 NAND operators arranged in binary reduction tree:
    // Level 0: [0..127]   (128 gates)
    // Level 1: [128..191] (64 gates)
    // Level 2: [192..223] (32 gates)
    // Level 3: [224..239] (16 gates)
    // Level 4: [240..247] (8 gates)
    // Level 5: [248..251] (4 gates)
    // Level 6: [252..253] (2 gates)
    // Level 7: [254]      (1 gate)
    // Root/Feedback: [255] (1 gate)
    logic [255:0]      op_load_en;
    nand_inst_t        op_inst_bus;
    cache_block16_t    op_cache_bus;

    logic [255:0]      op_ready;
    logic [255:0]      op_done;
    logic [255:0]      op_result;
    logic [255:0]      op_branch;
    logic [63:0]       op_next_ip;
    cache_block16_t    op_cache_out;

    // Uniform Mux/Demux cascade routing between tree levels (128 -> 64 -> 32 -> 16 -> 8 -> 4 -> 2 -> 1)
    logic [255:0]      casc_l_val, casc_l_bit;
    logic [255:0]      casc_r_val, casc_r_bit;

    always_comb begin
        casc_l_val = '0;
        casc_l_bit = '0;
        casc_r_val = '0;
        casc_r_bit = '0;

        // Route Level 0 (0..127) -> Level 1 (128..191)
        for (int i = 0; i < 64; i++) begin
            casc_l_val[128 + i] = op_done[2*i];
            casc_l_bit[128 + i] = op_result[2*i];
            casc_r_val[128 + i] = op_done[2*i + 1];
            casc_r_bit[128 + i] = op_result[2*i + 1];
        end
        // Route Level 1 (128..191) -> Level 2 (192..223)
        for (int i = 0; i < 32; i++) begin
            casc_l_val[192 + i] = op_done[128 + 2*i];
            casc_l_bit[192 + i] = op_result[128 + 2*i];
            casc_r_val[192 + i] = op_done[128 + 2*i + 1];
            casc_r_bit[192 + i] = op_result[128 + 2*i + 1];
        end
        // Route Level 2 (192..223) -> Level 3 (224..239)
        for (int i = 0; i < 16; i++) begin
            casc_l_val[224 + i] = op_done[192 + 2*i];
            casc_l_bit[224 + i] = op_result[192 + 2*i];
            casc_r_val[224 + i] = op_done[192 + 2*i + 1];
            casc_r_bit[224 + i] = op_result[192 + 2*i + 1];
        end
        // Route Level 3 (224..239) -> Level 4 (240..247)
        for (int i = 0; i < 8; i++) begin
            casc_l_val[240 + i] = op_done[224 + 2*i];
            casc_l_bit[240 + i] = op_result[224 + 2*i];
            casc_r_val[240 + i] = op_done[224 + 2*i + 1];
            casc_r_bit[240 + i] = op_result[224 + 2*i + 1];
        end
        // Route Level 4 (240..247) -> Level 5 (248..251)
        for (int i = 0; i < 4; i++) begin
            casc_l_val[248 + i] = op_done[240 + 2*i];
            casc_l_bit[248 + i] = op_result[240 + 2*i];
            casc_r_val[248 + i] = op_done[240 + 2*i + 1];
            casc_r_bit[248 + i] = op_result[240 + 2*i + 1];
        end
        // Route Level 5 (248..251) -> Level 6 (252..253)
        for (int i = 0; i < 2; i++) begin
            casc_l_val[252 + i] = op_done[248 + 2*i];
            casc_l_bit[252 + i] = op_result[248 + 2*i];
            casc_r_val[252 + i] = op_done[248 + 2*i + 1];
            casc_r_bit[252 + i] = op_result[248 + 2*i + 1];
        end
        // Route Level 6 (252..253) -> Level 7 (254) -> Root Feedback (255)
        casc_l_val[254] = op_done[252];
        casc_l_bit[254] = op_result[252];
        casc_r_val[254] = op_done[253];
        casc_r_bit[254] = op_result[253];

        casc_l_val[255] = op_done[254];
        casc_l_bit[255] = op_result[254];
    end

    genvar g;
    generate
        for (g = 0; g < UNIT_NAND_COUNT; g++) begin : gen_nand_tree
            nand_operator u_op (
                .clk             (clk),
                .rst_n           (rst_n),
                .load_en         (op_load_en[g]),
                .inst_in         (op_inst_bus),
                .cache_in        (op_cache_bus),
                .cascade_l_valid (casc_l_val[g]),
                .cascade_l_bit   (casc_l_bit[g]),
                .cascade_r_valid (casc_r_val[g]),
                .cascade_r_bit   (casc_r_bit[g]),
                .exec_en         (state == PROTO_EXEC_TREE),
                .ready_to_fire   (op_ready[g]),
                .fired_done      (op_done[g]),
                .nand_result_bit (op_result[g]),
                .branch_taken    (op_branch[g]),
                .next_ip         (op_next_ip[g]),
                .cache_out       (op_cache_out[g])
            );
        end
    endgenerate

    // Single-line protocol controller + Mux/Demux Demultiplexer
    always_comb begin
        op_load_en   = '0;
        op_inst_bus  = '0;
        op_cache_bus = '0;

        if (state == PROTO_LOAD_INST && unit_selected && io_write_en) begin
            op_load_en[shift_idx]        = 1'b1;
            op_inst_bus.pid              = io_data_in[63:0];
            op_inst_bus.l_addr           = io_data_in[127:64];
            op_inst_bus.r_addr           = io_data_in[191:128];
            op_inst_bus.wb_addr          = io_data_in[255:192];
            op_cache_bus.pid             = io_data_in[63:0];
            op_cache_bus.tag_block_addr  = io_data_in[255:196];
            op_cache_bus.clean           = 16'hFFFF;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= PROTO_IDLE;
            shift_idx  <= 8'd0;
            io_out_reg <= '0;
        end else begin
            case (state)
                PROTO_IDLE: begin
                    if (unit_selected && single_line_sig) begin
                        state     <= PROTO_LOAD_INST;
                        shift_idx <= 8'd0;
                    end
                end
                PROTO_LOAD_INST: begin
                    if (unit_selected && io_write_en) begin
                        if (shift_idx == 8'd255) begin
                            state <= PROTO_EXEC_TREE;
                        end else begin
                            shift_idx <= shift_idx + 8'd1;
                        end
                    end
                end
                PROTO_EXEC_TREE: begin
                    if (&op_done) begin
                        io_out_reg <= op_result;
                        state      <= PROTO_DRAIN_IO;
                    end
                end
                PROTO_DRAIN_IO: begin
                    if (unit_selected && !single_line_sig) begin
                        state <= PROTO_IDLE;
                    end
                end
                default: state <= PROTO_IDLE;
            endcase
        end
    end

    assign io_data_out = io_out_reg;
    assign unit_busy   = (state != PROTO_IDLE);
    assign unit_done   = (state == PROTO_DRAIN_IO);

endmodule : nand_unit_256
