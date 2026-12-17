module pcie_tile_bridge
    import brians_arch_pkg::*;
#(
    parameter logic [31:0] TILE_ID = 32'h0000_0001
)(
    input  logic                     clk,
    input  logic                     rst_n,

    // AXI4-Stream Slave (Host PCIe DMA / Chiplet Interconnect -> BriansArch Tile)
    // Beat format: [383:352]=tile_id, [351:348]=row_lane, [347:344]=col_unit, [319:0]=nand_inst_t
    input  logic [383:0]             s_axis_tdata,
    input  logic                     s_axis_tvalid,
    input  logic                     s_axis_tlast,
    output logic                     s_axis_tready,

    // AXI4-Stream Master (BriansArch Tile -> Host PCIe DMA / Chiplet Interconnect)
    // Beat format: [319:288]=tile_id, [287:284]=row_lane, [283:280]=col_unit, [255:0]=256-bit NAND result
    output logic [319:0]             m_axis_tdata,
    output logic                     m_axis_tvalid,
    output logic                     m_axis_tlast,
    input  logic                     m_axis_tready,

    // Direct hardware interface to compute_tile_16x16
    output logic [TILE_ROWS-1:0]     row_lane_sel,
    output logic [3:0]               col_unit_sel      [TILE_ROWS],
    output logic [TILE_ROWS-1:0]     lane_single_line,
    output logic [TILE_ROWS-1:0]     lane_io_write_en,
    output logic [UNIT_IO_WIDTH-1:0] lane_io_data_in   [TILE_ROWS],

    input  logic [UNIT_IO_WIDTH-1:0] lane_io_data_out  [TILE_ROWS],
    input  logic [TILE_ROWS-1:0]     lane_unit_busy,
    input  logic [TILE_ROWS-1:0]     lane_unit_done
);

    wire [31:0] target_tile = s_axis_tdata[383:352];
    wire [3:0]  target_row  = s_axis_tdata[351:348];
    wire [3:0]  target_col  = s_axis_tdata[347:344];
    wire        tile_match  = (target_tile == TILE_ID);

    // Accept AXI4-Stream beat whenever target lane is not stalled
    assign s_axis_tready = !tile_match || !lane_unit_busy[target_row];

    // Drive 2-phase addressing and 256-bit I/O bus to selected lane
    always_comb begin
        row_lane_sel     = '0;
        lane_single_line = '0;
        lane_io_write_en = '0;
        for (int r = 0; r < TILE_ROWS; r++) begin
            col_unit_sel[r]    = 4'd0;
            lane_io_data_in[r] = '0;
        end

        if (s_axis_tvalid && tile_match && !lane_unit_busy[target_row]) begin
            row_lane_sel[target_row]     = 1'b1;
            col_unit_sel[target_row]     = target_col;
            lane_single_line[target_row] = 1'b1;
            lane_io_write_en[target_row] = 1'b1;
            lane_io_data_in[target_row]  = s_axis_tdata[255:0];
        end
    end

    // Round-robin / priority encoder to drain completed 256-bit results onto AXI4-Stream Master
    logic [3:0] drain_row;
    logic       any_done;

    always_comb begin
        drain_row = 4'd0;
        any_done  = 1'b0;
        for (int r = 0; r < TILE_ROWS; r++) begin
            if (lane_unit_done[r] && !any_done) begin
                drain_row = 4'(r);
                any_done  = 1'b1;
            end
        end
    end

    assign m_axis_tvalid = any_done;
    assign m_axis_tlast  = any_done;
    assign m_axis_tdata  = {TILE_ID, drain_row, col_unit_sel[drain_row], 24'd0, lane_io_data_out[drain_row]};

endmodule : pcie_tile_bridge
