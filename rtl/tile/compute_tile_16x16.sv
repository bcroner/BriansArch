module compute_tile_16x16
    import brians_arch_pkg::*;
(
    input  logic                     clk,
    input  logic                     rst_n,

    // Two-phase addressing from 17-core StripperOS RISC-V Controller:
    // Phase 1: row_lane_sel[15:0] selects horizontal lane (1 dedicated RISC-V core per lane)
    // Phase 2: col_unit_sel[16][3:0] selects vertical 256-NAND unit [0..15] within each lane
    input  logic [TILE_ROWS-1:0]     row_lane_sel,
    input  logic [3:0]               col_unit_sel      [TILE_ROWS],
    input  logic [TILE_ROWS-1:0]     lane_single_line,
    input  logic [TILE_ROWS-1:0]     lane_io_write_en,
    input  logic [UNIT_IO_WIDTH-1:0] lane_io_data_in   [TILE_ROWS],

    output logic [UNIT_IO_WIDTH-1:0] lane_io_data_out  [TILE_ROWS],
    output logic [TILE_ROWS-1:0]     lane_unit_busy,
    output logic [TILE_ROWS-1:0]     lane_unit_done
);

    genvar r, c;
    generate
        for (r = 0; r < TILE_ROWS; r++) begin : gen_row_lane
            logic [UNIT_IO_WIDTH-1:0] col_out  [TILE_COLS];
            logic [TILE_COLS-1:0]     col_busy;
            logic [TILE_COLS-1:0]     col_done;

            for (c = 0; c < TILE_COLS; c++) begin : gen_col_unit
                wire is_selected = row_lane_sel[r] && (col_unit_sel[r] == 4'(c));

                nand_unit_256 u_unit (
                    .clk             (clk),
                    .rst_n           (rst_n),
                    .unit_selected   (is_selected),
                    .single_line_sig (lane_single_line[r]),
                    .io_data_in      (lane_io_data_in[r]),
                    .io_write_en     (lane_io_write_en[r]),
                    .io_data_out     (col_out[c]),
                    .unit_busy       (col_busy[c]),
                    .unit_done       (col_done[c])
                );
            end

            // Mux selected vertical unit's 256-bit I/O back to this lane's RISC-V core
            assign lane_io_data_out[r] = col_out[col_unit_sel[r]];
            assign lane_unit_busy[r]   = col_busy[col_unit_sel[r]];
            assign lane_unit_done[r]   = col_done[col_unit_sel[r]];
        end
    endgenerate

endmodule : compute_tile_16x16
