// Cycle-level testbench: PCIe bridge + compute tile, loaded over AXI4-Stream.
// Each test unit gets a random 256-instruction program; the 256-bit result drained
// back over AXI4-Stream is checked bit for bit against a reference model.
// Build: verilator --binary --timing -Wno-fatal --top-module tb_tile \
//          rtl/pkg/brians_arch_pkg.sv rtl/core/nand_operator.sv rtl/core/nand_unit_256.sv \
//          rtl/tile/compute_tile_16x16.sv rtl/io/pcie_tile_bridge.sv tb/tb_tile.sv
module tb_tile;
    import brians_arch_pkg::*;

    localparam int unsigned ROWS = 2;
    localparam int unsigned COLS = 2;
    localparam logic [31:0] TILE_ID = 32'h0000_0001;

    logic clk = 1'b0;
    logic rst_n = 1'b0;
    always #5 clk = ~clk;

    logic [383:0] s_tdata = '0;
    logic         s_tvalid = 1'b0;
    logic         s_tready;
    logic [319:0] m_tdata;
    logic         m_tvalid, m_tlast;
    logic         m_tready = 1'b0;

    logic [ROWS-1:0]          row_lane_sel, lane_single_line, lane_io_write_en;
    logic [3:0]               col_unit_sel   [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_in  [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_out [ROWS];
    logic [ROWS-1:0]          lane_unit_busy, lane_unit_accept, lane_unit_done;
    logic [3:0]               lane_done_col  [ROWS];

    pcie_tile_bridge #(.TILE_ID(TILE_ID), .ROWS(ROWS)) u_bridge (
        .clk, .rst_n,
        .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tlast(1'b0), .s_axis_tready(s_tready),
        .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tlast(m_tlast), .m_axis_tready(m_tready),
        .row_lane_sel, .col_unit_sel, .lane_single_line, .lane_io_write_en, .lane_io_data_in,
        .lane_io_data_out, .lane_unit_busy, .lane_unit_accept, .lane_unit_done, .lane_done_col
    );

    compute_tile_16x16 #(.ROWS(ROWS), .COLS(COLS)) u_tile (
        .clk, .rst_n,
        .row_lane_sel, .col_unit_sel, .lane_single_line, .lane_io_write_en, .lane_io_data_in,
        .lane_io_data_out, .lane_unit_busy, .lane_unit_accept, .lane_unit_done, .lane_done_col
    );

    // ---- Programs: up to 4 units (row, col), each 256 operators ----
    typedef struct {
        logic [63:0] l [256];
        logic [63:0] r [256];
        logic [63:0] wb[256];
        logic [63:0] ip[256];
        logic [15:0] data[256];
    } prog_t;
    prog_t progs[4];
    logic [255:0] expected[4];
    logic [255:0] received[4];
    bit           got[4];

    function automatic logic [255:0] reference(input int u);
        logic [255:0] res;
        int base[9] = '{0, 128, 192, 224, 240, 248, 252, 254, 255};
        int cnt [8] = '{128, 64, 32, 16, 8, 4, 2, 1};
        res = '0;
        for (int g = 0; g < 128; g++)
            res[g] = ~(progs[u].data[g][progs[u].l[g][3:0]] & progs[u].data[g][progs[u].r[g][3:0]]);
        for (int k = 1; k < 8; k++)
            for (int i = 0; i < cnt[k]; i++)
                res[base[k] + i] = ~(res[base[k-1] + 2*i] & res[base[k-1] + 2*i + 1]);
        res[255] = ~(res[254] & progs[u].data[255][progs[u].r[255][3:0]]);
        return res;
    endfunction

    function automatic logic [63:0] rand64();
        return {$urandom, $urandom};
    endfunction

    task automatic make_prog(input int u);
        for (int g = 0; g < 256; g++) begin
            progs[u].l[g]    = rand64();
            progs[u].r[g]    = rand64();
            progs[u].wb[g]   = rand64();
            progs[u].ip[g]   = rand64();
            progs[u].data[g] = 16'($urandom);
        end
        expected[u] = reference(u);
        got[u] = 1'b0;
    endtask

    function automatic logic [383:0] beat(input logic [31:0] tile, input int row, input int col,
                                          input logic [255:0] payload);
        return {tile, 4'(row), 4'(col), 88'd0, payload};
    endfunction

    function automatic logic [255:0] inst_payload(input int u, input int g);
        return {progs[u].wb[g], progs[u].r[g], progs[u].l[g], 64'd42};
    endfunction

    function automatic logic [255:0] cache_payload(input int u, input int g);
        return {96'd0, 16'hFFFF, progs[u].data[g], {progs[u].wb[g][63:4], 4'd0}, progs[u].ip[g]};
    endfunction

    // Send one AXI4-Stream beat, waiting while tready is low.
    int stalls = 0;
    task automatic send(input logic [383:0] d);
        @(negedge clk);
        s_tdata  = d;
        s_tvalid = 1'b1;
        #1;
        while (!s_tready) begin
            stalls++;
            @(negedge clk);
            #1;
        end
        @(posedge clk);
        #1;
        s_tvalid = 1'b0;
    endtask

    // Load several units with their beats interleaved, as a DMA engine might.
    task automatic load_units(input int n, input int unit_ids[4], input int rows[4], input int cols[4]);
        for (int g = 0; g < 256; g++)
            for (int k = 0; k < n; k++) send(beat(TILE_ID, rows[k], cols[k], inst_payload(unit_ids[k], g)));
        for (int g = 0; g < 256; g++)
            for (int k = 0; k < n; k++) send(beat(TILE_ID, rows[k], cols[k], cache_payload(unit_ids[k], g)));
    endtask

    // Host side: random backpressure; record every result handed over.
    int results = 0;
    int cycles  = 0;
    always @(posedge clk) cycles <= cycles + 1;
    int unit_at[ROWS][COLS];
    always @(posedge clk) begin
        if (rst_n && m_tvalid && m_tready) begin
            automatic int row = int'(m_tdata[287:284]);
            automatic int col = int'(m_tdata[283:280]);
            automatic int u   = unit_at[row][col];
            if (m_tdata[319:288] != TILE_ID) $error("result carries wrong tile id %h", m_tdata[319:288]);
            if (u < 0) $error("result from unit (%0d,%0d), which was not loaded", row, col);
            else begin
                received[u] = m_tdata[255:0];
                got[u] = 1'b1;
            end
            results++;
        end
        m_tready <= ($urandom % 4) != 0;
    end

    int errors = 0;
    task automatic check(input int u, input string name);
        if (!got[u]) begin
            $display("FAIL %s: no result", name); errors++;
        end else if (received[u] !== expected[u]) begin
            $display("FAIL %s: %0d of 256 result bits wrong", name, $countones(received[u] ^ expected[u]));
            errors++;
        end else begin
            $display("PASS %s: all 256 result bits match the reference", name);
        end
    endtask

    task automatic wait_results(input int n);
        int t = 0;
        while (results < n && t < 20000) begin @(posedge clk); t++; end
    endtask

    initial begin
        int ids[4], rows[4], cols[4];
        for (int r = 0; r < ROWS; r++) for (int c = 0; c < COLS; c++) unit_at[r][c] = -1;
        repeat (3) @(posedge clk);
        rst_n = 1'b1;

        // Round 1: three units in two lanes, beats interleaved.
        for (int u = 0; u < 3; u++) make_prog(u);
        ids  = '{0, 1, 2, 0};
        rows = '{0, 1, 1, 0};
        cols = '{1, 0, 1, 0};
        for (int k = 0; k < 3; k++) unit_at[rows[k]][cols[k]] = ids[k];
        load_units(3, ids, rows, cols);
        begin
            int t0 = cycles;
            wait_results(3);
            $display("round 1: last load beat to third result handed over: %0d cycles", cycles - t0);
        end
        check(0, "unit (lane 0, col 1)");
        check(1, "unit (lane 1, col 0)");
        check(2, "unit (lane 1, col 1)");

        // Beats for another tile, and for a lane this tile does not have, are dropped.
        send(beat(32'h0000_0009, 0, 0, '1));
        send(beat(TILE_ID, 7, 0, '1));
        repeat (20) @(posedge clk);
        if (results != 3) begin $display("FAIL: dropped beats produced a result"); errors++; end
        else $display("PASS beats for another tile or a missing lane are dropped");

        // Round 2: reuse a drained unit with a new program, plus a fresh unit.
        make_prog(0);
        make_prog(3);
        ids  = '{0, 3, 0, 0};
        rows = '{0, 0, 0, 0};
        cols = '{1, 0, 0, 0};
        unit_at[0][1] = 0;
        unit_at[0][0] = 3;
        load_units(2, ids, rows, cols);
        wait_results(5);
        check(0, "reused unit (lane 0, col 1), second program");
        check(3, "unit (lane 0, col 0), loaded alongside it");

        $display("input stalls: %0d cycles; results drained: %0d", stalls, results);
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("TESTS FAILED: %0d", errors);
        $finish;
    end

    initial begin
        #5_000_000;
        $display("FAIL: timeout");
        $finish;
    end

endmodule : tb_tile
