`timescale 1ns/1ps

// psram_sdram -- Atari800 SDRAM-compatible front end for two APS6404L QPI PSRAMs.
//
// The legacy Atari core addresses a 16-bit-wide SDRAM through a level request
// and a xnor-style COMPLETE handshake.  This bridge keeps that host port in
// clk_ref (clk_sys), but moves all real PSRAM traffic into clk (clk_ram/SCLK).
// A single outstanding host request is latched on the REQUEST rising edge and
// handed to the PSRAM scheduler through conservative toggle synchronisers.
// REFRESH is ignored: PSRAM self-refreshes.
//
// Mapping (2 x 8 MiB):
//   chip = addr[23]                 (addr[24] is the ZPU window and is ignored)
//   psram byte addr = {addr[22:1], 1'b0}
//   byte[0] selects the byte lane inside that 16-bit word
//
// Calibration uses the proven TI/Amstrad/C64 psram.sv + psram_cal3.sv +
// psram_dps.sv stack.  While cal_busy is high the calibrator owns both PSRAM
// host ports and the core is held in reset by the top level.

module psram_sdram #(
    parameter integer S          = 20,
    parameter [22:0]  CAL_BASE   = 23'h7c0000,
    parameter [4:0]   DPS_CNTL   = 5'd2,
    parameter integer DPS_DIRUP  = 1,
    parameter integer OP_TMO     = 16384,
    parameter integer PWRUP_CYCLES = 30000,
    parameter integer RST_CYCLES   = 4000,
    parameter integer MID_CYCLES   = 100,
    parameter integer CAL_WORDS    = 16,
    parameter integer CAL_PASSES   = 4
) (
    // ---- physical PSRAM pads, chip 1 ----
    output              PSRAM_SCLK,
    output              PSRAM_CE_N,
    output        [3:0] PSRAM_SIO_OUT,
    output        [3:0] PSRAM_SIO_OE,
    input         [3:0] PSRAM_SIO_IN,

    // ---- physical PSRAM pads, chip 2 ----
    output              PSRAM2_SCLK,
    output              PSRAM2_CE_N,
    output        [3:0] PSRAM2_SIO_OUT,
    output        [3:0] PSRAM2_SIO_OE,
    input         [3:0] PSRAM2_SIO_IN,

    // ---- clocks / calibration plumbing ----
    input               init,            // held while either PLL is unlocked
    input               clk,             // clk_ram: fabric clock and SCLK pad
    input               clk_ref,         // clk_sys: host side of this bridge
    input               clk_cap,         // phase-shifted capture clock
    input               scanclk,         // PLL reference for DPS
    input               pll_phase_done,
    output              pll_phase_en,
    output              pll_updn,
    output        [4:0] pll_cntsel,
    output              cal_done,
    output              cal_fail,
    output              cal_busy,
    output       [63:0] cal_status,
    output              cal_ready,

    // ---- core-facing SDRAM-compatible port (clk_ref domain) ----
    input         [24:0] addr,
    input         [31:0] din,
    output        [31:0] dout,
    input                read_en,
    input                write_en,
    input                request,
    input                byte_access,
    input                word_access,
    input                longword_access,
    input                refresh,
    output               complete,
    output reg           reset_client_n
);

    assign PSRAM_SCLK  = clk;
    assign PSRAM2_SCLK = clk;

    wire rst_n = ~init;

    // ======================================================================
    // PSRAM controllers + shared calibration
    // ======================================================================
    wire        p1_ready, p2_ready;
    wire [15:0] p1_dout, p2_dout;
    reg  [22:0] p1_addr, p2_addr;
    reg  [1:0]  p1_wtbt, p2_wtbt;
    reg  [15:0] p1_din, p2_din;
    reg         p1_rd, p1_we, p2_rd, p2_we;

    wire [22:0] cal_addr;
    wire [1:0]  cal_wtbt;
    wire [15:0] cal_din;
    wire        cal_rd1, cal_we1, cal_rd2, cal_we2;
    wire [2:0]  cal_c;

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES  (RST_CYCLES),
        .MID_CYCLES  (MID_CYCLES),
        .LEAN        (1)
    ) psram1 (
        .clk    (clk),
        .reset  (init),
        .init   (init),
        .ce_n   (PSRAM_CE_N),
        .sio_out(PSRAM_SIO_OUT),
        .sio_oe (PSRAM_SIO_OE),
        .sio_in (PSRAM_SIO_IN),
        .clk_cap(clk_cap),
        .cap_sel(cal_c),
        .ready  (p1_ready),
        .addr   (cal_busy ? cal_addr : p1_addr),
        .wtbt   (cal_busy ? cal_wtbt : p1_wtbt),
        .rd     (cal_busy ? cal_rd1  : p1_rd),
        .we     (cal_busy ? cal_we1  : p1_we),
        .din    (cal_busy ? cal_din  : p1_din),
        .dout   (p1_dout)
    );

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES  (RST_CYCLES),
        .MID_CYCLES  (MID_CYCLES),
        .LEAN        (1)
    ) psram2 (
        .clk    (clk),
        .reset  (init),
        .init   (init),
        .ce_n   (PSRAM2_CE_N),
        .sio_out(PSRAM2_SIO_OUT),
        .sio_oe (PSRAM2_SIO_OE),
        .sio_in (PSRAM2_SIO_IN),
        .clk_cap(clk_cap),
        .cap_sel(cal_c),
        .ready  (p2_ready),
        .addr   (cal_busy ? cal_addr : p2_addr),
        .wtbt   (cal_busy ? cal_wtbt : p2_wtbt),
        .rd     (cal_busy ? cal_rd2  : p2_rd),
        .we     (cal_busy ? cal_we2  : p2_we),
        .din    (cal_busy ? cal_din  : p2_din),
        .dout   (p2_dout)
    );

    reg clk_det = 1'b0;
    always @(posedge clk_cap) clk_det <= clk;

    wire dps_phase_en, dps_updn;
    wire dps_req_tgl, dps_req_up, dps_done_tgl, dps_err;

    psram_cal3 #(
        .CHIPS     (2),
        .BASE_ADDR (CAL_BASE),
        .N_WORDS   (CAL_WORDS),
        .PASSES    (CAL_PASSES),
        .S         (S),
        .DEF_C     (3'd3)
    ) cal (
        .clk        (clk),
        .rst_n      (rst_n),
        .recal      (1'b0),
        .ready1     (p1_ready),
        .dout1      (p1_dout),
        .rd1        (cal_rd1),
        .we1        (cal_we1),
        .ready2     (p2_ready),
        .dout2      (p2_dout),
        .rd2        (cal_rd2),
        .we2        (cal_we2),
        .addr       (cal_addr),
        .wtbt       (cal_wtbt),
        .din        (cal_din),
        .cap_c      (cal_c),
        .dps_req_tgl(dps_req_tgl),
        .dps_req_up (dps_req_up),
        .dps_done_tgl(dps_done_tgl),
        .dps_err    (dps_err),
        .clk_det    (clk_det),
        .busy       (cal_busy),
        .done       (cal_done),
        .fail       (cal_fail),
        .status     (cal_status)
    );

    psram_dps #(
        .CNTSEL (DPS_CNTL),
        .DIR_UP (DPS_DIRUP)
    ) dps (
        .scanclk    (scanclk),
        .rst_n      (rst_n),
        .req_tgl    (dps_req_tgl),
        .req_up     (dps_req_up),
        .done_tgl   (dps_done_tgl),
        .err        (dps_err),
        .phase_en   (dps_phase_en),
        .updn       (dps_updn),
        .cntsel     (pll_cntsel),
        .phase_done (pll_phase_done)
    );

    assign pll_phase_en = dps_phase_en;
    assign pll_updn     = dps_updn;

    // ======================================================================
    // clk_ref domain: latch one host request, publish one result
    // ======================================================================
    reg cd0 = 1'b0, cd1 = 1'b0;
    always @(posedge clk_ref) begin
        cd0 <= cal_done;
        cd1 <= cd0;
    end
    assign cal_ready = cd1;

    reg old_req = 1'b0;
    reg host_active = 1'b0;
    reg req_tgl = 1'b0;

    reg  [2:0] rs = 3'd0;
    reg        res_seen = 1'b0;
    reg [31:0] res_data = 32'd0;

    // bit[4]=write, bits[3:2]=access kind, bits[1:0]=byte wtbt
    reg [4:0] h_kind_sync = 5'd0;
    reg [24:0] h_addr_sync = 25'd0;
    reg [31:0] h_din_sync = 32'd0;

    // rs[1] leads rs[2] by one clk_ref cycle.  Latch the payload on rs[1]
    // so res_data is valid on the same edge that COMPLETE rises (rs[2]).
    wire res_pending = (rs[1] != res_seen);

    assign dout = res_data;

    // Match sdram_statemachine.vhdl exactly:
    //   COMPLETE = (reply xnor request-parity) and not REQUEST
    // It is level-high between transactions, goes low when the core pulses
    // REQUEST, and returns high only after the PSRAM result is in clk_ref.
    assign complete = (rs[2] == req_tgl) && !request;

    always @(posedge clk_ref) begin
        if (init) begin
            old_req       <= 1'b0;
            host_active   <= 1'b0;
            req_tgl       <= 1'b0;
            rs            <= 3'd0;
            res_seen      <= 1'b0;
            res_data      <= 32'd0;
            h_kind_sync   <= 5'd0;
            h_addr_sync   <= 25'd0;
            h_din_sync    <= 32'd0;
            reset_client_n<= 1'b0;
        end else begin
            old_req <= request;
            rs <= {rs[1:0], res_tgl};
            reset_client_n <= cal_ready;

            // The legacy core only pulses REQUEST while COMPLETE is high.
            // Latch the one outstanding access on the rising edge.
            if (!host_active && !old_req && request) begin
                // write wins if both strobes are asserted, matching the
                // legacy SDRAM state machine's priority encoder
                h_kind_sync <= {write_en,
                                 (byte_access ? 2'd0 : word_access ?
                                  (addr[0] ? 2'd2 : 2'd1) : 2'd3),
                                 (byte_access ? (addr[0] ? 2'b10 : 2'b00) : 2'b00)};
                h_addr_sync <= addr;
                h_din_sync  <= din;

                req_tgl     <= ~req_tgl;
                host_active <= 1'b1;
            end

            if (res_pending) begin
                res_data    <= res_data_128;
                res_seen    <= rs[1];
                host_active <= 1'b0;
            end
        end
    end

    // ======================================================================
    // clk domain: one-at-a-time two-op PSRAM scheduler
    // ======================================================================
    reg [2:0] rq = 3'd0;
    reg       req_seen = 1'b0;

    reg        op0_valid, op1_valid;
    reg        op0_we,   op1_we;
    reg        op0_chip, op1_chip;
    reg  [1:0] op0_wtbt, op1_wtbt;
    reg  [22:0] op0_addr, op1_addr;
    reg  [15:0] op0_din,  op1_din;

    reg        op_index = 1'b0;
    reg  [15:0] res0 = 16'd0, res1 = 16'd0;
    reg  [31:0] res_data_128 = 32'd0;
    reg         res_tgl = 1'b0;
    reg  [15:0] etmo = 16'd0;

    localparam [2:0] E_IDLE = 3'd0, E_RDY = 3'd1, E_LOW = 3'd2,
                     E_HIGH = 3'd3, E_FIN = 3'd4;
    reg [2:0] est = E_IDLE;

    wire host_req_128 = (rq[2] != req_seen);

    wire op_valid = op_index ? op1_valid : op0_valid;
    wire op_we    = op_index ? op1_we    : op0_we;
    wire op_chip  = op_index ? op1_chip  : op0_chip;
    wire [1:0] op_wtbt = op_index ? op1_wtbt : op0_wtbt;
    wire [22:0] op_addr = op_index ? op1_addr : op0_addr;
    wire [15:0] op_din  = op_index ? op1_din  : op0_din;
    wire op_ready = op_chip ? p2_ready : p1_ready;
    wire [15:0] op_dout = op_chip ? p2_dout : p1_dout;

    // addr[24] is the HPS window alias and is intentionally ignored.
    // Keep a 24-bit running address so a two-word access that starts at the
    // end of chip 1 continues in chip 2, exactly like the old linear SDRAM.
    wire [23:0] full_word = {h_addr_sync[23], h_addr_sync[22:1], 1'b0};
    wire [23:0] full_next_word = full_word + 24'd2;
    wire [22:0] base_word = full_word[22:0];
    wire [22:0] next_word = {full_next_word[22:1], 1'b0};
    wire        next_chip = full_next_word[23];

    always @(posedge clk) begin
        if (init || cal_busy) begin
            rq           <= 3'd0;
            req_seen     <= 1'b0;
            est          <= E_IDLE;
            op_index     <= 1'b0;
            op0_valid    <= 1'b0;
            op1_valid    <= 1'b0;
            op0_we       <= 1'b0;
            op1_we       <= 1'b0;
            op0_chip     <= 1'b0;
            op1_chip     <= 1'b0;
            op0_wtbt     <= 2'b00;
            op1_wtbt     <= 2'b00;
            op0_addr     <= 23'd0;
            op1_addr     <= 23'd0;
            op0_din      <= 16'd0;
            op1_din      <= 16'd0;
            res0         <= 16'd0;
            res1         <= 16'd0;
            res_data_128 <= 32'd0;
            res_tgl      <= 1'b0;
            etmo         <= 16'd0;
            p1_rd        <= 1'b0;
            p1_we        <= 1'b0;
            p2_rd        <= 1'b0;
            p2_we        <= 1'b0;
            p1_addr      <= 23'd0;
            p2_addr      <= 23'd0;
            p1_wtbt      <= 2'b00;
            p2_wtbt      <= 2'b00;
            p1_din       <= 16'd0;
            p2_din       <= 16'd0;
        end else begin
            rq <= {rq[1:0], req_tgl};

            p1_rd <= 1'b0;
            p1_we <= 1'b0;
            p2_rd <= 1'b0;
            p2_we <= 1'b0;

            case (est)
                E_IDLE: if (host_req_128) begin
                    req_seen <= rq[2];
                    op_index <= 1'b0;
                    etmo     <= 16'd0;

                    // h_* payloads are level-held until this handshake
                    // completes, so they are stable when rq[2] changes.
                    op0_we   <= h_kind_sync[4];
                    op0_chip <= h_addr_sync[23];
                    op0_addr <= base_word;
                    op1_chip <= next_chip;
                    op1_addr <= next_word;
                    op1_we   <= h_kind_sync[4];
                    op1_wtbt <= 2'b00;
                    op1_din  <= h_din_sync[31:16];

                    case (h_kind_sync[3:2])
                        2'd0: begin   // byte access
                            op0_valid <= 1'b1;
                            op1_valid <= 1'b0;
                            op0_wtbt  <= h_kind_sync[1:0];
                            op0_din   <= h_din_sync[7:0];
                        end
                        2'd1: begin   // aligned word
                            op0_valid <= 1'b1;
                            op1_valid <= 1'b0;
                            op0_wtbt  <= 2'b11;
                            op0_din   <= h_din_sync[15:0];
                        end
                        2'd2: begin   // misaligned word
                            // Legacy DQM duplicates din[7:0] into the high
                            // lane of the first word and writes din[15:8]
                            // into the low lane of the second word.
                            op0_valid <= 1'b1;
                            op1_valid <= 1'b1;
                            op0_wtbt  <= 2'b10;
                            op0_din   <= h_din_sync[7:0];
                            op1_wtbt  <= 2'b00;
                            op1_din   <= h_din_sync[15:8];
                        end
                        default: begin // longword
                            op0_valid <= 1'b1;
                            op1_valid <= 1'b1;
                            op0_wtbt  <= 2'b11;
                            op0_din   <= h_din_sync[15:0];
                            op1_wtbt  <= 2'b11;
                            op1_din   <= h_din_sync[31:16];
                        end
                    endcase

                    est <= E_RDY;
                end

                E_RDY: if (op_ready) begin
                    if (op_chip) begin
                        p2_addr <= op_addr;
                        p2_wtbt <= op_wtbt;
                        p2_din  <= op_din;
                        p2_rd   <= ~op_we;
                        p2_we   <= op_we;
                    end else begin
                        p1_addr <= op_addr;
                        p1_wtbt <= op_wtbt;
                        p1_din  <= op_din;
                        p1_rd   <= ~op_we;
                        p1_we   <= op_we;
                    end
                    etmo <= 16'd0;
                    est  <= E_LOW;
                end else if (etmo >= OP_TMO) begin
                    res_data_128 <= 32'hffffffff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_LOW: if (!op_ready) begin
                    etmo <= 16'd0;
                    est  <= E_HIGH;
                end else if (etmo >= OP_TMO) begin
                    res_data_128 <= 32'hffffffff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_HIGH: if (op_ready) begin
                    if (!op_index) res0 <= op_dout;
                    else           res1 <= op_dout;

                    if (op_index && op1_valid) begin
                        case (h_kind_sync[3:2])
                            2'd0: res_data_128 <= {16'h0000, 8'h00, op_dout[7:0]};
                            2'd1: res_data_128 <= {16'h0000, op_dout[15:0]};
                            2'd2: res_data_128 <= {16'h0000, op_dout[7:0], res0[7:0]};
                            default: res_data_128 <= {op_dout[15:0], res0[15:0]};
                        endcase
                        est <= E_FIN;
                    end else if (!op_index && op1_valid) begin
                        op_index <= 1'b1;
                        etmo     <= 16'd0;
                        est      <= E_RDY;
                    end else begin
                        case (h_kind_sync[3:2])
                            2'd0: res_data_128 <= {16'h0000, 8'h00, op_dout[7:0]};
                            2'd1: res_data_128 <= {16'h0000, op_dout[15:0]};
                            2'd2: res_data_128 <= {16'h0000, 8'h00, op_dout[7:0]};
                            default: res_data_128 <= {16'h0000, op_dout[15:0]};
                        endcase
                        est <= E_FIN;
                    end
                end else if (etmo >= OP_TMO) begin
                    res_data_128 <= 32'hffffffff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_FIN: begin
                    res_tgl      <= ~res_tgl;
                    op0_valid    <= 1'b0;
                    op1_valid    <= 1'b0;
                    op_index     <= 1'b0;
                    etmo         <= 16'd0;
                    est          <= E_IDLE;
                end
            endcase
        end
    end

endmodule
