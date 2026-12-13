/*
    jtag_mcu.v

    FPGA Companion link over the FPGA's own JTAG port (Gowin GW_JTAG, user instruction
    ER1 = 0x42). The PC takes the role of the FPGA Companion MCU: it drives the same byte
    interface that mcu_spi.v drives from the Companion's SPI (targets 0 sys, 1 hid, 2 osd,
    3 sdc), receives the reply bytes and sees the Companion interrupt line.

    Used on the Tang Nano 20K when the board is connected to a PC: the onboard BL616 then
    stays a USB-JTAG debugger and the Companion firmware never runs.

    ER1 is a stream of 16-bit symbols, LSB first; a scan must be a multiple of 16 bits.

      PC -> FPGA                                FPGA -> PC
      [7:0]   data                              [7:0]   reply byte of the last BYTE/ID op
      [11:8]  op: 1 BEGIN (= SPI select low)    [11:8]  count of BYTE/ID ops executed (mod 16)
              2 END   (= SPI select high)       [12]    Companion interrupt pending (int_n low)
              3 BYTE  (one SPI byte)            [13]    overrun (sticky, cleared by op 4)
              4 CLEAR (clear overrun)           [15:14] 2'b10
              15 ID   (reply = VERSION)
      [15:12] 4'h5, anything else is a NOP
              (all-zero symbols are NOPs and
              are used to poll)

    BYTE reproduces mcu_spi.v exactly: the first byte after BEGIN selects the target, the
    following bytes become one-clock strobes for it, `start` is high while the first data
    byte is processed, and the reply to byte k is the target's output before byte k is
    processed. A symbol is executed ~0.2 us after its last bit has arrived; its reply shows
    up in the output symbol two positions later (the count field tells the PC which op
    the reply byte belongs to).

    TCK / TDI handling as measured in jtag_hid.v: TCK on a BUFG, TDI sampled on the
    falling edge. The bit presented with shift edge k is taken at edge k+1, so the first
    shift edge of a scan carries no data and the last bit is taken on the Exit1-DR edge.
*/

module jtag_mcu (
  input            clk,          // clk_28m
  input            reset,

  // JTAG pads (placed on the dedicated TCK/TMS/TDI/TDO pins by the toolchain)
  input            tck_pad_i,
  input            tms_pad_i,
  input            tdi_pad_i,
  output           tdo_pad_o,

  input            int_n,        // Companion interrupt, low active (as sent to the MCU)

  // byte interface, same meaning as mcu_spi.v's outputs (valid while sel = 1)
  output reg       sel,          // a transaction from the PC is open
  output           sys_strobe,
  output           hid_strobe,
  output           osd_strobe,
  output           sdc_strobe,
  output           start,
  output reg [7:0] dout,
  input      [7:0] sys_din,
  input      [7:0] hid_din,
  input      [7:0] osd_din,
  input      [7:0] sdc_din
);

localparam [7:0] VERSION = 8'd2;

// clk-domain state (declared first, the TCK side reads ack_t)
reg [2:0] in_s = 3'b000;      // in_t synchroniser; not reset, see below
reg       ack_t = 1'b0;
reg [7:0] target;
reg [3:0] bcnt;               // bytes since BEGIN, saturating (mcu_spi's spi_in_cnt)
reg       strobe;
reg [7:0] reply;
reg [3:0] rcnt;
reg [1:0] int_s;

// ---------------------------------------------------------------- JTAG (TCK domain)
wire tck_raw, tck, tdi, shift, en1;
wire tdo;

GW_JTAG u_jtag (
  .tck_pad_i(tck_pad_i), .tms_pad_i(tms_pad_i), .tdi_pad_i(tdi_pad_i), .tdo_pad_o(tdo_pad_o),
  .tdo_er1_i(tdo), .tdo_er2_i(1'b0),
  .tck_o(tck_raw), .tdi_o(tdi),
  .test_logic_reset_o(), .run_test_idle_er1_o(), .run_test_idle_er2_o(),
  .shift_dr_capture_dr_o(shift), .pause_dr_o(), .update_dr_o(),
  .enable_er1_o(en1), .enable_er2_o()
);

BUFG u_tckbuf (.I(tck_raw), .O(tck));

reg        tdi_q   = 1'b0;
reg        started = 1'b0;    // first shift edge of the scan has passed
reg        tail    = 1'b0;    // last shift edge has passed, one more bit to take
reg [15:0] isr;               // incoming symbol
reg [3:0]  ibit    = 4'd0;
reg [15:0] in_sym;            // handed to the clk domain, stable while in_t != ack
reg        in_t    = 1'b0;
reg [1:0]  ack_s   = 2'b00;
reg        overrun = 1'b0;
reg        clr_seen = 1'b0;

reg [15:0] osr;               // outgoing symbol
reg [3:0]  ocnt    = 4'd0;
reg [13:0] st1, st2;          // reply/status from the clk domain, two-sample filtered

wire [13:0] st_clk;           // {0, irq, count, reply}
wire        sh   = en1 && shift;
wire        take = en1 && (shift ? started : tail);
wire [15:0] isr_next = { tdi_q, isr[15:1] };

assign tdo = osr[0];

always @(negedge tck) tdi_q <= tdi;

always @(posedge tck) begin
  ack_s <= { ack_s[0], ack_t };
  st1   <= st_clk;
  if (st1 == st_clk) st2 <= st1;

  // ---- input
  if (take) begin
    isr  <= isr_next;
    ibit <= ibit + 4'd1;
    if (ibit == 4'd15) begin
      if (in_t ^ ack_s[1]) overrun <= 1'b1;     // previous symbol not executed yet
      else begin
        in_sym <= isr_next;
        in_t   <= ~in_t;
      end
      if (isr_next[15:8] == 8'h54) overrun <= 1'b0;   // CLEAR
    end
  end
  if (sh) started <= 1'b1;
  if (sh) tail <= 1'b1;
  else if (en1 && tail) tail <= 1'b0;
  if (!sh && !(en1 && tail)) begin
    started <= 1'b0;
    ibit    <= 4'd0;          // a partial symbol is discarded
  end

  // ---- output
  if (sh) begin
    ocnt <= ocnt + 4'd1;
    if (ocnt == 4'd15) osr <= { 2'b10, overrun, st2[12:0] };
    else               osr <= { 1'b0, osr[15:1] };
  end else begin
    ocnt <= 4'd0;
    osr  <= { 2'b10, overrun, st2[12:0] };
  end
end

// ---------------------------------------------------------------- executor (clk domain)

wire [3:0] op    = in_sym[11:8];
wire       is_op = in_sym[15:12] == 4'h5;

wire [7:0] in_byte = (target == 8'd0) ? sys_din :
                     (target == 8'd1) ? hid_din :
                     (target == 8'd2) ? osd_din :
                     (target == 8'd3) ? sdc_din : 8'h00;

assign sys_strobe = strobe && target == 8'd0;
assign hid_strobe = strobe && target == 8'd1;
assign osd_strobe = strobe && target == 8'd2;
assign sdc_strobe = strobe && target == 8'd3;
assign start      = sel && bcnt == 4'd2;

assign st_clk = { 1'b0, ~int_s[1], rcnt, reply };

always @(posedge clk) begin
  in_s <= { in_s[1:0], in_t };
  if (reset) begin
    ack_t  <= in_s[2];        // drop whatever arrived during reset, never replay it
    sel    <= 1'b0;
    strobe <= 1'b0;
    bcnt   <= 4'd0;
    rcnt   <= 4'd0;
    reply  <= 8'h00;
    target <= 8'hff;
    int_s  <= 2'b11;
  end else begin
    int_s  <= { int_s[0], int_n };
    strobe <= 1'b0;

    if (in_s[2] ^ ack_t) begin           // new symbol (in_sym settled for 2+ clocks)
      ack_t <= ~ack_t;
      if (is_op) begin
        case (op)
          4'd1: begin sel <= 1'b1; bcnt <= 4'd0; end
          4'd2: begin sel <= 1'b0; bcnt <= 4'd0; end
          4'd3: begin
            reply <= in_byte;
            rcnt  <= rcnt + 4'd1;
            if (sel) begin
              if (bcnt == 4'd0) target <= in_sym[7:0];
              else begin
                strobe <= 1'b1;
                dout   <= in_sym[7:0];
              end
              if (bcnt != 4'd15) bcnt <= bcnt + 4'd1;
            end
          end
          4'd15: begin
            reply <= VERSION;
            rcnt  <= rcnt + 4'd1;
          end
          default: ;
        endcase
      end
    end
  end
end

endmodule
