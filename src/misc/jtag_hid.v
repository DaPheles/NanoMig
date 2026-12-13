/*
    jtag_hid.v

    HID input over the FPGA's own JTAG port (Gowin GW_JTAG, user instruction ER1 = 0x42).

    Lets a PC send keyboard, mouse and joystick events through the board's USB-JTAG
    debugger when no USB device can be attached to the FPGA Companion. The bridge replays
    exactly the byte messages the Companion sends to target 1 (HID) over SPI, so hid.v,
    the Amiga keymap and the joystick routing are reused unchanged.

    ER1 data register, 64 bit, LSB first:

      PC -> FPGA (on Update-DR)                 FPGA -> PC (shifted out during the same scan)
      [7:0]   magic 8'h5A                       [7:0]   magic 8'hA5
      [11:8]  seq                               [8]     busy (previous frame not yet injected)
      [14:12] len, 1..6 bytes                   [9]     dropped (a frame arrived while busy)
      [15]    0                                 [13:10] seq of the last accepted frame
      [63:16] bytes b0..b5, b0 = HID command    [15:14] version (1)
                                                [63:16] don't care

    Frames without magic (e.g. pure status polls with all zeros) are ignored.

    Measured GW_JTAG behaviour on the GW2AR-18 (see github.com/DaPheles/nanomig-jtag-remote, docs/PLAN.md):
      - shift_dr_capture_dr_o is high in Shift-DR only (no capture pulse)
      - TDO is registered inside the primitive, so tdo_er1_i is driven combinationally
      - TDI from the BL616 debugger must be sampled on the falling TCK edge (see below)

    TCK is put on a global clock buffer (BUFG) and constrained there (tang/nano20k/jtag_hid.sdc).

    Resource budget: the nano20k AGA core is at 99 % logic. Only the low 16 bits of the
    shift register get a load mux; the frame buffer and the upper shift bits are plain
    enable flip-flops.
*/

module jtag_hid (
  input            clk,          // clk_28m
  input            reset,

  // JTAG pads (placed on the dedicated TCK/TMS/TDI/TDO pins by the toolchain)
  input            tck_pad_i,
  input            tms_pad_i,
  input            tdi_pad_i,
  output           tdo_pad_o,

  input            spi_io_ss,    // Companion SPI select, high = idle

  // replacement byte stream for hid.v (valid while active)
  output           active,
  output           strobe,
  output           start,
  output [7:0]     data
);

localparam [1:0] VERSION = 2'd1;

// ---------------------------------------------------------------- JTAG (TCK domain)
wire tck_raw, tck, tdi, shift, update, en1;
wire tdo;

GW_JTAG u_jtag (
  .tck_pad_i(tck_pad_i), .tms_pad_i(tms_pad_i), .tdi_pad_i(tdi_pad_i), .tdo_pad_o(tdo_pad_o),
  .tdo_er1_i(tdo), .tdo_er2_i(1'b0),
  .tck_o(tck_raw), .tdi_o(tdi),
  .test_logic_reset_o(), .run_test_idle_er1_o(), .run_test_idle_er2_o(),
  .shift_dr_capture_dr_o(shift), .pause_dr_o(), .update_dr_o(update),
  .enable_er1_o(en1), .enable_er2_o()
);

// TCK must run on a global clock net: on general routing the 64-bit shift chain
// races (hold violations) in the 96 %-full AGA design - measured: data smeared
// into runs of ones. jtag_hid.sdc constrains this buffer's output.
BUFG u_tckbuf (.I(tck_raw), .O(tck));

reg [63:0] sr;
reg        dirty = 1'b0;      // shifted since the last Update-DR
reg        upd_d = 1'b0;

reg [47:0] buf_data;          // frame buffer, stable while req != ack
reg [2:0]  buf_len;
reg [3:0]  last_seq = 4'd0;
reg        dropped = 1'b0;
reg        req_t = 1'b0;      // toggles when a new frame is in buf_*
reg [1:0]  ack_s = 2'b00;     // ack_t synchronised into TCK domain
reg        ack_t = 1'b0;      // (clk domain) toggles when the frame has been injected

wire busy_t = req_t ^ ack_s[1];
wire frame_ok = (sr[7:0] == 8'h5A) && (sr[14:12] != 3'd0) && (sr[14:12] <= 3'd6);

assign tdo = sr[0];

// TDI is sampled on the FALLING edge and shifted in on the next rising edge.
// Measured: inside the 96 %-full AGA core, sampling tdi_o on the rising edge
// turned 1->0 transitions into ones (x | x<<1) at any TCK rate, i.e. the BL616
// emulation changes TDI together with the rising TCK edge and the long tdi route
// loses the race. Half a period later TDI is stable. Consequence: the first
// shift inserts a stale bit (it falls off the end) and the last data bit is
// inserted by one extra shift on the Exit1-DR edge, before Update-DR commits.
reg tdi_q = 1'b0;
reg tail  = 1'b0;             // one more shift pending (Exit1-DR edge)
always @(negedge tck) tdi_q <= tdi;

always @(posedge tck) begin
  ack_s <= { ack_s[0], ack_t };
  upd_d <= update;

  if (en1 && shift) begin
    sr <= { tdi_q, sr[63:1] };
    dirty <= 1'b1;
    tail <= 1'b1;
  end else if (en1 && tail) begin
    sr <= { tdi_q, sr[63:1] };
    tail <= 1'b0;
  end else if (en1 && update && !upd_d) begin
    dirty <= 1'b0;
    if (dirty && frame_ok) begin
      if (busy_t)
        dropped <= 1'b1;
      else begin
        buf_data <= sr[63:16];
        buf_len  <= sr[14:12];
        last_seq <= sr[11:8];
        req_t    <= ~req_t;
      end
    end
  end else if (!dirty)
    sr[15:0] <= { VERSION, last_seq, dropped, busy_t, 8'hA5 };
end

// ---------------------------------------------------------------- injector (clk domain)
reg [2:0] req_s;              // req_t synchroniser (+1 stage to let buf_* settle)
reg [2:0] ss_s;               // SPI select synchroniser
reg       inj;                // injecting a frame
reg [2:0] idx;                // byte index 0..len-1
reg [3:0] gap;                // 16 clocks between bytes (hid.v / 7 MHz receiver)

wire pending = req_s[2] ^ ack_t;
wire spi_idle = &ss_s;

assign active = inj;
assign start  = (idx == 3'd0);
assign strobe = inj && (gap == 4'd0);
assign data   = buf_data[{idx, 3'b000} +: 8];

always @(posedge clk) begin
  if (reset) begin
    req_s <= 3'b000;
    ss_s  <= 3'b000;
    ack_t <= 1'b0;
    inj   <= 1'b0;
  end else begin
    req_s <= { req_s[1:0], req_t };
    ss_s  <= { ss_s[1:0], spi_io_ss };

    if (!inj) begin
      idx <= 3'd0;
      gap <= 4'd1;            // first strobe one clock after taking the bus
      if (pending && spi_idle) inj <= 1'b1;
    end else if (!spi_idle) begin
      inj <= 1'b0;            // Companion SPI has priority: abort, retry the whole frame later
    end else begin
      gap <= gap - 4'd1;
      if (gap == 4'd0) begin
        if (idx == buf_len - 3'd1) begin
          inj   <= 1'b0;
          ack_t <= ~ack_t;    // frame consumed
        end
        idx <= idx + 3'd1;
      end
    end
  end
end

endmodule
