// JTAG Companion bridge (misc/jtag_mcu.v): TCK from the USB-JTAG debugger, <= 6 MHz.
// The clock is defined on the global buffer output that actually clocks the
// bridge flip-flops (the GW_JTAG hard block hides the path from the tck pad),
// so setup and hold are analysed and fixed by the router.
create_clock -name jtag_tck -period 100 -waveform {0 50} [get_pins {jtag_mcu/u_tckbuf/O}] -add

// TCK and the system clocks are asynchronous. Crossings use toggle handshakes
// (in_t/ack_t toggle, 3 FF synchroniser; status two-sample filtered); in_sym is stable while pending.
set_clock_groups -asynchronous -group [get_clocks {jtag_tck}] -group [get_clocks {clk28 clk85 clk_mem clk_osc}]
