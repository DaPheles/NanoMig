set config "amiga"
set board "tang_nano20k_aga_jtagmcu"
set xml_enable [list "KICKSWITCH" "FASTMEM_5_5MB" "IDE" "TG68K" "AGA" "CACHE" "TURBO" "TG68K_MENU_NO_010" "HDMI" "DB9A" "DB9B" "MIDI" "JTAG_MCU" "TURBO_DATA"]
cd ..
source ./scripts/update_xml.tcl
