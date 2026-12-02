#!/usr/bin/env bash
# full_field.sh OUTDIR ZMIN ZMAX [FRAMES] : Full-field HD over USB in Revo's start order
set -e
export MSYS_NO_PATHCONV=1
P=${USB_PROBE:?set USB_PROBE to the built usb_probe.exe}; R="> /dev/rk_preisp"
OUT=$1; ZMIN=$2; ZMAX=$3; N=${4:-50}
cgi() { echo "cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='$1' ./zx_cmd.cgi > /tmp/q.txt 2>&1"; }
for q in "close_stream_all" "cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4" "cam_type=mipi&set_depth_output_fmt=3"; do
  $P cmd "$(cgi "$q")" --read /tmp/q.txt --wait-ms 1500 > /dev/null; done
sleep 2
rm -rf "$OUT"
$P stream --type 17 --frames $N --every 1 --out "$OUT" \
 --send "1:cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='cam_type=mipi&set_trigger_mode=0' ./zx_cmd.cgi > /tmp/q.txt" \
 --send "3:echo s 0x488 0 $R" --send "4:echo s 0xb11 11000 $R" --send "5:echo s 0x911 3000 $R" \
 --send "6:echo s 0x903 0x10 $R" --send "7:echo s 0xb07 0 $R" --send "8:echo s 0x910 7000 $R" \
 --send "9:echo s 0x707 $ZMIN $ZMAX $R" --send "10:echo s 0x705 10 $R" \
 --send "12:echo s 0xb03 0 $R" --send "13:echo s 0xb04 1 $R" 2>&1 | grep -E "rate|first|stall|error"
$P cmd "echo s 0xb04 0 $R" > /dev/null
