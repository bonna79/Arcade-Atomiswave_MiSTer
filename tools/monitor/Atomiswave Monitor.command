#!/bin/bash
# Atomiswave live monitor for the Mac (double-click it). It connects to the MiSTer over the network (ssh, the
# Mac's own), reads the core's monitor line (one a field, rtl/aw_mon.sv) from the MiSTer's internal serial port and
# shows once a second: pictures per second, the renderer's load, the CPU's, and which side made a picture late.
# Everything is also saved on the Desktop (Atomiswave-<date>.log) to upload for analysis.
# MiSTer: the Atomiswave core with the monitor, network on, ssh login root (password 1 unless changed).
CONF="$HOME/.atomiswave_monitor"
[ -f "$CONF" ] && . "$CONF"
clear
echo "== Atomiswave Monitor =="
if [ -z "$MISTER_IP" ] || [ "$1" = "-ip" ]; then
  read -r -p "IP address of the MiSTer (e.g. 192.168.1.50): " MISTER_IP
  echo "MISTER_IP=$MISTER_IP" > "$CONF"
fi
LOG="$HOME/Desktop/Atomiswave-$(date +%Y%m%d-%H%M%S).log"
echo "MiSTer: $MISTER_IP   (to change it: delete $CONF)"
echo "Log: $LOG"
echo "Password asked by the MiSTer: 1 (default). Ctrl+C to stop."
echo
echo "# Atomiswave Monitor $(date) MiSTer $MISTER_IP" > "$LOG"
ssh -o StrictHostKeyChecking=accept-new -o ServerAliveInterval=5 "root@$MISTER_IP" \
  'stty -F /dev/ttyS1 115200 raw -echo -ixon -ixoff cs8 -cstopb -parenb 2>/dev/null; exec cat /dev/ttyS1' |
LC_ALL=C awk -v LOG="$LOG" '
function hex(s,   i, v, c) { v = 0; s = toupper(s)
  for (i = 1; i <= length(s); i++) { c = index("0123456789ABCDEF", substr(s, i, 1)); if (c == 0) return -1; v = v * 16 + c - 1 }
  return v }
BEGIN { F = 1351350; n = 0; mhz[0] = "73.6"; mhz[1] = "90"; mhz[2] = "101"; mhz[3] = "115.7"
  mhz[4] = "76.5"; mhz[5] = "108.3"; mhz[6] = "118.2"; mhz[7] = "130"    # the 130 MHz trial build
  print "time      pics/s  render busy  heaviest  geometry  late  start  CPU clock  slow side   PC" }
{ sub(/\r$/, "") }
$1 != "AW" || NF != 11 { next }
{
  print $0 >> LOG; fflush(LOG)
  seq = hex($2); pic = hex($3); lat = hex($4); rclk = hex($5); rend = hex($6); bld = hex($7); rst = hex($8); ck = hex($11)
  if (havelast) { d = (pic - lastpic + 256) % 256; pics += d; dl = (lat - lastlat + 256) % 256; lates += dl
    gap = (seq - lastseq + 256) % 256; if (gap != 1) lost += gap - 1 }
  havelast = 1; lastpic = pic; lastlat = lat; lastseq = seq
  srend += rend; sbld += bld; if (rclk > hrc) hrc = rclk
  if (rst != 16777215) { srst += rst; nrst++ }
  pc = $9; n++
  if (n >= 60) {
    cmd = "date +%H:%M:%S"; cmd | getline now; close(cmd)
    rb = 100 * srend / (n * F); hv = 100 * hrc / F; gb = 100 * sbld / (n * F); st = nrst ? 100 * srst / (nrst * F) : -1
    side = "-"
    # the renderer is the slow side only when a picture took it more than a field; a drawing that runs into the blank
    # because the CPU started it late (start column) is that of the CPU (board log 2026-12-19: Dolphin Blue)
    if (pics < 57) side = (hv > 100) ? "RENDER" : "CPU"
    line = sprintf("%s  %5d   %6.1f%%     %6.1f%%   %6.1f%%  %4d  %4.0f%%  %6s MHz  %-8s  %s", now, pics, rb, hv, gb, lates, st, mhz[int(ck / 2) % 8], side, pc)
    if (lost) line = line sprintf("  (%d lines lost)", lost)
    print line; print "# " line >> LOG; fflush(LOG); fflush()
    n = 0; pics = 0; lates = 0; srend = 0; sbld = 0; hrc = 0; srst = 0; nrst = 0; lost = 0 }
}'
echo
echo "Disconnected. The log is on the Desktop: $LOG"
read -r -p "Press Enter to close."
