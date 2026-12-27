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
  mhz[4] = "73.5"; mhz[5] = "104"; mhz[6] = "113.6"; mhz[7] = "125"    # the 125 MHz trial build
  k = split("8C04328 8C04329 8C0432A 8C0432B 8C0432C 8C0432D 8C0432E 8C0432F 8C04330 8C04331 8C04332 8C04333 8C04B64 8C04B65 8C04B66 8C04B67 8C04B68 8C04B69 8C04B6A 8C04B6B 8C04B6C 8C04B6D 8C04B6E 8C04B6F 8C04B74 8C04B75 8C04B76 8C04B77 8C04F40 8C04F41 8C04F42 8C04F43 8C02238 8C02239 8C0223A 8C0223B 8C05B38 8C05B39 8C05B3A 8C05B3B 8C05B3C 8C05B3D 8C05B3E 8C05B3F", m6, " ")
  for (i = 1; i <= k; i++) ms6[m6[i]] = 1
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
  pc = $9; n++; w = int(hex(pc) / 32); cnt[w]++; if (substr(pc, 1, 7) in ms6) mw++
  if (n >= 60) {
    cmd = "date +%H:%M:%S"; cmd | getline now; close(cmd)
    rb = 100 * srend / (n * F); hv = 100 * hrc / F; gb = 100 * sbld / (n * F); st = nrst ? 100 * srst / (nrst * F) : -1
    side = "-"
    # the renderer is the slow side only when a picture took it more than a field; a drawing that runs into the blank
    # because the CPU started it late (start column) is that of the CPU (board log 2026-12-19: Dolphin Blue)
    # nor is the CPU when it waits: the game itself keeps to 30 pictures a second there. It stood in one small loop at
    # 6 of 10 blanks or more (board log 2026-12-27: Hokuto no Ken, opening and between the rounds), or in the
    # main loop of Metal Slug 6, which waits for two blanks a picture
    top = 0; for (w in cnt) { c = cnt[w]; if ((w + 1) in cnt) c += cnt[w + 1]; if (c > top) top = c }
    if (pics < 57) side = (hv > 100) ? "RENDER" : (pics >= 28 && pics <= 32 && (top >= 0.6 * n || mw >= 0.35 * n)) ? "game 30" : "CPU"
    split("", cnt); mw = 0
    line = sprintf("%s  %5d   %6.1f%%     %6.1f%%   %6.1f%%  %4d  %4.0f%%  %6s MHz  %-8s  %s", now, pics, rb, hv, gb, lates, st, mhz[int(ck / 2) % 8], side, pc)
    if (lost) line = line sprintf("  (%d lines lost)", lost)
    print line; print "# " line >> LOG; fflush(LOG); fflush()
    n = 0; pics = 0; lates = 0; srend = 0; sbld = 0; hrc = 0; srst = 0; nrst = 0; lost = 0 }
}'
echo
echo "Disconnected. The log is on the Desktop: $LOG"
read -r -p "Press Enter to close."
