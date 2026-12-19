# Atomiswave live monitor

The core sends one text line per field on the MiSTer's internal serial port (HPS UART, `/dev/ttyS1`, 115200 8N1);
`rtl/aw_mon.sv` documents the fields. `Atomiswave Monitor.command` (macOS, double-click) logs in to the MiSTer with
ssh, reads that port and prints a summary every second (pictures per second, renderer busy, heaviest picture in % of
a field, geometry time, late drawings, CPU clock, the slow side), saving raw lines and summaries on the Desktop.

On the MiSTer: network on, ssh login `root` (password `1` unless changed), UART mode None. Without the Mac:
`stty -F /dev/ttyS1 115200 raw -echo; cat /dev/ttyS1` in an ssh session shows the raw lines.
