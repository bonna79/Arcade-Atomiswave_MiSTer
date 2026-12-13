#!/bin/sh
# The biggest blocks of the design (synthesis: combinational ALUTs and registers per entity, down to 5 levels below
# the top), as one annotation: the fit can fail for room, and the reports cannot be downloaded through the API.
# usage: entity_usage.sh <seed>
f=$(ls output_files/*.map.rpt 2>/dev/null | head -1)
[ -n "$f" ] || { echo "::warning title=Seed $1 entity usage not found::no map report%0A$(ls output_files | tr "\n" " ")"; exit 0; }
awk '
{ sub(/\r$/, "") }
/^; Analysis & Synthesis Resource Utilization by Entity/ { on = 1; next }
on && rows && !/^[;+]/ { exit }
on && /^; / {
	n = split($0, c, ";")
	name = c[2]; lead = match(name, /\|/) - 1
	if (lead < 0 || lead > 14) next
	alut = c[3]; sub(/\(.*/, "", alut); gsub(/[ ,]/, "", alut)
	reg  = c[4]; sub(/\(.*/, "", reg);  gsub(/[ ,]/, "", reg)
	if (alut !~ /^[0-9.]+$/) next
	rows = 1
	gsub(/^ +| +$/, "", name)
	if (alut + 0 >= 500) printf "%7d ALUT %7d reg  %s%s\n", alut, reg, substr("                ", 1, lead), name
}' "$f" > output_files/entity_usage.txt
cat output_files/entity_usage.txt
msg=$(head -45 output_files/entity_usage.txt | awk '{printf "%s%%0A", $0}')
echo "::notice title=Seed $1 entity usage::${msg}"
# nothing found: say which reports there were and where the table's title appears
if [ ! -s output_files/entity_usage.txt ]; then
	m=$( (ls output_files/*.rpt; grep -n -A8 "^; Analysis & Synthesis Resource Utilization by Entity" "$f" | cut -c1-220) 2>&1 | awk '{printf "%s%%0A", $0}')
	echo "::warning title=Seed $1 entity usage not found::${m}"
fi
