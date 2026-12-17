#!/bin/sh
# The biggest blocks of the design as one annotation (the reports cannot be downloaded through the API): from the
# fitter, ALMs needed, registers, M10K blocks and DSP blocks per entity, down to 6 levels below the top; without a
# fit report, the synthesis' combinational ALUTs and registers.
# usage: entity_usage.sh <seed>
f=$(ls output_files/*.fit.rpt 2>/dev/null | head -1)
if [ -n "$f" ] && grep -q "Fitter Resource Utilization by Entity" "$f"; then
awk '
/; Fitter Resource Utilization by Entity/ { on = 1; next }
on && /^\+[-+]+$/ { bar++; if (bar == 3) exit; next }
on && /^; / {
	n = split($0, c, ";")
	if (!hdr) {
		for (i = 2; i <= n; i++) {
			h = c[i]; gsub(/^ +| +$/, "", h)
			if (h ~ /^ALMs needed/) ca = i
			if (h ~ /^Dedicated Logic Registers/) cr = i
			if (h ~ /^M10Ks/) cm = i
			if (h ~ /^DSP Blocks/) cd = i
		}
		hdr = 1; next
	}
	name = c[2]; lead = match(name, /\|/) - 1
	if (lead < 0 || lead > 19) next
	alm = c[ca]; sub(/ *\(.*/, "", alm); gsub(/ /, "", alm)
	reg = c[cr]; sub(/ *\(.*/, "", reg); gsub(/ /, "", reg)
	m10 = cm ? c[cm] : 0; sub(/ *\(.*/, "", m10); gsub(/ /, "", m10)
	dsp = cd ? c[cd] : 0; sub(/ *\(.*/, "", dsp); gsub(/ /, "", dsp)
	gsub(/^ +| +$/, "", name); sub(/ \(.*$/, "", name)
	if (alm + 0 >= 300 || m10 + 0 >= 20) printf "%7.0f ALM %6d reg %4d M10K %3d DSP  %s%s\n", alm, reg, m10, dsp, substr("            ", 1, lead), name
}' "$f" > output_files/entity_usage.txt
else
f=$(ls output_files/*.map.rpt 2>/dev/null | head -1)
[ -n "$f" ] || exit 0
awk '
/Analysis & Synthesis Resource Utilization by Entity/ { on = 1; next }
on && /^\+[-+]+$/ { bar++; if (bar == 3) exit; next }
on && /^; / {
	n = split($0, c, ";")
	name = c[2]; lead = match(name, /\|/) - 1
	if (lead < 0 || lead > 14) next
	alut = c[3]; sub(/ *\(.*/, "", alut); gsub(/ /, "", alut)
	reg  = c[4]; sub(/ *\(.*/, "", reg);  gsub(/ /, "", reg)
	gsub(/^ +| +$/, "", name)
	if (alut + 0 >= 500) printf "%7d ALUT %7d reg  %s%s\n", alut, reg, substr("        ", 1, lead), name
}' "$f" > output_files/entity_usage.txt
fi
cat output_files/entity_usage.txt
msg=$(head -80 output_files/entity_usage.txt | awk '{printf "%s%%0A", $0}')
echo "::notice title=Seed $1 entity usage::${msg}"
