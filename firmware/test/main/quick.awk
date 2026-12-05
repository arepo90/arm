# Checks the power-up from the encoder angles (make quick: RIG_VARIANT=Q, then R and S from Q's saved
# settings; rig.c) and prints what it found. Fails (exit 1) unless:
#   Q: the homeall at power-up finishes, keeps M1's and M3's open angles (M2 doesn't home: the rig's
#      object), info shows them, and save writes their record (magic "OPEN" at EEPROM 1024);
#   R: with the fingers part-closed at power-up (40, 20, 60 deg), quick start puts M1 at 40.0 deg and
#      M3 at 57.7 deg from open (60 less where Q's homeall started), opens both, and M2 (no open angle)
#      takes here as open;
#   R also: its supply at 7.3 V says "charge it" once (0 %: below the nominal 7.4 V; the smoothed
#      volts it prints still rising from the first frame's); S (12.1 V) never;
#   S: as R, M3's encoder 1500 counts off: M3 isn't started (torque off, check hand), M1 still is;
#   each power-up buzzes "the hand is up" once (R and S once the fingers have opened, Q after its
#      homeall), and R "low battery" once after its warning;
#   no ' ! ' line.
function fail(why) { print "FAIL: " why; failed = 1 }
function abs(v) { return v < 0 ? -v : v }
FNR == 1 { run = FILENAME; sub(/.*quick_/, "", run); sub(/\.txt$/, "", run) }
$2 == "!" { fail(run ": rig: " $0) }
{ text = $0; sub(/^ *[0-9.]+ [A-Z!@]+ /, "", text) }

run == "q" && text == "# homeall: done" { q_done = 1 }
run == "q" && $1 + 0 >= 30.3 && text ~ /^# M[13] encoder angle [0-9]+, open angle [0-9]+: / { q_angles++ }
run == "q" && $2 == "EEPROM" && $3 == "@1024" && substr($4, 1, 8) == "4E45504F" { q_record = 1 }

function quick_at(text,   v) { v = text; sub(/.*quick start: /, "", v); sub(/ deg from open.*/, "", v); return v + 0 }
(run == "r" || run == "s") && text ~ /^# M1: quick start: .* deg from open by the encoder.*opening; ready$/ {
  if (abs(quick_at(text) - 40.0) > 0.5) fail(run ": M1 at " quick_at(text) ", not 40.0"); else m1_ok[run] = 1
}
run == "r" && text ~ /^# M3: quick start: .* deg from open by the encoder.*opening; ready$/ {
  if (abs(quick_at(text) - 57.7) > 0.5) fail("r: M3 at " quick_at(text) ", not 57.7"); else r_m3 = 1
}
run == "r" && text ~ /^# M2: quick start: here is open \(no open angle saved/ { r_m2 = 1 }
run == "s" && text ~ /^# M3: quick start: the encoder puts it .* outside .*: not started/ { s_m3 = 1 }
text == "# buzz: the hand is up" { up[run]++; if (run != "q" && opened_at[run] == "") fail(run ": buzzed before the fingers opened") }
text ~ /^# M[13] open$/ { opened_at[run] = $1 }
text == "# buzz: low battery" { low_buzz[run]++; if (!charge[run]) fail(run ": low battery buzz before the warning") }
text ~ /^# battery: / { charge[run]++; if (run == "r" && text !~ /^# battery: 7\.[0-3] V, 0 % \(below the nominal 7\.4 V\): charge it$/) fail("r: " text) }
# The S lines at 3 s: R's M1 and M3 open (mode 2, within 1 deg of 0); S's M3 idle, its check bit set.
$3 == "S" && $4 == 3000 {
  for (i = 1; i <= 3; ++i) { split($(6 + i), g, ","); mode[i] = g[3]; deg[i] = g[5] / 100; link[i] = g[2] }
  if (run == "r" && (mode[1] != 2 || mode[3] != 2 || abs(deg[1]) > 1 || abs(deg[3]) > 1)) fail("r: not open at 3 s: " $0)
  else if (run == "r") r_open = 1
  if (run == "s" && (link[3] != 1 || $NF != "check=4" || mode[1] != 2)) fail("s: at 3 s: " $0)
  else if (run == "s") s_line = 1
}

END {
  if (!q_done) fail("q: no '# homeall: done'")
  if (q_angles != 2) fail("q: info showed " q_angles " open angles, not 2 (M1, M3)")
  if (!q_record) fail("q: no open angles' record at EEPROM 1024")
  if (!m1_ok["r"] || !m1_ok["s"]) fail("M1 didn't quick-start from the encoder in r and s")
  if (!r_m3) fail("r: M3 didn't quick-start from the encoder")
  if (!r_m2) fail("r: M2 didn't take here as open")
  if (!r_open) fail("r: no S line at 3 s")
  if (!s_m3) fail("s: M3 wasn't refused")
  if (!s_line) fail("s: no S line at 3 s")
  if (up["q"] != 1 || up["r"] != 1 || up["s"] != 1) fail("start-up buzzes: q " up["q"] + 0 ", r " up["r"] + 0 ", s " up["s"] + 0 ", not 1 each")
  if (low_buzz["r"] != 1 || low_buzz["s"] || low_buzz["q"]) fail("low battery buzzes: r " low_buzz["r"] + 0 ", s " low_buzz["s"] + 0 ", q " low_buzz["q"] + 0)
  if (charge["r"] != 1 || charge["s"] || charge["q"]) fail("battery warnings: r " charge["r"] + 0 ", s " charge["s"] + 0 ", q " charge["q"] + 0 ", not 1, 0, 0")
  if (!failed) print "ok: quick start from the encoder: M1 40.0, M3 57.7 deg, opened; M2 without an open angle as before; " \
    "a slipped M3 refused; the battery at 7.3 V warned once; buzzes: start-up 3, low battery 1"
  exit failed
}
