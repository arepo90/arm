# What test/main leaves out of the comparison: applied to both outputs (see the Makefile header).
# Always: the e-ink frames (FRAME lines), and the help's '# word <...>' line (since 2026-11-28 fewer
# words act). Always: info's '# M<n> encoder angle ...' lines and the EEPROM's open angles' record
# (rig.c prints it on its own '@1024' line, out of the image's crc32), and '# buzz:' lines (since
# 2026-11-28; test/main builds src/main.c with BUZZ_DUTY 0).
# disp=1: '# display:' lines go to the end without their times (the frame schedule moved them).
# Always: the EMG pin in the `emg` reply ("(pin 14)" in the original, 38 since 2026-11-27), and
# '# M<n> calibration: <measured> of 16 points ...' (since 2026-11-27; the original has none).
# Always, the EMG detector (since 2026-11-28 two lines set by hand, the original's adaptive): its
# numbers in '# emg' lines and S lines (emg_env, emg_thr), the note after 'OK emg on', the P lines
# of the settings only one of them has, and in the EEPROM image the saved record's EMG settings
# (bytes 676..715) and its CRC (748..751). From time e for 0.1 s: the replies to
# 'set emg_relax' and 'set emg_clench' (P and OK set; the original's ERR set: unknown name).
# From time t on, servo m is the elbow's: its group and hall_follow in S lines become '-',
# '# hall: paused' and '# hall: following' lines are dropped, and so are the '# M<m> ' and
# '# M<m>:' lines until time u (no u: to the end).
$2 == "FRAME" { next }
$3 == "#" && $4 == "word" && $5 ~ /^</ { next }
$3 == "#" && $4 ~ /^M[0-9]$/ && $5 == "encoder" && $6 == "angle" { next }
$2 == "EEPROM" && $3 == "@1024" { next }
$3 == "#" && $4 == "buzz:" { next }
$3 == "#" && $4 == "emg" { sub(/\(pin [0-9]+\)/, "(pin -)"); sub(/: level [^;(]*/, ": -") }
$3 == "#" && $4 == "emg:" && $5 == "clench" { $0 = $1 " " $2 " # emg: clench" }
$3 == "OK" && $4 == "emg" && $5 == "on" { $0 = $1 " " $2 " OK emg on" }
$3 == "P" && $4 ~ /^emg_(ratio|min|rise|clench|relax)$/ { next }
e != "" && $1 + 0 >= e + 0 && $1 + 0 < e + 0.1 && ($3 == "OK" || $3 == "ERR") && ($4 == "set" || $4 == "set:") { next }
$3 == "S" { for (i = 7; i <= NF; ++i) if ($i ~ /^emg_(env|thr)=/) sub(/=.*/, "=-", $i) }
$2 == "EEPROM" && $3 == "crc32" { row = 0 }
$2 == "EEPROM" && $3 ~ /^[0-9A-F]+$/ {
  for (k = 0; k < 38; ++k) {
    a = 38 * row + k
    if ((a >= 676 && a < 716) || (a >= 748 && a < 752)) $3 = substr($3, 1, 2 * k) "--" substr($3, 2 * k + 3)
  }
  ++row
}
$3 == "#" && $4 ~ /^M[0-9]$/ && $5 == "calibration:" { next }
disp && $3 == "#" && $4 == "display:" { $1 = ""; display = display $0 "\n"; next }
t != "" && $1 + 0 >= t + 0 {
  if ($3 == "#" && $4 == "hall:" && ($5 == "paused" || $5 == "following")) next
  if ($3 == "#" && ($4 == "M" m || $4 == "M" m ":") && (u == "" || $1 + 0 < u + 0)) next
  if ($3 == "S") {
    for (i = 7; i <= NF; ++i) {
      if ($i ~ "^" m ",") $i = "-"
      else if ($i ~ /^hall_follow=/) $i = "hall_follow=-"
    }
  }
}
{ print }
END { printf "%s", display }
