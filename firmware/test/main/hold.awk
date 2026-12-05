# Checks the hold session (make hold: RIG_VARIANT=H, rig.c's script_h and voice_h) and prints what it
# found. Fails (exit 1) unless, with M1..M3's closed limits 90, 85, 80 deg:
#   a voice "hold" (no wake word) while the fingers follow the arm toward half bend freezes their
#   targets where they are while the arm bends fully and straightens again, and a second hold
#   changes nothing; an open ends it and the elbow follows again; a voice "stop" freezes the
#   targets the same way until a close,
#   after which the elbow (fully bent) follows again; a hold while the voice's grab is closing stops
#   it part way and the elbow doesn't take it, bent or not; "point" sends M1 and M3 to their limits
#   and leaves M2; release, rest, one and zero have no action; a USB stop keeps the elbow out too;
#   `hall` says held; no ' ! ' line.
function fail(why) { print "FAIL: " why; failed = 1 }
function abs(v) { return v < 0 ? -v : v }
function in_(a, b) { return $1 + 0 >= a && $1 + 0 < b }
# The S line's targets (ref, deg) against want1..3 (-1: anything), within tol.
function refs_are(w1, w2, w3, tol, what,   i, w) {
  w[1] = w1; w[2] = w2; w[3] = w3
  for (i = 1; i <= 3; ++i) if (w[i] >= 0 && abs(ref[i] - w[i]) > tol) { fail(what " at " $1 ": M" i " target " ref[i] ", not " w[i]); return }
}

$2 == "!" { fail("rig: " $0) }
{ text = $0; sub(/^ *[0-9.]+ [A-Z!]+ /, "", text) }
$2 == "USB" && $3 == "S" { for (i = 1; i <= 3; ++i) { split($(6 + i), g, ","); ref[i] = g[6] / 100 } }

# Hold (voice, ~1.45 s) while the fingers close toward half bend (1.0 s), the arm to 100 % at 1.6 s
# and to 0 at 3.0 s, hold again at 3.5 s.
text ~ /^# hall: paused \(voice took over\); the hand stays until another command/ && in_(1.4, 1.6) { held_voice = 1 }
text == "# usb: hold" && in_(3.5, 3.6) { held_again = 1 }
$3 == "S" && in_(1.5, 1.6) { for (i = 1; i <= 3; ++i) half_ref[i] = ref[i] }
$3 == "S" && in_(1.6, 4.0) { refs_are(half_ref[1], half_ref[2], half_ref[3], 0.05, "held"); n_half++ }
text ~ /^# hall: following/ && in_(1.4, 4.0) { fail("the elbow took the hand while held: " $0) }
text ~ /^# hall on: .*held until another command$/ { held_says++ }
# The open at 4.0 s ends it: following again straight.
text == "# hall: following the elbow (0 %)" && in_(4.0, 6.0) { follows_after_open = 1 }

# Voice stop (~8.0 s) while following toward 90 %: the targets freeze; the arm to 0 and 100 %.
text ~ /^# hall: paused \(voice took over\); the hand stays until another command/ && in_(8.0, 8.2) { stopped = 1 }
$3 == "S" && in_(8.1, 8.2) { for (i = 1; i <= 3; ++i) stop_ref[i] = ref[i] }
$3 == "S" && in_(8.2, 10.0) { refs_are(stop_ref[1], stop_ref[2], stop_ref[3], 0.05, "stopped"); n_stop++ }
text ~ /^# hall: following/ && in_(8.0, 10.0) { fail("the elbow took the hand after stop: " $0) }
# The close at 10 s ends it: following again fully bent.
text == "# hall: following the elbow (100 %)" && in_(10.0, 13.0) { follows_after_close = 1 }

# Hold at 16.0 s while the voice's grab (15.2 s) closes; the arm to 100 % at 16.1 s, 50 % at 17 s.
$3 == "S" && in_(16.1, 16.2) { for (i = 1; i <= 3; ++i) mid_ref[i] = ref[i] }
$3 == "S" && in_(16.2, 17.5) { refs_are(mid_ref[1], mid_ref[2], mid_ref[3], 0.05, "held mid-close"); n_mid++ }
text ~ /^# hall: following/ && $1 + 0 >= 15.0 { fail("the elbow took the hand after 15 s: " $0) }

# Point at 17.5 s: M1, M3 to their limits, M2 stays.
text == "# usb: point -> M1 90.0 deg M3 80.0 deg" { pointed = 1 }
$3 == "S" && in_(19.3, 19.5) { refs_are(90, mid_ref[2], 80, 0.05, "point"); n_point++ }
text ~ /^ERR word: (one|release|rest|zero) has no action$/ { no_action++ }
# USB stop at 19.6 s, the arm to 100 % at 19.7 s.
$3 == "S" && in_(19.6, 19.7) { for (i = 1; i <= 3; ++i) usb_ref[i] = ref[i] }
$3 == "S" && $1 + 0 >= 19.7 { refs_are(usb_ref[1], usb_ref[2], usb_ref[3], 0.05, "usb stop"); n_usb++ }

END {
  if (!held_voice) fail("no 'paused ... stays until another command' at the voice hold")
  if (!held_again) fail("no second hold")
  if (n_half < 20) fail("too few S lines while held: " n_half)
  if (half_ref[1] < 5 || half_ref[1] > 40) fail("the hold didn't stop the elbow's close part way: M1 at " half_ref[1])
  if (held_says != 3) fail("hall said held " held_says " times, not 3")
  if (!follows_after_open) fail("the elbow didn't follow again after the open")
  if (!stopped) fail("no 'paused ... stays until another command' at the voice stop")
  if (n_stop < 10 || n_mid < 10 || n_point < 1 || n_usb < 5) fail("too few S lines: " n_stop ", " n_mid ", " n_point ", " n_usb)
  if (!follows_after_close) fail("the elbow didn't follow again after the close")
  if (mid_ref[1] < 10 || mid_ref[1] > 80) fail("the hold didn't stop the grab part way: M1 at " mid_ref[1])
  if (!pointed) fail("no point -> M1 90.0 deg M3 80.0 deg")
  if (no_action != 4) fail(no_action " of 4 words without an action said so")
  if (!failed) printf "ok: hold froze the elbow's close at M1 %.1f deg (%d S lines), stop froze (%d), the mid-close hold " \
    "at M1 %.1f deg (%d), point, 4 words without an action, usb stop (%d)\n", half_ref[1], n_half, n_stop, mid_ref[1], n_mid, n_usb
  exit failed
}
