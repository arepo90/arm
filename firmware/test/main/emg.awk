# Checks the EMG session (make emg: RIG_VARIANT=E, rig.c's script_e and rig_adc()'s clenches) and prints
# what it found. Fails (exit 1) unless each clench does what voice's open or close would, by what the
# fingers do (not by the last command):
#   4.5 s   the elbow closed the hand (M2 gripping the object): open, not "gripping harder"
#   12.5 s  a voice close, then the elbow took the hand and opened it: close, not open again
#   14.5 s  the clench's close still closing or gripping: open
#   17 s    open: close
#   19 s    that close held part way (hold at 18 s, the fingers past 10 % of their limits): open
# and the elbow had the hand before the first two (following at 100 % from 10 s); no ' ! ' line.
function fail(why) { print "FAIL: " why; failed = 1 }
function in_(a, b) { return $1 + 0 >= a && $1 + 0 < b }

$2 == "!" { fail("rig: " $0) }
{ text = $0; sub(/^ *[0-9.]+ [A-Z!]+ /, "", text) }
text ~ /^# M2 contact at .*elbow at 100 %/ && in_(1.0, 4.5) { elbow_grip = 1 }
text == "# hall: following the elbow (100 %)" && in_(10.0, 12.5) { elbow_after_close = 1 }
text ~ /^# M2 let go/ && in_(10.0, 12.5) { let_go = 1 }
text ~ /^# emg: (open|close) ->/ {
  split(text, w, /[: ]+/)
  got = got sprintf(" %.1f:%s", $1, w[3])
}

END {
  want = " 4.6:open 12.6:close 14.6:open 17.1:close 19.1:open"
  if (!elbow_grip) fail("the elbow didn't close the hand onto the object before the first clench")
  if (!elbow_after_close || !let_go) fail("the elbow didn't take the hand after the close and open it")
  if (got != want) fail("clenches did" got ", not" want)
  if (!failed) print "ok: each clench opened a closed hand and closed an open one, by the fingers:" got
  exit failed
}
