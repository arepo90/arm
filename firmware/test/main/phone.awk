# Checks the phone link session (make phone: RIG_PHONE=1, rig.c) and prints what it found.
# Fails (exit 1) unless: every phone command ran exactly once, after its last chunk's 'K', and its
# reply came back as 'M' text; every chunk read was acknowledged with its seq (a chunk from an ESP32
# that started again at seq 1 ran too); the hello reached the phone (not USB) with the P lines of
# the inputs' settings, and no text was dropped; writes to the ESP32 2 ms apart, reads 1 ms after a write (rig.c: ' ! '); 'T' came
# ~10/s with version 1, servos 1, 2, 3, the rig's supply and temperature, and the angles of the S
# line closest in time; 'V', 'F', 'H', 'G' came at their rates without gaps in their numbers ('G'
# with the rig's EMG signal, 1785..2615 counts; its level, and T's, the signal's from the first 'G'
# on, before "emg on"; their threshold 0 until "set emg_clench", then that line); the clench at
# 6.3 s, after "emg on", fired once and acted (it opens the hand: the voice closed it); nothing
# came after the Teensy said the phone went; no ' ! ' line.

function fail(why) { print "FAIL: " why; failed = 1 }
function abs(v) { return v < 0 ? -v : v }
# The EMG level and threshold of a T ("emg=E/T") or G ("env=E threshold=T") packet at time t: the
# level within the signal's range once 'G' came (before, it may be 0: the input not read yet); the
# threshold 0 until "set emg_clench 2200" ran (the relax line alone is no calibration), then 2200.
function emg_level(t, f,   v) {
  gsub(/[a-z]+=/, "", f); split(f, v, /[\/ ]/)
  if ((ng || v[1] != 0) && (v[1] < 1780 || v[1] > 2620)) fail("EMG level " v[1] " at " t)
  if (v[2] != (t_thr == "" ? 0 : 2200)) fail("EMG threshold " v[2] " at " t)
  if (v[1] && t_emg == "") emg_seen = 1
}

BEGIN {
  ncmd = split("status|info|enable|move 1 30|pose rest 10.50000000000000 20.2500000000000 30.1250000000000|word open|" \
               "set emg_relax 1900|set emg_clench 2200|emg on", cmds, "|")
  for (i = 1; i <= ncmd; ++i) is_cmd[cmds[i]] = 1
  nrep = split("OK status|OK info|OK enable|OK move|OK pose (save to keep it)|OK word|ERR line too long|" \
               "P emg_relax 1900 counts|P emg_clench 2200 counts|OK emg on", replies, "|")
  ntun = split("in_voice voice_threshold in_hall hall_open hall_closed hall_gamma hall_dead hall_tau in_emg emg_clench " \
               "emg_relax emg_hold emg_refractory emg_env_tau grip grip_max", tunable, " ")
}

$2 == "!" { fail("rig: " $0) }
{ text = $0; sub(/^ *[0-9.]+ [A-Z!]+ /, "", text) }

$2 == "USB" && text ~ /^# phone: / { usb_echo[substr(text, 10)]++; if (substr(text, 10) in is_cmd && last_rk != "K") fail("ran before its K: " $0) }
$2 == "USB" && text == "ERR line too long" && last_rk != "K" { fail("ran before its K: " $0) }
$2 == "USB" && text ~ /^# del2 v[0-9]+; settings/ { usb_banners++ }
$2 == "USB" && text == "# phone: connected" { t_on = $1 }
$2 == "USB" && text == "# phone: emg on" { t_emg = $1 }
$2 == "USB" && text == "# phone: set emg_clench 2200" { t_thr = $1 }
$2 == "USB" && text == "# phone: disconnected" { t_off = $1; offs++ }
$2 == "USB" && $3 == "P" && !first_cmd { usb_p++ }  # the hello's (a set's reply goes to both)
$2 == "USB" && $3 == "S" { s_ms[++ns] = $4; for (i = 1; i <= 3; ++i) { split($(6 + i), g, ","); s_deg[ns, i] = g[5] } }

$2 == "PHONE" && t_off != "" && $3 ~ /^[TVFHGM]$/ { fail("a packet after the phone went: " $0) }
$2 == "PHONE" && $3 == "M" {
  m = substr(text, 3)
  phone_text[m]++
  if (m ~ /^# phone: /) phone_echo[substr(m, 10)]++
  if (m ~ /^# del2 v[0-9]+; settings/ && !first_cmd) hello++
  if (m ~ /^P / && !first_cmd) { split(m, w, " "); hello_p[w[2]]++ }
  if (m ~ /^# phone connected: / && m !~ / 0 lines dropped$/) fail("text dropped: " m)
  if (m ~ /^# phone: /) first_cmd = 1
  if (m ~ /^# emg: clench / && (t_emg == "" || clenches++)) fail("a clench before emg on, or twice: " $0)
  if (m ~ /^# emg: open -> /) emg_acted++
}
$2 == "PHONE" && ($3 == "R" || $3 == "K") { last_rk = $3 }
$2 == "PHONE" && $3 == "R" && text !~ /garbled/ { reads++; split($4, q, "="); served = q[2] }
$2 == "PHONE" && $3 == "R" && text ~ /garbled/ { garbled++ }
$2 == "PHONE" && $3 == "I2C" { spacing = text }
$2 == "PHONE" && $3 == "K" { acks++; split($4, q, "="); if (q[2] + 0 != served) fail("K seq " q[2] " for chunk " served) }
$2 == "PHONE" && $3 == "V" { nv++; if (text ~ /awake=19/) woke = 1 }
$2 == "PHONE" && $3 == "F" { split($4, q, "="); if (nf++ && q[2] != (last_f + 2) % 256) fail("F frames missing before " $0); last_f = q[2] }
$2 == "PHONE" && $3 == "H" { split($4, q, "="); if (nh++ && q[2] != (last_h + 5) % 256) fail("H readings missing before " $0); last_h = q[2] }
$2 == "PHONE" && $3 == "G" {
  split($4, q, "=")
  if (ng++ && q[2] != (last_g + 20) % 256) fail("G readings missing before " $0)
  last_g = q[2]
  split($9, r, /\.\./)
  if (r[1] < 1785 || r[2] > 2615) fail("G readings " $9)
  emg_level($1, $5 " " $6)
}
$2 == "PHONE" && $3 == "T" {
  ++nt
  if ($5 != "v1") fail("T version " $5)
  if (abs($4 - $1 * 1000) > 2) fail("T time " $4 " at " $1)
  if ($6 == "act=CLOSING") closing = 1
  if (closing && $6 == "act=HOLDING") held = 1
  if ($15 == "heard=14/1") heard = 1
  emg_level($1, $13)
  for (i = 1; i <= 3; ++i) {
    split($(15 + i), g, ",")
    if (g[1] != i || g[14] != 121 || g[15] != 31) fail("T servo " i ": " $(15 + i))
    t_deg[nt, i] = g[5]
    if (i == 1 && g[6] == 300) reached = 1  # M1's target: move 1 30
  }
  t_ms[nt] = $4
}

END {
  for (i = 1; i <= ncmd; ++i) {
    if (usb_echo[cmds[i]] != 1 || phone_echo[cmds[i]] != 1)
      fail("\"" cmds[i] "\" ran " usb_echo[cmds[i]] + 0 " times (USB), " phone_echo[cmds[i]] + 0 " (phone)")
  }
  for (i = 1; i <= nrep; ++i) if (phone_text[replies[i]] != 1) fail("\"" replies[i] "\" came " phone_text[replies[i]] + 0 " times as M text")
  if (reads != acks || reads < 17) fail(reads " chunk reads, " acks " K")
  if (garbled != 1) fail("the garbled mailbox wasn't served")
  if (hello != 1 || usb_banners != 1) fail("hello: " hello + 0 " to the phone, " usb_banners + 0 " banners on USB")
  for (i = 1; i <= ntun; ++i) if (hello_p[tunable[i]] != 1) fail("the hello's P " tunable[i] ": " hello_p[tunable[i]] + 0 " times")
  if (usb_p) fail(usb_p " P lines on USB")
  if (spacing == "") fail("no I2C spacing from the rig")
  if (t_on == "" || offs != 1) fail("connected at " t_on ", disconnected " offs + 0 " times")
  rate = nt / (t_off - t_on)
  if (rate < 9 || rate > 10.5) fail("T at " rate "/s")
  if (!closing || !held || !reached) fail("T: no CLOSING then HOLDING, or M1's target not 30 deg")
  if (!heard) fail("T: the word close (14) not heard")
  if (nv < 30 || !woke) fail(nv " V packets, awake " woke + 0)
  if (nf < 125 || nh < 100 || ng < 125) fail(nf " F, " nh " H, " ng " G packets")
  if (!emg_seen) fail("no EMG level before emg on")
  if (clenches != 1 || emg_acted != 1) fail("EMG: " clenches + 0 " clenches, " emg_acted + 0 " opens")
  # Each T against the S line closest in time: within 0.1 deg + 100 deg/s of the time between them.
  worst = 0
  for (k = 1; k <= nt; ++k) {
    best = 1
    for (j = 1; j <= ns; ++j) if (abs(s_ms[j] - t_ms[k]) < abs(s_ms[best] - t_ms[k])) best = j
    dt = abs(s_ms[best] - t_ms[k])
    for (i = 1; i <= 3; ++i) {
      d = abs(t_deg[k, i] / 10 - s_deg[best, i] / 100)
      if (d > 0.1 + 0.1 * dt) fail("T at " t_ms[k] " ms: M" i " at " t_deg[k, i] / 10 " deg, the S line at " s_ms[best] " ms " s_deg[best, i] / 100)
      if (d > worst) worst = d
    }
  }
  printf "phone: %d T (%.1f/s), %d V, %d F, %d H, %d G; %d chunk reads (1 garbled), %d K; %d phone commands\n",
         nt, rate, nv, nf, nh, ng, reads, acks, ncmd
  printf "phone: T angles within %.2f deg of the S lines; nothing after the disconnect at %s s\n", worst, t_off
  printf "phone: the hello with %d P lines; %s\n", ntun, spacing
  if (failed) exit 1
  print "ok: phone link"
}
