"""Printable A4 field sheet for the tractor road runs D1, D2 and D3, and the parked
runs N1 and P1 (plan section 9, M7).

    python make_road_sheet.py [OUT.pdf]

Writes M7_road_D1_D3_field_sheet.pdf next to this script by default. Needs
reportlab (pip install reportlab). The pedal steps and expectations come from
the harness and loopcalc at the gear inertias, 14 Nov 2026
(docs/tractor/road_runs_plan.md). N1 and P1 were added the same evening from the
first continuous logs (docs/tractor/R4_2026-11-14.md); N1's prediction comes from
analyse_tractor.py step.
"""
import sys
from pathlib import Path

from fieldsheet import *  # noqa: F401,F403

OUT = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).resolve().parent / "M7_road_D1_D3_field_sheet.pdf")

s = []
s.append(p("Tractor road runs D1, D2 and D3, and parked runs N1 and P1", H1))
s.append(p("Date: ______________ &nbsp;&nbsp; Ambient temp: ______ &nbsp;&nbsp; "
           "Battery SoC: ________ % &nbsp;&nbsp; Trailer: none / ________ kg", BODY))
s.append(Spacer(1, 4))
s.append(p("On the road, the shaft the governor drives is the whole tractor seen through the gearbox: 3 to 60 "
           "times heavier than the neutral shaft of 13 Nov, depending on gear. These runs test the loop model "
           "across that range. Allow about 40 minutes, on a quiet road. Traffic always comes first, and an "
           "abort rule overrides everything else. Write down the clock time at the start of every run. "
           "The parked runs (page 3, about 20 minutes) can go before or after.", SMALL))

s.append(p("Before you start", H2))
s.append(checklist([
    "Logger: the normal build, <b>not the SD benchmark build</b>. Start it <b>before key-on</b>, with the "
    "phone connected so the log has clock time.",
    "Tractor stationary: <b>GovLog</b> on, then check the MG charger's DC-DC output stays up.",
    "Settings as found: revlim ______ govKp ______ govKi ______ govKd ______ govFlt ______ "
    "regenmax ______ throtramp ______",
    "Key off (or stop for 10 s) between gears: the gear is not on the CAN bus.",
    "A quiet, straight, <b>flat</b> stretch of at least 500 m that you can drive both ways: ______________. "
    "A <b>steady hill</b> for D3: ______________ (rough gradient ____ %).",
]))
s.append(Spacer(1, 3))
s.append(p("<b>Pick three gears</b> by road speed at 1800 motor rpm (speedometer or GPS): it gives each "
           "gear's inertia.", BODY))
s.append(Spacer(1, 2))
s.append(table(["Use", "Aim for, at 1800 rpm", "Gear", "km/h at 1800 rpm"],
               [["A (road)", "15 km/h or more"], ["B (mid)", "about 10 km/h"], ["C (low)", "6 to 8 km/h"]],
               [22 * mm, 40 * mm, 40 * mm, W - 102 * mm], row_h=9 * mm))

s.append(p("D1 &nbsp;Acceleration and coast in gear", H2))
s.append(p("Gives the inertia of each gear, and rolling plus driveline drag.", GIVES))
s.append(steps([
    "If the stretch is quiet, set <b>regenmax = 0</b> for D1 so the coast is drag only. Lifting off then gives "
    "no braking: use the foot brake as normal, but note any braking during a coast. If you leave regen on, "
    "write ON here: ______",
    "<b>Gear A</b>, rolling slowly (about 500 rpm). Press the pedal to a <b>fixed</b> position and hold it: one "
    "that takes about <b>5 s</b> to reach 1800 rpm. Start at about <b>20 %</b>.",
    "At about <b>1800 rpm</b>, release fully. Stay in gear with the clutch engaged and coast down to about "
    "600 rpm. Then drive on normally.",
    "Twice each way along the same stretch (4 runs). Then the same in <b>gear B</b>, starting at about "
    "<b>5 %</b>: lower gears are much lighter. If 1800 rpm comes in under 3 s, use less pedal.",
]))
s.append(Spacer(1, 3))
s.append(table(["Run", "Clock time", "Direction", "Pedal %", "Notes (braking, traffic)"],
               ["D1 A1", "D1 A2", "D1 A3", "D1 A4", "D1 B1", "D1 B2", "D1 B3", "D1 B4"],
               [16 * mm, 22 * mm, 24 * mm, 18 * mm, W - 80 * mm], row_h=9 * mm))

s.append(PageBreak())
s.append(p("D2 &nbsp;Hit the limit in gear", H2))
s.append(p("Overshoot and hunting at three inertias. The harness and bench repeat each run with the logged gains "
           "and pedal.", GIVES))
s.append(boxed([
    p("<b>Set back first:</b> regenmax to its usual value. Gains as you normally run them (revlim 2200, "
      "govKp 11, govKi 0, govKd 0, govFlt 4). Different? Write here: ______________________", BODY),
    Spacer(1, 3),
    p("<b>What the model predicts</b> at these gains. It gives the full requested torque, as the inverter did in "
      "gear on 7 Nov. (In neutral the inverter caps at about 25 Nm and gives almost no regen. If a gear feels "
      "softer than this, note it: that is a result too.) Gear A, a little overshoot that settles; "
      "gear B, a few hundred rpm over and a short ring; gear C, it may <b>surge back and forth</b> at the limit. "
      "That surge is the prediction under test. The model also ignores tyre and shaft wind-up, which this "
      "run checks.", SMALL),
]))
s.append(Spacer(1, 4))
s.append(steps([
    "On the flat stretch, <b>gear A</b>, from about 1200 rpm: press the pedal <b>fully down</b> in one quick "
    "movement and hold it at the limit for about <b>10 s</b>. Then lift off.",
    "<b>Gear B</b>: the same, but step quickly to about <b>25 %</b>, not full.",
    "<b>Gear C</b>: the same, but step to about <b>12 %</b>.",
    "<b>Abort:</b> lift off at once if speed passes <b>2700 rpm</b>, or if the tractor surges hard. Note it. "
    "A surge in gear C is a result, so don't repeat that gear at more pedal.",
    "Three times in each gear, alternating direction.",
]))
s.append(Spacer(1, 3))
s.append(table(["Run", "Clock time", "Pedal %", "Peak rpm", "Notes (surge? how many swings?)"],
               ["D2 A1", "D2 A2", "D2 A3", "D2 B1", "D2 B2", "D2 B3", "D2 C1", "D2 C2", "D2 C3"],
               [16 * mm, 22 * mm, 18 * mm, 20 * mm, W - 76 * mm]))

s.append(p("D3 &nbsp;Governed on a gradient", H2))
s.append(p("Droop on a climb and regen on a descent at the limit: the real version of the bench road sweep.",
           GIVES))
s.append(steps([
    "<b>Gear A</b>, pedal fully down, held at the limit up the steady hill for at least <b>20 s</b>.",
    "Turn round. Gear A, pedal fully down, at the limit down the same hill for at least 20 s. The governor has "
    "to regen to hold speed. Brake if it runs away, and note it.",
    "Twice each way.",
]))
s.append(Spacer(1, 3))
s.append(table(["Run", "Clock time", "Up / down", "Highest / lowest rpm", "Notes"],
               ["D3 #1", "D3 #2", "D3 #3", "D3 #4"],
               [16 * mm, 22 * mm, 20 * mm, 34 * mm, W - 92 * mm]))

s.append(PageBreak())
s.append(p("Parked runs N1 and P1", H2))
s.append(p("Tractor parked, <b>neutral</b>, handbrake on. Both use the limit at 2200 rpm. Release the pedal at once "
           "if speed passes <b>2700 rpm</b>. The model's first peak was about 300 rpm low on 14 Nov, so expect "
           "the first peak to be the highest.", SMALL))

s.append(p("N1 &nbsp;R4 at govFlt 2 (PTO out)", H2))
s.append(p("A blind test of the bench model of the neutral shaft, and the first real data for the govFlt choice "
           "(item V5). Only govFlt changes.", GIVES))
s.append(steps([
    "PTO out. Set <b>govFlt = 2</b>. Everything else as on page 1 (revlim 2200, govKp 11, govKi 0, govKd 0, "
    "regenmax as usual).",
    "From rest, press the pedal to about <b>6 to 8 %</b> in one movement and <b>hold it</b> once speed reaches "
    "the limit, for about <b>10 s</b>. Do not ease off as it nears 2200: the governor has to do the limiting. "
    "Then release.",
    "Three times, letting the shaft stop between them.",
    "Set <b>govFlt back to 4</b> (unless you decide otherwise on the spot, and note it).",
]))
s.append(Spacer(1, 3))
s.append(boxed([
    p("<b>What the model predicts:</b> it hunts between about <b>1990 and 2300 rpm</b>, about <b>2.4 swings a "
      "second</b> (0.42 s each). On 14 Nov at govFlt 4 it swung 1800 to 2430 rpm, about 1.4 a second. A "
      "smaller, faster swing like that means the model is right.", SMALL),
]))
s.append(Spacer(1, 3))
s.append(table(["Run", "Clock time", "Pedal %", "Peak rpm", "Notes (swing size, how fast)"],
               ["N1 #1", "N1 #2", "N1 #3"],
               [16 * mm, 22 * mm, 18 * mm, 20 * mm, W - 76 * mm]))

s.append(p("P1 &nbsp;PTO engaged, nothing attached", H2))
s.append(p("The PTO driveline's own inertia and drag: the first part of R3, without an implement.", GIVES))
s.append(boxed([
    p("<b>Safety:</b> the PTO stub is turning. Guard on, nothing on the stub, nobody behind the tractor. "
      "1800 motor rpm is 540 rpm at the PTO; 2200 rpm is 660.", BODY),
]))
s.append(Spacer(1, 3))
s.append(steps([
    "Neutral, govFlt 4 (as page 1). Set <b>regenmax = 0</b> so the coasts are drag only. Engage the PTO.",
    "<b>Holds:</b> find a pedal that holds about <b>1000 rpm</b>, and keep it there for <b>5 s</b> without "
    "chasing the speed. Then the same at about <b>1600 rpm</b>. Expect more pedal than in neutral with the PTO "
    "out (about 2 % and 2.5 % then). Write each pedal % below.",
    "<b>Speed-ups and coasts:</b> from about 500 rpm, press to a <b>fixed</b> pedal that reaches 1800 rpm in a few "
    "seconds. At about 1800 rpm release fully and let it coast to a stop. Three times.",
    "<b>Optional, if all is calm: R4 with the PTO engaged.</b> Set regenmax back to its usual value. From rest, "
    "step to about <b>6 %</b>, hold at the limit for 10 s, release. Three times. This shows whether the inverter "
    "still limits the torque with more inertia on the shaft.",
    "Set <b>regenmax</b> back to its usual value. Disengage the PTO.",
]))
s.append(Spacer(1, 3))
s.append(table(["Run", "Clock time", "Pedal %", "rpm", "Notes"],
               ["P1 hold 1", "P1 hold 2", "P1 coasts", "P1 R4 #1", "P1 R4 #2", "P1 R4 #3"],
               [20 * mm, 22 * mm, 18 * mm, 18 * mm, W - 78 * mm]))

s.append(p("Afterwards", H2))
s.append(checklist([
    "All settings back to the values written on page 1 (govFlt 4, regenmax as usual). Saved. PTO out.",
    "GovLog: leave on / turn off (circle one). DC-DC still fine?",
    "Copy the session files off the logger. Put the clock times, gears, km/h and notes with them (a photo of "
    "this sheet is fine).",
    "On the PC: <font name='Courier'>py -3 docs/tractor/analyse_tractor.py check session_XXXX.csv</font>: "
    "0x4A1 frames missing near 0 in every key-on period, and the runs listed with their times.",
]))

s.append(p("What happens to the logs", H2))
s.append(p("D1 gives the inertia of each gear and the road drag. Those replace the guesses in the bench road sweep "
           "(J 2.5, rolling 20 Nm), and they check the gear speeds written above. D2 is the reference for "
           "overshoot and hunting in each gear: the harness and the bench repeat each run with the logged gains "
           "and pedal (validation step 2 at three inertias). That tests the model's central claim, that the "
           "usable govKp scales with inertia, before it is used for PTO work. D3 gives the load on the gradient, "
           "and a profile for the bench. N1 checks the bench model of the neutral shaft against a setting it has not "
           "seen, and P1 gives the PTO driveline's inertia, which places the PTO case on the same curve.", SMALL))

s.append(p("Notes", H2))
s.append(notes(8))

build(OUT, s, "Tractor road runs D1, D2 and D3, parked runs N1 and P1",
      "Leyland 255 governor work - road runs D1-D3, parked runs N1, P1 (SIMULATOR_PLAN.md section 9, M7)")
