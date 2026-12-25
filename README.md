# Pathfinder Router for KiCad

An autorouter that runs inside KiCad's PCB editor. Press the button, set a time limit (20 minutes unless you change it, and it stops as soon as everything is joined), and the tracks arrive on the open board, already checked with KiCad's own design rule check.

No Java, no exporting and importing files.

![A demo board routed from bare](docs/interf_u.png)

## Before you make a board

- **Have the finished board checked by a professional before production.** Mistakes are possible. A clean design rule check means the copper follows the rules you set, not that the circuit will work.
- **Lay the important tracks by hand first**, as many as you can: power, ground returns, crystals, USB, HDMI and other fast pairs, antennas and anything analogue or sensitive. The router keeps what you have laid and works round it.
- This is version 0.1.1, a beta. No board routed with it has been manufactured yet, only checked by KiCad.

## What it does

- Takes track widths, clearances and via sizes from the board's net classes, and respects board minimums, rule areas, edge clearance, hole spacing and solder mask openings.
- Follows custom rules (`.kicad_dru`) for clearance, track width, via and hole size, edge and hole clearance, and "disallow", by net class, net name, layer, pad, area or courtyard. The report names any rule it could not follow.
- Keeps the tracks you have already laid. It does the rest, or only the parts you select.
- Knows about zones. Pads get a via into a ground pour, and where tracks cut a pour into pieces it joins them up again.
- Can make room among ground stitching vias. They often wall in the pins around them, so with that box ticked they are taken out first, and each goes back afterwards unless a new track is in its place.
- Works on boards with any number of copper layers. Inner layers that are mostly plane are left alone unless you tick them.
- Tells you what it could not do. If a net is left open or had to be narrowed anywhere, it is named in the report.

**RF nets** are laid first, on their own. By default these are the net classes with "RF" in their name, and the window has a box to choose others or none. They get

- one layer and one width from pad to pad
- no branches in mid track: the pads are joined one after another
- other nets kept out from underneath, down to the nearest plane
- ground vias along both sides, a track width clear and at most a tenth of a wavelength apart, where ground is poured on two layers

The report says which of them changed layer or have another net crossing underneath, for want of another way. The width for the impedance you want is yours to work out and put in the net class.

It also follows ordinary layout practice where there is room:

- 45 degree corners, sharp angles avoided where tracks meet, and neighbouring layers that run across each other
- few vias, and none in pads, except in the large pad under a chip when it has no other way out
- space between tracks where there is some to spare
- fine pitch pads left by their ends, not sideways towards the next pad, and down the exact middle where a track only just fits
- a track wider than a surface pad narrows to the pad's width just before it, so it does not draw off the heat and the solder
- a ground via beside every signal via, where ground is poured on two layers and there is room (there is a tick box for this)
- tracks kept off the main ground side of a two-layer board, so the return path stays whole
- short tracks for crystals, without layer changes, and other nets kept out from underneath (the report names any that had no other way)
- wide nets at full width, with a short narrow piece only where a pin is too tight for it (the report says how much)

## What it does not do

- **Differential pairs and length matching.** Pairs are routed as single tracks. The report lists nets that look like pairs. Route those by hand first.
- **Placement.** It routes what you placed. A poor placement gives a poor route.
- **Every kind of custom rule.** Lengths, skew, pair gaps, creepage and spacing between holes are not looked at while routing. The report lists such rules so you can check them.
- Zones around through-hole pads can end up with fewer thermal spokes than the zone asks for. KiCad reports these as "starved thermal".

## Install

Download the zip from the releases page. In KiCad open the **Plugin and Content Manager**, choose **Install from File**, and pick the zip. The button appears in the PCB editor's toolbar, and under Tools > External Plugins.

Needs KiCad 10. The Windows and Linux (x64) router programs are in the zip. On other systems it is built the first time you use it, which needs a C++ compiler (`c++`, `g++` or `clang++`). Developed and tested on KiCad 10.0.6 under Windows. The Linux router program passes its own tests, but the plugin has not been tried in KiCad on Linux or macOS.

## How to use it

![The plugin window](docs/window.png)

1. Open your board in KiCad's **PCB editor**, with the parts placed, the net classes set and the important tracks laid by hand.
2. Click the **Pathfinder Router** button in the toolbar, or choose **Tools > External Plugins > Pathfinder Router**.
3. Set the time limit. It stops sooner when everything is joined.
4. Tick what you want:
   - **Only the nets of the selected parts and pads** routes part of the board. Select the parts before you open the window.
   - **Remove existing tracks and vias first** starts from bare. Leave it unticked to keep the tracks you have laid. Locked ones always stay.
   - **Let ground stitching vias give way** if the board already has them. Only ground vias with no track on them are touched, and locked ones stay.
   - **Add ground vias beside signal vias** needs ground poured on two layers.
   - **RF nets or classes** are laid first, see above. **Up to GHz** is the highest frequency on them and sets how close together their ground vias go.
   - **Layers to route on** starts with the outer layers, and inner ones that are not mostly plane.
5. Press **Route**. The open board is not touched until the end. **Stop** ends it early and keeps what is done so far.
6. Read the report. It names the nets it could not join and those it had to narrow, and counts any new design rule errors. Look the board over, then save it.

## Compared with Freerouting

| KiCad demo board | To join | Freerouting: time | not joined | new errors | Pathfinder: time | not joined | new errors |
|---|---|---|---|---|---|---|---|
| sonde xilinx | 48 | 2.6 s | 1 | 2 | 7.7 s | 0 | 0 |
| complex_hierarchy | 84 | 61.8 s | 14 | 2 | 10.4 s | 0 | 0 |
| pic_programmer | 86 | 18.2 s | 1 | 27 | 11.2 s | 0 | 0 |
| StickHub | 128 | 62.0 s | 7 | 33 | 18.2 s | 0 | 0 |
| multichannel_mixer | 173 | 33.3 s | 0 | 5 | 13.2 s | 0 | 0 |
| One-Air-Max | 316 | 63.3 s | 63 | 17 | 35.0 s | 0 | 0 |
| coldfire kit | 478 | 63.1 s | 125 | 10 | 51.1 s | 0 | 0 |

Same bare boards, same rules, 4 threads and a limit of 60 seconds each, on a six-core i5-10400F, against Freerouting 2.6.0. KiCad's own design rule check is the judge. Our times include that check, Freerouting's do not.

Freerouting is quicker on the smallest board. It also gets further when given more time: in 5 minutes it joined everything on StickHub, with 22 new errors, and left 38 open on One-Air-Max.

## How it works

The method is negotiated congestion, known as PathFinder from FPGA routing. Every net first takes the way it likes best, even through others. Places that more than one net wants get dearer each round, until the nets that can go elsewhere do. So the order the nets are routed in matters much less, and few get walled in.

Then the last stubborn ones are pushed through one at a time. Whatever they cross is lifted and put back another way, and the change is kept only if the board is no worse. All processor threads try this side by side, and the first to join one more hands its board to the others. Finally each net is laid again as short as it will go, with vias made expensive. Small boards are routed by several differently tuned routers at once and the first complete one is used.

The router is one C++ file without dependencies, [`src/router.cpp`](src/router.cpp). It reads and writes a [plain text format](docs/format.md), so it can be used without KiCad.

## Command line

With KiCad's Python:

    python plugins/engine.py board.kicad_pcb routed.kicad_pcb --minutes 20

`--strip` removes existing tracks first, `--layers F.Cu,B.Cu` chooses layers, `--nets nets.json` takes a list of net names, `--no-stitch` leaves out the ground vias beside signal vias, `--give-way` lets stitching vias give way. `--rf RF_50,ANT --ghz 1.3` names the RF nets or net classes and the highest frequency; `--rf ""` means none.

## Build and test

    bash tools/build.sh           # router for this machine
    python tests/core.py          # router alone, clearances worked out independently
    python tests/neck.py          # narrow only where a pin is too tight
    python tests/tight.py         # pins where a track fits only down the middle
    python tests/crystal.py OUT           # through KiCad: other nets keep out from under a crystal
    python tests/rules.py OUT             # through KiCad: custom rules are followed
    python tests/rf.py OUT                # through KiCad: RF nets on one layer, full width, nothing underneath
    python tests/holes.py OUT             # through KiCad: bare rings round holes, stitching vias that give way
    python tests/uses.py DEMOS OUT        # through KiCad, with KiCad's Python and its demo boards
    python tests/habits.py BOARD...       # counts layout habits that a design rule check does not look at
    python tools/package.py       # the zip for KiCad

`tests/versus.py` runs the comparison above.

## Licence

The source is all here to read, change and share. It is free for personal and other noncommercial use, under the [PolyForm Noncommercial License 1.0.0](LICENSE).

- **Personal use**, hobby projects, study, schools and charities: free.
- **Commercial use**, which includes routing a board for a product you sell or for a paying customer: contact me first, by [opening an issue](https://github.com/ZaPpi3/kicad-pathfinder-router/issues).
- **Changed versions**: allowed for the same uses. If you pass one on, keep the notices at the top of the licence, which name this work and link back here.
