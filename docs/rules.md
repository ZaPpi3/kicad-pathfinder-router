# The rules it follows

What your board says comes first. The rest is ordinary layout practice, followed where there is room. The report names what it could not do.

## From your board

- Track widths, clearances and via sizes from the net classes.
- Board minimums, rule areas, edge clearance, hole spacing and solder mask openings.
- Custom rules (`.kicad_dru`) for clearance, track width, via and hole size, edge and hole clearance, and "disallow", by net class, net name, layer, pad, area or courtyard.
- Not looked at while routing: rules for lengths, skew, pair gaps, creepage and spacing between holes. A rule for hole clearance is taken at its strictest for all new vias. The report lists them so you can check them yourself.

## RF nets

Best laid by hand. Those that are left are laid first, together with any nets whose pins they would otherwise wall in. By default these are the net classes with "RF" in their name, and the window has a box to choose others or none. They get

- one layer and one width from pad to pad
- no branches in mid track: the pads are joined one after another
- other nets kept out from underneath, down to the nearest plane
- ground vias along both sides, a track width clear and at most a tenth of a wavelength apart, where ground is poured on two layers

Their width comes from the net class, so put the one for the impedance you want there. There is also a tick box that keeps them to the 50 ohm width, an estimate from the layers in the board file, for the top layer over the nearest ground plane. It is not worked out for inner layers. Leave it off if you clear the ground under them.

If other nets are still open at the end, the RF nets are laid once more with those alongside, and the better of the two results is kept. On a crowded board that can double the time.

The report says which of them changed layer or have another net crossing underneath, for want of another way.

## Tracks

- 45 degree corners, and no sharp angles where tracks meet.
- Neighbouring layers run across each other.
- Space between tracks where there is some to spare.
- Wide nets at full width, with a short narrow piece only where a pin is too tight for it. The report says how much.

## Pads and pins

- Fine pitch pads are left by their ends, not sideways towards the next pad, and down the exact middle where a track only just fits.
- A track wider than a surface pad narrows to the pad's width just before it, so it does not draw off the heat and the solder.
- A wide track may end beside the middle of a small pad where there is no room to end on it, as long as KiCad counts it as joined.
- Where tracks have cut the thermal spokes of a pad, a short track takes their place, if there is room for one to copper that is connected. Where the pad hangs on a cut-off piece of copper, a via ties that piece to a track of the same net on another layer, if one passes there. The report counts both.

## Vias and ground

- Few vias, and none in pads, except in the large pad under a chip when it has no other way out.
- A ground via beside every signal via, where ground is poured on two layers and there is room. There is a tick box for this.
- Tracks are kept off the main ground side of a two-layer board, so the return path stays whole.
- Inner layers that are mostly poured are left alone. Where ground fills several of them, one stays whole, and the others are used only for nets that fit nowhere else, and not at all on a board with RF nets. The report says how much. Tick the layers yourself and only those are used.
- A board with everything connected is left as it is.

## Differential pairs

- Nets named as pairs (`USB_D+` and `USB_D-`, `TX_P` and `TX_N`) run side by side, with the pair width and gap of their net class.
- They change layer together, their vias next to each other, and turn at 45 degrees only.
- At each end the two part as close to their pins as there is room for.
- A connection comes first. A pair that would leave something open goes as two single tracks, and the report says which.
- Lengths are not matched. The report gives the difference for each pair.
- Not on boards with custom rules, nor for pairs with copper laid already, supply pairs or poured nets.

## Crystals

- Short tracks without layer changes.
- Other nets kept out from underneath. The report names any that had no other way.
