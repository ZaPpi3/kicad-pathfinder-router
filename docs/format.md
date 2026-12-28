# Router file format

Plain text, one record a line, millimetres. Layers are numbered from 0 at the front. A mask has bit n set for layer n. Net -1 belongs to nobody.
`poly` is a point count followed by x y pairs.

## In

| Record | Meaning |
|---|---|
| `BOARD x0 y0 w h grid layers edge hole viacost join` | grid origin and size, edge clearance, hole to hole spacing, cost of a via in grid steps, 1 for the joining pass |
| `LAYER n weight` | tracks allowed here; a weight above 1 steers them elsewhere |
| `SPARE n weight` | a second ground layer, opened only when some nets fit nowhere else |
| `CLASS width clearance viadia viadrill narrower` | numbered from 0; the last field is a narrower class for pins that are too tight, or -1 |
| `NET id class flags name` | flags: 1 avoid vias (crystals), 2 may be narrow in tight places, 4 ground poured on two layers: gets a via beside other nets' vias, 8 RF line: stays on its layer and branches at pads only |
| `LOOK` | route nothing, only write the `SHUT` records |
| `PAIR p n width gap` | two nets to lay side by side: the width of each track and the gap between them |
| `NECK net x y` | the pin at x y is left by a long narrow lead where its rules allow one, so that the pins beside it get out |
| `FENCE spacing` | ground vias along both sides of the RF lines, at most this far apart |
| `HOLE clearance` | room from the copper of other nets to the drill holes of the vias |
| `OUTLINE poly` | board edge; inner rings are holes |
| `PAD net mask clearance poly [bare x y]` | clearance includes keeping out of the solder mask opening, `bare` does not; x y is the middle of the part the pad is on |
| `SOLID net mask clearance poly` | other fixed copper |
| `OPEN net mask clearance poly` | solder mask opening |
| `SEG net mask clearance x1 y1 x2 y2 width` | existing track |
| `VIA net mask clearance x y diameter` | existing via |
| `KEEP mask tracks vias poly` | rule area |
| `SOFT mask cost count nets poly` | area for the nets listed; others stay out where there is another way. Areas with the same mask, cost and nets may be merged |
| `POUR net mask gap poly` | zone over most of the board |
| `FILL net mask 0 poly` | what a zone really filled (joining pass) |

### Custom rules

Only sent when the board has custom rules that matter to a router. The board is cut into places, and a class can come to something else in each. The clearance fields above are then a floor only.

| Record | Meaning |
|---|---|
| `EFF width viadia viadrill edge forbidden` | what a class can come to, as a track (via sizes 0) or as a via (width 0) |
| `APART i c0 c1 ...` | clearance from EFF i to each EFF; -1 where the two never meet |
| `PLACE p mask poly` | place p, numbered from 1; the bit after the last layer is the map for vias. Together they cover the board |
| `AT p e0 e1 ...` | what each class comes to at place p: the number of classes plus the number of the EFF |
| `REACH p doubts q...` | how unsure the conditions are at p (the side with less counts at a border), and the places a straight track from p may run into and still be judged as if it were all at p |
| `GAPS c0 c1 ...` | what each EFF must keep from the fixed items that follow; without numbers: back to the floor |

## Out

`SEG net layer x1 y1 x2 y2 width`, `VIA net x y diameter drill`, `PSEG` and `PVIA` (the same, for the side by side part of a pair), `PAIR p n length` (how far the two run together, 0 if they went as single tracks), `MISSING net count`, `STITCH net x y diameter drill` (a ground via beside a signal via), `NARROW net`, `LONE count` (signal vias with no room for one), `BARE count` (places along RF lines with no room for one), `SHUT net x y` (a pin with no legal way out), `LAND net x y` (a wide track ends here, beside a small pad, and covers the pad's middle by its width: not to be made narrower), `CUT count`.

Progress on standard output: `START nets joins`, `ROUND n conflicts missing seconds`, `TIDY`, `FINISH open`, `LEFT open seconds`, `PAIRS found asked`, `AGAIN ends` (pair ends tried in another spot), `SHUT PAIRS n` and `LOOSE n` (pairs given up), `STIR nets before after seconds` (the part of the board round the open nets, routed afresh), `SPARE open`, `POUR gaps reach`, `DONE made joins length vias seconds`.
