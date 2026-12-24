# Router file format

Plain text, one record a line, millimetres. Layers are numbered from 0 at the front. A mask has bit n set for layer n. Net -1 belongs to nobody.
`poly` is a point count followed by x y pairs.

## In

| Record | Meaning |
|---|---|
| `BOARD x0 y0 w h grid layers edge hole viacost join` | grid origin and size, edge clearance, hole to hole spacing, cost of a via in grid steps, 1 for the joining pass |
| `LAYER n weight` | tracks allowed here; a weight above 1 steers them elsewhere |
| `CLASS width clearance viadia viadrill narrower` | numbered from 0; the last field is a narrower class for pins that are too tight, or -1 |
| `NET id class flags name` | flags: 1 avoid vias (crystals), 2 may be narrow in tight places, 4 ground poured on two layers: gets a via beside other nets' vias |
| `OUTLINE poly` | board edge; inner rings are holes |
| `PAD net mask clearance poly [bare x y]` | clearance includes keeping out of the solder mask opening, `bare` does not; x y is the middle of the part the pad is on |
| `SOLID net mask clearance poly` | other fixed copper |
| `OPEN net mask clearance poly` | solder mask opening |
| `SEG net mask clearance x1 y1 x2 y2 width` | existing track |
| `VIA net mask clearance x y diameter` | existing via |
| `KEEP mask tracks vias poly` | rule area |
| `SOFT mask cost count nets poly` | area for the nets listed; others stay out where there is another way |
| `POUR net mask gap poly` | zone over most of the board |
| `FILL net mask 0 poly` | what a zone really filled (joining pass) |

## Out

`SEG net layer x1 y1 x2 y2 width`, `VIA net x y diameter drill`, `MISSING net count`, `STITCH net x y diameter drill` (a ground via beside a signal via), `NARROW net`, `LONE count` (signal vias with no room for one), `SHUT net x y` (a pin with no legal way out), `CUT count`.

Progress on standard output: `START nets joins`, `ROUND n conflicts missing seconds`, `TIDY`, `POUR gaps`, `DONE made joins length vias seconds`.
