# Control board (rev 5)

Remake of the milled Rev4 board: same 80 × 100 mm outline, M3 holes on 70 × 90 mm (fits [plate v6](../electronics_plate)), same modules in roughly the same places. **Single-sided:** every track is on the bottom (solder) side, no vias.

![Board preview](fab/control_board-preview.png)

## Files

| File | What |
|---|---|
| `control_board.kicad_pro` / `.kicad_pcb` / `.kicad_sch` | KiCad project (made for KiCad 8, opens in 9 and 10) |
| `control_board.pretty/` | Footprints used by the board |
| `fab/control_board-B_Cu.gbr` | Copper to mill (bottom side) |
| `fab/control_board-F_Cu.gbr` | Only needed on double-sided stock: cuts a ring around every hole so the legs don't touch the top copper |
| `fab/control_board-PTH.drl`, `-NPTH.drl` | Holes (component holes, and the four M3 holes) |
| `fab/control_board-Edge_Cuts.gbr` | Outline and the window under the ESP32 antenna |
| `build_board.py` | Makes all of the above: `python3 cad/pcb/build_board.py` |

Gerbers are drawn as seen from the top, like any Gerber, so mirror the bottom layer when you flip the board in MakeraCAM. Tracks are 0.8 mm (signals) and 2 mm (12 V and GND), with at least 0.5 mm between copper.

## Parts

| Ref | Part | Notes |
|---|---|---|
| U1 | LM2596 buck module | Set it to 5.1 V **before** connecting the Pi |
| U2 | GY-291 ADXL345 | Mounted with its board pointing to the top edge (pin row at the bottom) |
| U3 | ESP32-S3 SuperMini | USB-C at the bottom edge, plugged into the Pi; its 5V pin is not connected |
| J1 | 12 V in | XT60PW or two thick wires, 7.2 mm apart. GND on the left (square pad) |
| J2–J7 | Servo ports L1–L3, R1–R3 | Pins lie along the edge: data outside, 12 V middle, GND inside (square pad) |
| J8 | 5 V out to the Pi | 5.08 mm screw terminal |
| J9 | Spare header | GND, 5V, IO4, IO5, IO6, IO7 |
| S1–S3 | Sensor ports | 3 × 3 block: GND, 3V3, signal |
| R1 | 560 Ω | Servo bus |
| R2, R3 | 100k, 22k | Battery voltage divider |
| C1 | 470 µF 25 V | On 12 V |

## ESP32 pins

| Pin | Use |
|---|---|
| IO1 | Servo bus (one wire through R1, 1 Mbaud). The old firmware used GPIO21, so set `BUS_PIN = 1` |
| IO2 | Battery voltage (12 V reads as about 2.2 V) |
| IO8, IO9 | I2C SCL, SDA to the ADXL345 (address 0x53) |
| IO10 | ADXL345 INT1 |
| IO11–IO13 | Sensor ports S1–S3 |
| IO4–IO7 | Spare header J9 |

The LM2596 module joins IN- and OUT- itself, so OUT- is soldered but not wired on the board. The 2 mm power tracks carry the servo current; put extra solder on them if the servos run hot.
