#!/usr/bin/env python3
"""Place the parts of gen_schematic.py on a 50 x 50 mm, 4-layer board.

  gen_pcb.py place  -> robot_imu.kicad_pcb (unrouted) + robot_imu.dsn for the autorouter
  gen_pcb.py finish -> imports robot_imu.ses, pours ground, saves robot_imu.kicad_pcb
Both overwrite the board: hand edits in KiCad are lost. Layers: F signal / In1 GND / In2 signal + 3V3 pours / B signal.
"""
import sys
from pathlib import Path

import pcbnew
from pcbnew import B_Cu, F_Cu, In1_Cu, In2_Cu, FromMM, VECTOR2I

from gen_schematic import PARTS, flat, pins as lib_pins, uid

HERE = Path(__file__).parent
PCB, DSN, SES = (str(HERE / f"robot_imu.{e}") for e in ("kicad_pcb", "dsn", "ses"))
FPLIB = "/usr/share/kicad/footprints"
SIZE, OX, OY = 50, 100, 50  # board size and position on the drawing sheet
P = lambda x, y: VECTOR2I(FromMM(OX + x), FromMM(OY + y))

# ref: (x, y, rotation[, "B"]) in mm from the top-left corner, y down
PLACE = {
    "H1": (3.5, 3.5, 0), "H2": (46.5, 3.5, 0), "H3": (3.5, 46.5, 0), "H4": (46.5, 46.5, 0),
    "J1": (12.5, 3.3, 180), "J2": (25, 3.3, 180), "J3": (37.5, 3.3, 180),
    "J4": (13.5, 46.3, 0), "J5": (22.3, 47.3, 90), "SW1": (39, 46.4, 0),
    "U3": (12, 10.8, 0), "C11": (7.2, 11.4, 270), "D5": (18.5, 9.5, 0), "JP1": (22.5, 8.6, 0), "R1": (22.5, 11.2, 0),
    "D4": (27.5, 8.5, 0), "D1": (27.5, 11.3, 0), "D2": (32.7, 8.5, 0), "C1": (32.7, 11.3, 0),
    "U4": (37.6, 9.2, 0), "C3": (37.6, 12.3, 0), "U5": (43.6, 10, 0), "C2": (47, 10, 90),
    "C4": (43.6, 12.5, 0), "C5": (43.6, 13.7, 0), "D3": (5, 36, 90),
    "U1": (25, 35, 180), "U6": (13.5, 37.6, 90), "R4": (10.3, 38.7, 90), "R5": (16.7, 38.9, 90),
    "Y1": (34, 35.8, 90), "C14": (37, 34.5, 90), "C15": (37, 37.1, 90), "C13": (32.2, 31.6, 0),
    "R2": (36.5, 29.8, 0), "R3": (36.5, 31.5, 0),
    "D6": (42, 37, 0), "R6": (46, 37, 0), "D7": (42, 39, 0), "R7": (46, 39, 0),
    "C7": (21.8, 28.8, 90), "C12": (23.9, 28.8, 90), "C10": (24.9, 28.8, 90),  # VDD, VDDA, VREF+
    "C8": (18.7, 37.2, 90), "C9": (27.7, 41.2, 0), "C6": (31.1, 38.2, 90),    # VDD, VDD, VBAT
}
# Only sensors on the bottom, directly below the top ones. Everything else is on top so the
# board fits JLCPCB Economic assembly; sensors are soldered by hand (see HAND).
for k in range(8):
    PLACE[f"RP{k + 1}"] = (12 + 2.3 * (k // 4), 30 + 1.1 * (k % 4), 0)
    x, y = 11.5 + 9 * (k % 4), 18.5 + 6.5 * (k // 4)
    PLACE[f"U{10 + k}"], PLACE[f"U{20 + k}"] = (x, y, 0), (x, y, 0, "B")
    for n, ref in enumerate((f"C{20 + k}", f"C{28 + k}", f"RS{1 + k}", f"RS{9 + k}")):
        PLACE[ref] = (x + 4.5, y - 1.65 + 1.1 * n, 0)
HAND = {f"U{b + k}" for b in (10, 20) for k in range(8)} | {"J5"}

M = 0.4  # copper to board edge
FULL = [(M, M), (SIZE - M, M), (SIZE - M, SIZE - M), (M, SIZE - M)]
LABELS = [  # text, x, y, size. J1-J3 are rotated: pin 1 (5V) is the rightmost pin
    ("CAN G L H 5V", 12.5, 7.0, 0.8), ("CAN G L H 5V", 25, 6.9, 0.8), ("UART G R T 5V", 37.5, 7.0, 0.8),
    ("3V3 DIO CLK RST GND", 27.4, 45, 0.8), ("5V ONLY", 4.6, 9, 0.9), ("TERM", 22.5, 12.8, 0.8),
    ("robot", 4.2, 22, 0.9), ("imu 0.1", 4.2, 23.6, 0.9), ("X ->", 4.2, 27, 1.0)]


def place():
    b = pcbnew.NewBoard(PCB)
    b.SetCopperLayerCount(4)
    b.SetLayerType(In1_Cu, pcbnew.LT_POWER)
    ds = b.GetDesignSettings()
    ds.m_TrackMinWidth = FromMM(0.127)
    ds.m_MinClearance = FromMM(0.12)
    ds.m_ViasMinSize = FromMM(0.45)
    ds.m_ViasMinAnnularWidth = FromMM(0.075)
    ds.m_MinThroughDrill = FromMM(0.2)
    ds.m_CopperEdgeClearance = FromMM(0.3)
    ds.m_HoleClearance = FromMM(0.2)
    ds.m_MinResolvedSpokes = 1
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(FromMM(0.126)), nc.SetTrackWidth(FromMM(0.13))
    nc.SetViaDiameter(FromMM(0.45)), nc.SetViaDrill(FromMM(0.3))
    for name, width, members in (("5V", 0.4, ("5V_BUS", "5V_SYS", "5V_UART")), ("USB5V", 0.3, ("VBUS",)), ("3V3", 0.25, ("3V3", "3V3_IMU"))):
        c = pcbnew.NETCLASS(name)
        c.SetClearance(FromMM(0.126)), c.SetTrackWidth(FromMM(width))
        c.SetViaDiameter(FromMM(0.45)), c.SetViaDrill(FromMM(0.3))
        ds.m_NetSettings.SetNetclass(name, c)
        for n in members:
            ds.m_NetSettings.SetNetclassPatternAssignment(n, name)

    nets = {}
    for part in PARTS.values():
        for n in part[5].values():
            if n not in nets:
                nets[n] = pcbnew.NETINFO_ITEM(b, n)
                b.Add(nets[n])
    for ref, (sym, value, fp_id, lcsc, _, pins) in PARTS.items():
        if ref[0] == "#":
            continue
        lib, name = fp_id.split(":")
        fp = pcbnew.FootprintLoad(str(HERE / "robot_imu.pretty") if lib == "robot_imu" else f"{FPLIB}/{lib}.pretty", name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref), fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH(f"/{uid(ref)}"))
        fp.SetField("LCSC", lcsc)
        fp.GetFieldByName("LCSC").SetVisible(False)
        names = {} if sym[0] == "@" else {p[0]: p[5] for p in lib_pins(flat(sym))}
        x, y, rot, *side = PLACE[ref]
        b.Add(fp)
        fp.SetPosition(P(x, y))
        fp.SetOrientationDegrees(rot)
        if side:  # rotation about the x axis, matching rimu::kBottomSide
            fp.Flip(P(x, y), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
        fp.Reference().SetVisible(False)
        if ref in HAND:
            fp.SetExcludedFromPosFiles(True)
        for pad in fp.Pads():
            if pad.GetNumber() in pins:
                pad.SetNet(nets[pins[pad.GetNumber()]])
            elif pad.GetNumber():
                n = pcbnew.NETINFO_ITEM(b, f"unconnected-({ref}-{names[pad.GetNumber()]}-Pad{pad.GetNumber()})")
                b.Add(n)
                pad.SetNet(n)

    r = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_RECT)
    r.SetStart(P(0, 0)), r.SetEnd(P(SIZE, SIZE)), r.SetLayer(pcbnew.Edge_Cuts), r.SetWidth(FromMM(0.1))
    b.Add(r)
    for text, x, y, size in LABELS:
        t = pcbnew.PCB_TEXT(b)
        t.SetText(text), t.SetPosition(P(x, y)), t.SetLayer(pcbnew.F_SilkS)
        t.SetTextSize(VECTOR2I(FromMM(size), FromMM(size))), t.SetTextThickness(FromMM(size * 0.15))
        b.Add(t)
    zone(b, "GND", In1_Cu, FULL)
    for ref, (x, y, _, *side) in PLACE.items():
        if ref[0] == "U" and len(ref) == 3:  # nothing under the sensors
            keepout(b, B_Cu if side else F_Cu, x, y)
    b.Save(PCB)
    assert pcbnew.ExportSpecctraDSN(b, DSN)


def zone(b, net, layer, pts, prio=0):
    z = pcbnew.ZONE(b)
    z.SetLayer(layer), z.SetNet(b.FindNet(net)), z.SetAssignedPriority(prio)
    z.Outline().NewOutline()
    for x, y in pts:
        z.Outline().Append(P(x, y))
    z.SetLocalClearance(FromMM(0.2)), z.SetMinThickness(FromMM(0.2))
    z.SetThermalReliefGap(FromMM(0.2)), z.SetThermalReliefSpokeWidth(FromMM(0.25))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z)


def keepout(b, layer, x, y, w=0.7, h=0.45):
    z = pcbnew.ZONE(b)
    z.SetIsRuleArea(True), z.SetLayer(layer)
    z.SetDoNotAllowTracks(True), z.SetDoNotAllowVias(True), z.SetDoNotAllowCopperPour(True)
    z.SetDoNotAllowPads(False), z.SetDoNotAllowFootprints(False)
    z.Outline().NewOutline()
    for dx, dy in ((-w, -h), (w, -h), (w, h), (-w, h)):
        z.Outline().Append(P(x + dx, y + dy))
    b.Add(z)


def finish():
    b = pcbnew.LoadBoard(PCB)
    assert pcbnew.ImportSpecctraSES(b, SES)
    for layer in (F_Cu, B_Cu):
        zone(b, "GND", layer, FULL)
    zone(b, "3V3", In2_Cu, FULL)
    zone(b, "3V3_IMU", In2_Cu, [(8.5, 14), (41.3, 14), (41.3, 7.5), (49.6, 7.5), (49.6, 27.4), (16.5, 27.4), (16.5, 34), (8.5, 34)], 1)
    b.BuildConnectivity()
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(PCB)


if __name__ == "__main__":
    {"place": place, "finish": finish}[sys.argv[1]]()
