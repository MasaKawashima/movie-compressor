#!/usr/bin/env python3
"""Place the parts of gen_schematic.py on one 100 x 100 mm, 4-layer board that is sawn into four 49 x 49 mm boards.

  main board | sensor board      2 mm between boards is lost to the saw. No slots and no V-cuts: with them
  -----------+-------------      JLCPCB counts four designs. All parts are on the top side.
  universal  | universal

The main board lies upside down on the panel: J1 and J3 (CAN, UART) face the saw line, USB-C the panel edge. Parts keep
5 mm from the left and right panel edges, where the assembly machine holds it.

  gen_pcb.py place  -> robot_imu.kicad_pcb (unrouted) + robot_imu.dsn for the autorouter
  gen_pcb.py finish -> imports robot_imu.ses, pours ground, saves robot_imu.kicad_pcb
Both overwrite the board: hand edits in KiCad are lost. robot_imu.kicad_pcb is ahead of robot_imu.ses: the second CAN
connector (J2) was removed from the routed board by hand, so route again after `place`. Layers: F signal / In1 GND / In2 signal + 3V3 pours / B signal.
"""
import sys
from pathlib import Path

import pcbnew
from pcbnew import B_Cu, F_Cu, In1_Cu, In2_Cu, FromMM, VECTOR2I

from gen_schematic import PARTS, flat, pins as lib_pins, uid

HERE = Path(__file__).parent
PCB, DSN, SES = (str(HERE / f"robot_imu.{e}") for e in ("kicad_pcb", "dsn", "ses"))
FPLIB = "/usr/share/kicad/footprints"
SIZE, OX, OY = 100, 100, 50  # panel size and position on the drawing sheet
W, STEP = 49, 51  # one board, and the distance to the next one
turned = lambda x, y: (W - x, W - y) if x < W and y < W else (x, y)  # main board to panel
P = lambda x, y: VECTOR2I(FromMM(OX + x), FromMM(OY + y))

# ref: (x, y, rotation) in mm, y down. Main board: from its own top-left corner, others: from the panel's
PLACE = {
    "J1": (15.8, 3.5, 180), "J3": (40.7, 3.5, 180),  # 12.4 mm wide each
    "J4": (13, 45.3, 0), "J5": (21.8, 46.3, 90), "SW1": (38, 45.4, 0),
    "U3": (11.5, 10.8, 0), "C11": (6.7, 11.4, 270), "D5": (18, 9.5, 0), "JP1": (22, 8.6, 0), "R1": (22, 11.2, 0),
    "D4": (27, 8.5, 0), "D1": (27, 11.3, 0), "D2": (32.2, 8.5, 0), "C1": (32.2, 11.3, 0),
    "U4": (37.1, 9.2, 0), "C3": (37.1, 12.3, 0), "U5": (41.4, 10, 0), "C2": (41.4, 12.5, 0),
    "C4": (41.4, 13.6, 0), "C5": (41.4, 14.7, 0), "D3": (7.6, 37, 90),
    "U1": (24.5, 35, 180), "U6": (13, 36.6, 90), "R4": (9.8, 37.7, 90), "R5": (16.2, 37.9, 90),
    "Y1": (33.5, 35.8, 90), "C14": (36.5, 34.5, 90), "C15": (36.5, 37.1, 90), "C13": (31.7, 31.6, 0),
    "R2": (36, 29.8, 0), "R3": (36, 31.5, 0),
    "D6": (39.2, 37, 0), "R6": (42.4, 37, 0), "D7": (39.2, 39, 0), "R7": (42.4, 39, 0),
    "C7": (21.3, 28.8, 90), "C12": (23.4, 28.8, 90), "C10": (24.4, 28.8, 90),  # VDD, VDDA, VREF+
    "C8": (18.2, 37.2, 90), "C9": (27.2, 41.2, 0), "C6": (30.6, 38.2, 90),    # VDD, VDD, VBAT
    "J6": (2, 14.2, 0), "J7": (STEP + 2, W - 14.2 - 7 * 2.54, 0), "C36": (STEP + 8, 14, 0),
}
for n in range(16):
    PLACE[f"H{n + 1}"] = (n // 4 % 2 * STEP + 3 + 43 * (n % 2), n // 8 * STEP + 3 + 43 * (n % 4 // 2), 0)
for k in range(8):
    PLACE[f"RP{k + 1}"] = (11.5 + 2.3 * (k // 4), 30 + 1.1 * (k % 4), 0)
    x, y = 11 + 9 * (k % 4), 18.5 + 6.5 * (k // 4)
    # The sensor board is turned over about the x axis (rimu::kBottomSide), which puts each sensor below its twin
    PLACE[f"U{10 + k}"], PLACE[f"U{20 + k}"] = (x, y, 0), (STEP + x, W - y, 0)
    PLACE[f"C{20 + k}"], PLACE[f"RS{1 + k}"] = (x + 4.5, y - 0.55, 0), (x + 4.5, y + 0.55, 0)
    PLACE[f"C{28 + k}"], PLACE[f"RS{9 + k}"] = (STEP + x + 4.5, W - y - 0.55, 0), (STEP + x + 4.5, W - y + 0.55, 0)
FIDUCIALS = (43, 30), (STEP + 43, 8), (STEP + 43, 41)

M = 0.5  # copper to board edge
square = lambda x: [(x + M, M), (x + W - M, M), (x + W - M, W - M), (x + M, W - M)]
MAIN, SENSOR = square(0), square(STEP)
LABELS = [  # text, x, y, size. J1 and J3 are rotated: pin 1 (5V) is the rightmost pin
    *((text, PLACE[ref][0] - dx, 6.75 if dx < 9 else 6.95, 0.8) for ref, names in (("J1", "5V H L G CAN"), ("J3", "5V T R G UART"))
      for text, dx in zip(names.split(), (0, 2.5, 5, 7.5, 9.6))),
    ("3V3 DIO CLK RST GND", 26.9, 44, 0.8), ("5V ONLY", 3.7, 9, 0.8), ("TERM", 22, 12.8, 0.8),
    ("robot imu 0.2", 43, 32.4, 0.8), ("X ->", 43, 34.4, 1.0),
    ("robot imu 0.2 sensor board", STEP + 24.5, 6, 1.0), ("mount under the main board, parts facing down", STEP + 24.5, 41, 0.8),
    ("header sides together", STEP + 24.5, 43, 0.8), ("X ->", STEP + 24.5, 10, 1.0),
    ("CUT", 50, 12, 0.8), ("CUT", 50, 37, 0.8), ("CUT", 50, 75, 0.8), ("CUT", 25, 50, 0.8), ("CUT", 75, 50, 0.8)]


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
    for name, width, members in (("5V", 0.4, ("5V_BUS", "5V_SYS", "5V_UART")), ("USB5V", 0.3, ("VBUS",)), ("3V3", 0.25, ("3V3", "3V3_IMU", "B_3V3"))):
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
        fp = pcbnew.FootprintLoad(f"{FPLIB}/{lib}.pretty", name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        if ref[0] == "H" or ref in ("J1", "J3"):  # exact outlines: the connectors just fit beside the screw heads
            for g in [g for g in fp.GraphicalItems() if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd)
                      or ref[0] == "J" and g.GetLayer() == pcbnew.F_SilkS and g.GetBoundingBox().GetBottom() > FromMM(3.2)]:  # past the edge
                fp.Delete(g)
            c = pcbnew.PCB_SHAPE(fp, pcbnew.SHAPE_T_CIRCLE if ref[0] == "H" else pcbnew.SHAPE_T_RECT)
            c.SetStart(pcbnew.VECTOR2I_MM(0, 0) if ref[0] == "H" else pcbnew.VECTOR2I_MM(-2.45, -2.35))
            c.SetEnd(pcbnew.VECTOR2I_MM(2.75, 0) if ref[0] == "H" else pcbnew.VECTOR2I_MM(9.95, 9.25))
            c.SetLayer(pcbnew.F_CrtYd), c.SetWidth(FromMM(0.05))
            fp.Add(c)
        fp.SetReference(ref), fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH(f"/{uid(ref)}"))
        fp.SetField("LCSC", lcsc)
        fp.GetFieldByName("LCSC").SetVisible(False)
        names = {} if sym[0] == "@" else {p[0]: p[5] for p in lib_pins(flat(sym))}
        x, y, rot = PLACE[ref]
        rot += 180 * (turned(x, y) != (x, y))
        b.Add(fp)
        fp.SetPosition(P(*turned(x, y)))
        fp.SetOrientationDegrees(rot)
        fp.Reference().SetVisible(False)
        if ref[0] == "J" and not lcsc:  # pin headers are soldered by hand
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
        t.SetText(text), t.SetPosition(P(*turned(x, y))), t.SetLayer(pcbnew.F_SilkS)
        t.SetKeepUpright(False), t.SetTextAngleDegrees(180 * (turned(x, y) != (x, y)))
        if text == "CUT" and x == 50:
            t.SetTextAngleDegrees(90)
        t.SetTextSize(VECTOR2I(FromMM(size), FromMM(size))), t.SetTextThickness(FromMM(size * 0.15))
        b.Add(t)
    for layer in (pcbnew.F_SilkS, pcbnew.B_SilkS):
        for a in (W, STEP):
            line(b, layer, (a, 0.7), (a, SIZE - 0.7)), line(b, layer, (0.7, a), (SIZE - 0.7, a))
    for n, (x, y) in enumerate(FIDUCIALS):
        fp = pcbnew.FootprintLoad(f"{FPLIB}/Fiducial.pretty", "Fiducial_1mm_Mask2mm")
        fp.SetFPID(pcbnew.LIB_ID("Fiducial", "Fiducial_1mm_Mask2mm"))
        board_only(b, fp, f"FID{n + 1}", *turned(x, y))
    for n in range(2):
        universal(b, f"UB{n + 1}", n * STEP, STEP)
    zone(b, "GND", In1_Cu, MAIN), zone(b, "B_GND", In1_Cu, SENSOR)
    for x0, y0, x1, y1 in ((W - M, 0, STEP + M, STEP), (0, W - M, SIZE, SIZE)):  # saw line, universal boards
        keepout(b, (F_Cu, In1_Cu, In2_Cu, B_Cu), (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2)
    for ref, (x, y, _) in PLACE.items():
        if ref[0] == "U" and len(ref) == 3:  # nothing under the sensors
            keepout(b, (F_Cu,), *turned(x, y))
    b.Save(PCB)
    assert pcbnew.ExportSpecctraDSN(b, DSN)


def line(b, layer, start, end):
    s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(P(*start)), s.SetEnd(P(*end)), s.SetLayer(layer), s.SetWidth(FromMM(0.15))
    b.Add(s)


def board_only(b, fp, ref, x, y):
    """Add a footprint that is not in the schematic."""
    fp.SetReference(ref), fp.Reference().SetVisible(False), fp.Value().SetVisible(False)
    fp.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    b.Add(fp)
    fp.SetPosition(P(x, y))


def universal(b, ref, x0, y0, n=18, pitch=2.54):
    """One footprint of n x n unconnected plated holes, leaving room for M3 screw heads in the corners."""
    fp = pcbnew.FOOTPRINT(b)
    fp.SetFPID(pcbnew.LIB_ID("robot_imu", "Universal_49x49mm"))
    first = (W - (n - 1) * pitch) / 2
    for i in range(n):
        for j in range(n):
            x, y = first + pitch * i, first + pitch * j
            if min(abs(x - 3), abs(x - 46)) ** 2 + min(abs(y - 3), abs(y - 46)) ** 2 < 4.4 ** 2:
                continue
            pad = pcbnew.PAD(fp)
            pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH), pad.SetLayerSet(pad.PTHMask()), pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
            pad.SetSize(VECTOR2I(FromMM(1.8), FromMM(1.8))), pad.SetDrillSize(VECTOR2I(FromMM(1.0), FromMM(1.0)))
            pad.SetPosition(VECTOR2I(FromMM(x), FromMM(y)))
            fp.Add(pad)
    board_only(b, fp, ref, x0, y0)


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


def keepout(b, layers, x, y, w=0.7, h=0.45):
    z = pcbnew.ZONE(b)
    z.SetIsRuleArea(True)
    lset = pcbnew.LSET()
    for layer in layers:
        lset.AddLayer(layer)
    z.SetLayerSet(lset)
    z.SetDoNotAllowTracks(True), z.SetDoNotAllowVias(True), z.SetDoNotAllowCopperPour(True)
    z.SetDoNotAllowPads(False), z.SetDoNotAllowFootprints(False)
    z.Outline().NewOutline()
    for dx, dy in ((-w, -h), (w, -h), (w, h), (-w, h)):
        z.Outline().Append(P(x + dx, y + dy))
    b.Add(z)


def finish():
    b = pcbnew.LoadBoard(PCB)
    assert pcbnew.ImportSpecctraSES(b, SES)
    for t in b.GetTracks():  # the router leaves a few hair-thin stubs
        if t.GetClass() != "PCB_VIA" and t.GetWidth() < FromMM(0.13):
            t.SetWidth(FromMM(0.13))
    for layer in (F_Cu, B_Cu):
        zone(b, "GND", layer, MAIN), zone(b, "B_GND", layer, SENSOR)
    zone(b, "3V3", In2_Cu, MAIN), zone(b, "B_3V3", In2_Cu, SENSOR)
    zone(b, "3V3_IMU", In2_Cu, [turned(*p) for p in ((8, 14), (40.8, 14), (40.8, 7.5), (48.5, 7.5), (48.5, 27.4), (16, 27.4), (16, 34), (8, 34),
                                (8, 15.4), (3.4, 15.4), (3.4, 13), (8, 13))], 1)
    b.BuildConnectivity()
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(PCB)


if __name__ == "__main__":
    {"place": place, "finish": finish}[sys.argv[1]]()
