#!/usr/bin/env python3
"""Write JLCPCB Standard PCBA files to hardware/fab/: gerbers.zip, bom.csv, cpl.csv, hand_solder.csv."""
import csv
import shutil
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

import pcbnew

HERE = Path(__file__).parent
PCB, FAB = HERE / "robot_imu.kicad_pcb", HERE / "fab"
LAYERS = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts"

# JLCPCB places its own library footprint, whose 0 degree and origin differ from KiCad's for these parts:
# LCSC number -> (degrees to add, library origin x, y in the KiCad footprint frame, mm, y down).
# Measured by overlaying the pads of the EasyEDA/LCSC library footprint, 2026-12-28. Any other part number
# of the same package may need different values.
JLC = {
    "C5267406": (180, 0, 0),     # U10-U27 LSM6DSV16X
    "C529355": (270, 0, 0),      # U1 STM32G431CBT6
    "C189939": (270, 0, 0),      # U3 TCAN334GDR
    "C80670": (180, 0, 0),       # U4, U5 LP5907
    "C2827654": (270, 0, 0),     # U6 USBLC6-2SC6
    "C907830": (180, 0, 0),      # D5 PESD2CAN
    "C189895": (0, 0, -0.25),    # J1-J3 JST GH
    "C165948": (0, 0, -1.57),    # J4 USB-C
}


def write(name, header, rows):
    with open(FAB / name, "w", newline="") as f:
        csv.writer(f).writerows([header, *rows])


def rotated(x, y, angle):
    c, s = angle.Cos(), angle.Sin()  # counterclockwise with y down
    return pcbnew.VECTOR2I_MM(x * c + y * s, y * c - x * s)


def main():
    FAB.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for args in (["gerbers", "--layers", LAYERS, "--subtract-soldermask", "--no-x2"],
                     ["drill", "--format", "excellon", "--excellon-separate-th"]):
            subprocess.run(["kicad-cli", "pcb", "export", *args, "-o", tmp + "/", str(PCB)], check=True, stdout=subprocess.DEVNULL)
        shutil.make_archive(str(FAB / "gerbers"), "zip", tmp)

    smt, hand, value, cpl = defaultdict(list), defaultdict(list), {}, []
    board = pcbnew.LoadBoard(str(PCB))
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        if fp.GetAttributes() & pcbnew.FP_BOARD_ONLY:  # universal boards, fiducials
            continue
        ref, lcsc = fp.GetReference(), fp.GetFieldText("LCSC")
        key = (fp.GetFPIDAsString().split(":")[1], lcsc)
        value[key] = value.get(key, fp.GetValue())
        if ref[0] == "J" and ref != "JP1" and not lcsc:
            hand[key].append(ref)
        elif lcsc:
            assert not fp.IsFlipped(), f"{ref}: the design is single-sided"
            smt[key].append(ref)
            turn, x, y = JLC.get(lcsc, (0, 0, 0))
            p = fp.GetPosition() + rotated(x, y, fp.GetOrientation())
            cpl.append([ref, f"{pcbnew.ToMM(p.x):.3f}mm", f"{-pcbnew.ToMM(p.y):.3f}mm", "Top", f"{(fp.GetOrientationDegrees() + turn) % 360:.0f}"])
    rows = lambda d: [[value[k], ",".join(r), *k, len(r)] for k, r in d.items()]
    write("bom.csv", ["Comment", "Designator", "Footprint", "JLCPCB Part #", "Qty"], rows(smt))
    write("hand_solder.csv", ["Comment", "Designator", "Footprint", "LCSC", "Qty"], rows(hand))
    write("cpl.csv", ["Designator", "Mid X", "Mid Y", "Layer", "Rotation"], cpl)
    print(f"{len(cpl)} parts, {len(smt)} BOM lines for JLCPCB; {sum(map(len, hand.values()))} by hand")


if __name__ == "__main__":
    main()
