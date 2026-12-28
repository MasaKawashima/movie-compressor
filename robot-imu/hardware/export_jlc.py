#!/usr/bin/env python3
"""Write JLCPCB Economic PCBA files to hardware/fab/: gerbers.zip, bom.csv, cpl.csv, hand_solder.csv."""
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


def write(name, header, rows):
    with open(FAB / name, "w", newline="") as f:
        csv.writer(f).writerows([header, *rows])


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
        ref, lcsc = fp.GetReference(), fp.GetFieldText("LCSC")
        key = (fp.GetFPIDAsString().split(":")[1], lcsc)
        value[key] = value.get(key, fp.GetValue())
        if ref[0] in "UJ" and fp.IsExcludedFromPosFiles():
            hand[key].append(ref)
        elif lcsc:
            assert not fp.IsFlipped(), f"{ref}: Economic assembly is single-sided"
            smt[key].append(ref)
            p = fp.GetPosition()
            cpl.append([ref, f"{pcbnew.ToMM(p.x):.3f}mm", f"{-pcbnew.ToMM(p.y):.3f}mm", "Top", f"{fp.GetOrientationDegrees() % 360:.0f}"])
    rows = lambda d: [[value[k], ",".join(r), *k, len(r)] for k, r in d.items()]
    write("bom.csv", ["Comment", "Designator", "Footprint", "JLCPCB Part #", "Qty"], rows(smt))
    write("hand_solder.csv", ["Comment", "Designator", "Footprint", "LCSC", "Qty"], rows(hand))
    write("cpl.csv", ["Designator", "Mid X", "Mid Y", "Layer", "Rotation"], cpl)
    print(f"{len(cpl)} parts, {len(smt)} BOM lines for JLCPCB; {sum(map(len, hand.values()))} by hand")


if __name__ == "__main__":
    main()
