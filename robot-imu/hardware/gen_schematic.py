#!/usr/bin/env python3
"""Generate robot_imu.kicad_sch from the netlist below (needs the KiCad 9 stock libraries).

Edit PARTS and re-run; connections are global labels placed on each pin.
"""
import re
import os
import uuid
from pathlib import Path

LIB = Path(os.environ.get("KICAD_SYMBOLS", "/usr/share/kicad/symbols"))
OUT = Path(__file__).with_name("robot_imu.kicad_sch")
NS = uuid.UUID("5b0f6a52-6f0e-4c1c-9a57-2f1f0f3b6c11")
uid = lambda s: str(uuid.uuid5(NS, s))


# ---- minimal s-expression reader / writer ----
class Q(str):
    """quoted string"""


def parse(text):
    stack = [[]]
    for m in re.finditer(r'"((?:\\.|[^"\\])*)"|([()])|([^\s()"]+)', text):
        q, par, atom = m.groups()
        if par == "(":
            stack.append([])
        elif par == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(Q(q) if q is not None else atom)
    return stack[0][0]


def dump(x, ind=0):
    if isinstance(x, list):
        if all(not isinstance(i, list) for i in x):
            return "(" + " ".join(dump(i) for i in x) + ")"
        pad = "\n" + "\t" * (ind + 1)
        return "(" + "".join((pad if isinstance(i, list) else " " if n else "") + dump(i, ind + 1)
                             for n, i in enumerate(x)) + "\n" + "\t" * ind + ")"
    return f'"{x}"' if isinstance(x, Q) else str(x)


_libs = {}


def load(lib):
    if lib not in _libs:
        tree = parse((LIB / f"{lib}.kicad_sym").read_text())
        _libs[lib] = {s[1]: s for s in tree if isinstance(s, list) and s[0] == "symbol"}
    return _libs[lib]


def flat(lib_id):
    """Library symbol with any 'extends' parent merged in."""
    lib, name = lib_id.split(":")
    sym = load(lib)[name]
    ext = next((i[1] for i in sym if isinstance(i, list) and i[0] == "extends"), None)
    if ext:
        parent = flat(f"{lib}:{ext}")
        props = {i[1]: i for i in sym if isinstance(i, list) and i[0] == "property"}
        out = ["symbol", Q(lib_id)]
        for i in parent[2:]:
            if i[0] == "property":
                i = props.pop(i[1], i)
            elif i[0] == "symbol":
                i = [i[0], Q(name + i[1][len(ext):])] + i[2:]
            out.append(i)
        return out
    return ["symbol", Q(lib_id)] + sym[2:]


def pins(sym):
    for u in sym:
        if isinstance(u, list) and u[0] == "symbol":
            for p in u:
                if isinstance(p, list) and p[0] == "pin":
                    g = {i[0]: i for i in p if isinstance(i, list)}
                    yield g["number"][1], *(float(v) for v in g["at"][1:4]), p[1], g["name"][1]


# ---- circuit: ref: (symbol, value, footprint, LCSC, (x, y) mm, {pin: net}) ----
R, C = "Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0603_1608Metric"
C10 = "Capacitor_SMD:C_0805_2012Metric"
R04, C04 = "Resistor_SMD:R_0402_1005Metric", "Capacitor_SMD:C_0402_1005Metric"
SOT5 = "Package_TO_SOT_SMD:SOT-23-5"
GH = "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal"
GHS = "Connector_Generic_MountingPin:Conn_01x04_MountingPin"
SOD = "Diode_SMD:D_SOD-123"
CAN = {"1": "5V_BUS", "2": "CANH", "3": "CANL", "4": "GND", "MP": "GND"}

PARTS = {
    "U1": ("MCU_ST_STM32G4:STM32G431CBTx", "STM32G431CBT6", "Package_QFP:LQFP-48_7x7mm_P0.5mm", "C529355", (200, 95), {
        "1": "3V3", "24": "3V3", "36": "3V3", "48": "3V3", "20": "3V3", "21": "3V3",
        "19": "GND", "23": "GND", "35": "GND", "47": "GND",
        "5": "OSC_IN", "6": "OSC_OUT", "7": "NRST",
        "10": "UART_TX_MCU", "11": "UART_RX_MCU",
        # SPI1 = main board sensors, SPI2 = sensor board (through J6); each CS selects one of each, read in parallel by DMA
        "13": "SCK_T", "14": "MISO_T", "15": "MOSI_T", "27": "SCK_B", "28": "MISO_B", "29": "MOSI_B",
        "12": "CS0", "16": "CS1", "17": "CS2", "18": "CS3", "22": "CS4", "25": "CS5", "26": "CS6", "39": "CS7",
        "30": "IMU_SYNC", "44": "IMU_INT", "8": "LED_STAT", "9": "LED_ERR",
        "33": "USB_DM", "34": "USB_DP", "37": "SWDIO", "38": "SWCLK",
        "42": "BTN", "45": "CAN_RX", "46": "CAN_TX"}),
    "U3": ("Interface_CAN_LIN:TCAN334G", "TCAN334GDR", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "C189939", (320, 115), {
        "1": "CAN_TX", "4": "CAN_RX", "5": "GND", "8": "GND", "3": "3V3", "2": "GND", "7": "CANH", "6": "CANL"}),
    "U4": ("Regulator_Linear:LP5907MFX-3.3", "LP5907MFX-3.3/NOPB", SOT5, "C80670", (90, 45),
           {"1": "5V_SYS", "2": "GND", "3": "5V_SYS", "5": "3V3"}),
    "U5": ("Regulator_Linear:LP5907MFX-3.3", "LP5907MFX-3.3/NOPB", SOT5, "C80670", (90, 80),
           {"1": "5V_SYS", "2": "GND", "3": "5V_SYS", "5": "3V3_IMU"}),
    "U6": ("Power_Protection:USBLC6-2SC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6", "C2827654", (95, 215),
           {"1": "USB_DP", "6": "USB_DP", "3": "USB_DM", "4": "USB_DM", "2": "GND", "5": "VBUS"}),
    "J1": (GHS, "CAN_A", GH, "C189895", (385, 55), CAN),
    "J2": (GHS, "CAN_B", GH, "C189895", (385, 90), CAN),
    "J3": (GHS, "UART", GH, "C189895", (385, 125),
           {"1": "5V_UART", "2": "UART_TX", "3": "UART_RX", "4": "GND", "MP": "GND"}),
    "J4": ("Connector:USB_C_Receptacle_USB2.0_16P", "USB-C", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948", (40, 215), {
        **{p: "GND" for p in ("A1", "A12", "B1", "B12", "S1")}, **{p: "VBUS" for p in ("A4", "A9", "B4", "B9")},
        "A5": "CC1", "B5": "CC2", "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DM", "B7": "USB_DM"}),
    "J5": ("Connector_Generic:Conn_01x05", "SWD", "Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Vertical", "", (385, 160),
           {"1": "3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}),
    "D1": ("Device:D_Schottky", "B5819W", SOD, "C8598", (35, 35), {"1": "5V_SYS", "2": "5V_BUS"}),
    "D2": ("Device:D_Schottky", "B5819W", SOD, "C8598", (35, 50), {"1": "5V_SYS", "2": "5V_UART"}),
    "D3": ("Device:D_Schottky", "B5819W", SOD, "C8598", (35, 65), {"1": "5V_SYS", "2": "VBUS"}),
    "D4": ("Device:D_Zener", "SMF5.0A", "Diode_SMD:D_SOD-123F", "C193402", (35, 80), {"1": "5V_BUS", "2": "GND"}),
    "D5": ("@CANTVS", "PESD2CAN", "Package_TO_SOT_SMD:SOT-23", "C907830", (320, 165), {"1": "CANH", "2": "CANL", "3": "GND"}),
    "D6": ("Device:LED", "RED STAT", "LED_SMD:LED_0603_1608Metric", "C2286", (200, 185), {"1": "GND", "2": "LED_STAT_A"}),
    "D7": ("Device:LED", "RED ERR", "LED_SMD:LED_0603_1608Metric", "C2286", (200, 200), {"1": "GND", "2": "LED_ERR_A"}),
    "Y1": ("Device:Crystal_GND24", "8MHz 10pF", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", "C400090", (145, 215),
           {"1": "OSC_IN", "3": "OSC_OUT", "2": "GND", "4": "GND"}),
    "SW1": ("Switch:SW_Push", "BOOT/CAL", "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A", "C318884", (200, 215), {"1": "BTN", "2": "GND"}),
    "JP1": ("Jumper:SolderJumper_2_Open", "CAN_TERM", "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm", "", (320, 185),
            {"1": "CANH", "2": "TERM"}),
}
for i in range(1, 17):  # H1-4 main, H5-8 sensor board, H9-16 universal boards
    PARTS[f"H{i}"] = ("Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", "",
                      (435 + 15 * ((i - 1) % 8), 200 + 20 * ((i - 1) // 8)), {})

# Board-to-board header. The sensor board hangs under the main board, turned over about the x axis, so its
# header is upside down: J6 pin n meets J7 pin 16 - n (odd) or 18 - n (even). Nets named B_* are on the sensor board.
HDR = {1: "GND", 2: "3V3_IMU", 3: "MISO_B", 4: "IMU_SYNC", 5: "MOSI_B", 6: "CS0", 7: "GND", 8: "CS1",
       9: "SCK_B", 10: "CS2", 11: "GND", 12: "CS3", 13: "CS7", 14: "CS4", 15: "CS6", 16: "CS5"}
ON_B = lambda net: {"3V3_IMU": "B_3V3", "IMU_SYNC": "B_SYNC"}.get(net, "B_" + net.removesuffix("_B"))
HDR_FP = "Connector_PinHeader_2.54mm:PinHeader_2x08_P2.54mm_Vertical"
PARTS["J6"] = ("Connector_Generic:Conn_02x08_Odd_Even", "TO SENSOR BOARD", HDR_FP, "", (470, 120),
               {str(n): net for n, net in HDR.items()})
PARTS["J7"] = ("Connector_Generic:Conn_02x08_Odd_Even", "TO MAIN BOARD", HDR_FP, "", (535, 120),
               {str((16 if n % 2 else 18) - n): ON_B(net) for n, net in HDR.items()})


def bank(prefix, sym, fp, x0, y0, items, cols):
    for n, (val, lcsc, a, b) in enumerate(items):
        PARTS[f"{prefix}{n + 1}"] = (sym, val, fp if val != "10u" else C10, lcsc,
                                     (x0 + 24 * (n % cols), y0 + (34 if prefix == "R" else 27) * (n // cols)), {"1": a, "2": b})


bank("R", "Device:R", R, 170, 238, [
    ("120", "C22787", "TERM", "CANL"),
    ("120", "C22787", "UART_TX_MCU", "UART_TX"), ("120", "C22787", "UART_RX_MCU", "UART_RX"),
    ("5.1k", "C23186", "CC1", "GND"), ("5.1k", "C23186", "CC2", "GND"),
    ("1k", "C21190", "LED_STAT", "LED_STAT_A"), ("1k", "C21190", "LED_ERR", "LED_ERR_A")], 7)
U100, U1, U10 = ("100n", "C1525"), ("1u", "C52923"), ("10u", "C15850")
bank("C", "Device:C", C04, 25, 105, [
    (*U10, "5V_SYS", "GND"), (*U1, "5V_SYS", "GND"), (*U10, "3V3", "GND"), (*U1, "3V3_IMU", "GND"),
    (*U100, "3V3_IMU", "GND"), (*U100, "3V3", "GND"), (*U100, "3V3", "GND"), (*U100, "3V3", "GND"),
    (*U100, "3V3", "GND"), (*U1, "3V3", "GND"), (*U100, "3V3", "GND"), (*U100, "3V3", "GND"),
    (*U100, "NRST", "GND"), ("12p", "C1547", "OSC_IN", "GND"), ("12p", "C1547", "OSC_OUT", "GND")], 5)

# 16 sensors: U10-U17 on the main board, U20-U27 on the sensor board (z axis reversed once stacked)
LGA = "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y"
for i in range(16):
    side, k = "TB"[i // 8], i % 8
    on = ON_B if side == "B" else lambda net: net
    ref, x, y = f"U{10 + 10 * (i // 8) + k}", 40 + 66 * k, 300 + 58 * (i // 8)
    PARTS[ref] = ("Sensor_Motion:LSM6DSM", "LSM6DSV16XTR", LGA, "C5267406", (x, y), {
        "1": on(f"MISO_{side}"), "14": on(f"MOSI_{side}"), "13": on(f"SCK_{side}"), "12": on(f"CS{k}"), "9": f"SYNC{i}",
        **{p: on("GND") for p in "2367"}, "5": on("3V3_IMU"), "8": on("3V3_IMU"),
        **({"4": "IMU_INT"} if i == 0 else {})})
    PARTS[f"C{20 + i}"] = ("Device:C", "100n", C04, "C1525", (x + 27, y), {"1": on("3V3_IMU"), "2": on("GND")})
    # INT2 is an output until ODR-triggered mode is configured; the resistor limits contention
    PARTS[f"RS{i + 1}"] = ("Device:R", "1k", R04, "C11702", (x + 27, y + 29), {"1": on("IMU_SYNC"), "2": f"SYNC{i}"})
PARTS["C36"] = ("Device:C", "1u", C04, "C52923", (560, 358), {"1": "B_3V3", "2": "B_GND"})
bank("RP", "Device:R", R04, 420, 60, [("10k", "C25744", "3V3_IMU", f"CS{k}") for k in range(8)], 4)
for i, net in enumerate(["5V_BUS", "5V_UART", "VBUS", "5V_SYS", "GND", "B_3V3", "B_GND"]):
    PARTS[f"#FLG{i + 1}"] = ("power:PWR_FLAG", "PWR_FLAG", "", "", (30 + 20 * i, 20), {"1": net})

CANTVS = parse('''(symbol "robot_imu:PESD2CAN" (pin_names (offset 0.5)) (exclude_from_sim no) (in_bom yes) (on_board yes)
 (property "Reference" "D" (at 0 6.35 0) (effects (font (size 1.27 1.27))))
 (property "Value" "PESD2CAN" (at 0 -6.35 0) (effects (font (size 1.27 1.27))))
 (symbol "PESD2CAN_1_1" (rectangle (start -5.08 5.08) (end 5.08 -5.08) (stroke (width 0.254) (type default)) (fill (type background)))
 (pin passive line (at -7.62 2.54 0) (length 2.54) (name "IO1" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
 (pin passive line (at -7.62 -2.54 0) (length 2.54) (name "IO2" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
 (pin passive line (at 7.62 0 180) (length 2.54) (name "GND" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27)))))))''')

snap = lambda v: round(round(v / 1.27) * 1.27, 2)
FONT = ["effects", ["font", ["size", "1.27", "1.27"]]]


def main():
    root = uid("root")
    libsyms, body, seen = {}, [], set()
    for ref, (lib_id, value, fp, lcsc, (x, y), nets) in PARTS.items():
        sym = CANTVS if lib_id == "@CANTVS" else flat(lib_id)
        lib_id = sym[1]
        if lib_id.endswith("LSM6DSM"):  # INT2 is used as the sync input; supplies are mistyped in the library
            kinds = {"9": "input", "5": "power_in", "8": "power_in"}
            for p in (p for unit in sym if isinstance(unit, list) for p in unit):
                if isinstance(p, list) and p[0] == "pin":
                    num = next(i[1] for i in p if isinstance(i, list) and i[0] == "number")
                    p[1] = kinds.get(num, p[1])
        libsyms[lib_id] = sym
        x, y = snap(x), snap(y)
        plist = list(pins(sym))
        missing = set(nets) - {p[0] for p in plist}
        assert not missing, (ref, missing)
        xs, ys = [p[1] for p in plist] or [0], [p[2] for p in plist] or [0]
        horizontal = lib_id.startswith("Device:") and lib_id not in ("Device:R", "Device:C")
        ic = ref[0] in "UJ"
        rx, ry = (x, y - max(ys) - (15 if ref == "U6" or len(ref) == 3 and ref[0] == "U" else 9)) if ic else (x, y - 5) if horizontal else (x + 3, y - 1.27)
        vx, vy = (x, ry + 2.2) if ic else (x, y + 5) if horizontal else (x + 3, y + 1.27)
        if ref[0] in "HS" or ref == "JP1" or ref == "D5":
            rx, ry, vx, vy = x, y - 7.6, x, y + 7.6
        hide = [["hide", "yes"]]
        prop = lambda k, v, px, py, h=(): ["property", Q(k), Q(v), ["at", px, py, "0"],
                                           FONT + ([["justify", "left"]] if rx != x else []) + list(h)]
        flag = ref[0] == "#"
        inst = ["symbol", ["lib_id", lib_id], ["at", x, y, "0"], ["unit", "1"], ["exclude_from_sim", "no"],
                ["in_bom", "no" if ref[0] in "#H" or ref == "JP1" else "yes"], ["on_board", "yes"], ["dnp", "no"], ["uuid", Q(uid(ref))],
                prop("Reference", ref, rx, round(ry, 2), hide if flag else ()),
                prop("Value", value, vx, round(vy, 2), hide if flag else ()),
                prop("Footprint", fp, x, y, hide), prop("Datasheet", "", x, y, hide), prop("LCSC", lcsc, x, y, hide)]
        for num, *_ in plist:
            inst.append(["pin", Q(num), ["uuid", Q(uid(f"{ref}.{num}"))]])
        inst.append(["instances", ["project", Q("robot_imu"), ["path", Q(f"/{root}"), ["reference", Q(ref)], ["unit", "1"]]]])
        body.append(inst)
        for num, px, py, ang, kind, _ in plist:
            ax, ay = round(x + px, 2), round(y - py, 2)
            net = nets.get(num)
            if (ax, ay, net) in seen:      # stacked pins share one label
                continue
            seen.add((ax, ay, net))
            if net is None:
                if kind != "no_connect":
                    body.append(["no_connect", ["at", ax, ay], ["uuid", Q(uid(f"nc{ref}.{num}"))]])
                continue
            rot = {0: 180, 180: 0, 90: 270, 270: 90}[int(ang)]
            body.append(["global_label", Q(net), ["shape", "passive"], ["at", ax, ay, str(rot)],
                         FONT + [["justify", "left" if rot in (0, 90) else "right"]], ["uuid", Q(uid(f"l{ref}.{num}"))]])
    sch = ["kicad_sch", ["version", "20250114"], ["generator", Q("gen_schematic")], ["generator_version", Q("9.0")],
           ["uuid", Q(root)], ["paper", Q("A2")],
           ["title_block", ["title", Q("Robot IMU (16x LSM6DSV16X + STM32G431)")], ["rev", Q("0.1")]],
           ["lib_symbols", *libsyms.values()], *body,
           ["sheet_instances", ["path", Q("/"), ["page", Q("1")]]], ["embedded_fonts", "no"]]
    OUT.write_text(dump(sch) + "\n")
    print(OUT, len(PARTS), "parts")


if __name__ == "__main__":
    main()
