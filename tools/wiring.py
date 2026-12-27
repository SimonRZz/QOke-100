"""Draws the wiring diagram docs/img/wiring.svg.   python3 tools/wiring.py [file.svg]"""
import sys

W, H = 1900, 1235
out = []


def e(s):
    out.append(s)


def line(x1, y1, x2, y2, w=2, dash=None, col="#111"):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    e(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{col}" stroke-width="{w}"{d}/>')


def wire(*pts, col="#111", w=2):
    p = " ".join(f"{x},{y}" for x, y in pts)
    e(f'<polyline points="{p}" fill="none" stroke="{col}" stroke-width="{w}"/>')


def text(x, y, s, size=15, anchor="start", weight="normal", col="#111"):
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    e(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
      f'font-weight="{weight}" fill="{col}">{s}</text>')


def dot(x, y):
    e(f'<circle cx="{x}" cy="{y}" r="4" fill="#111"/>')


def box(x, y, w, h, fill="#f4f6fb", dash=None, col="#334"):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    e(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{fill}" '
      f'stroke="{col}" stroke-width="2"{d}/>')


L = 60  # length of every two-terminal part


def res(x, y, vert=False, ref="", val="", side=1):
    """Resistor from (x,y) to the right or downwards."""
    if vert:
        line(x, y, x, y + 12)
        line(x, y + 48, x, y + 60)
        e(f'<rect x="{x-7}" y="{y+12}" width="14" height="36" fill="white" stroke="#111" stroke-width="2"/>')
        a = "start" if side > 0 else "end"
        text(x + 14 * side, y + 28, ref, 14, a, "bold")
        text(x + 14 * side, y + 45, val, 14, a)
        return x, y + L
    line(x, y, x + 12, y)
    line(x + 48, y, x + 60, y)
    e(f'<rect x="{x+12}" y="{y-7}" width="36" height="14" fill="white" stroke="#111" stroke-width="2"/>')
    text(x + 30, y - 14, ref, 14, "middle", "bold")
    text(x + 30, y + 26, val, 14, "middle")
    return x + L, y


def cap(x, y, vert=False, ref="", val="", side=1):
    if vert:
        line(x, y, x, y + 26)
        line(x, y + 34, x, y + 60)
        line(x - 13, y + 26, x + 13, y + 26, 3)
        line(x - 13, y + 34, x + 13, y + 34, 3)
        a = "start" if side > 0 else "end"
        text(x + 18 * side, y + 26, ref, 14, a, "bold")
        text(x + 18 * side, y + 43, val, 14, a)
        return x, y + L
    line(x, y, x + 26, y)
    line(x + 34, y, x + 60, y)
    line(x + 26, y - 13, x + 26, y + 13, 3)
    line(x + 34, y - 13, x + 34, y + 13, 3)
    text(x + 30, y - 20, ref, 14, "middle", "bold")
    text(x + 30, y + 32, val, 14, "middle")
    return x + L, y


def ind(x, y, ref="", val="", val2=""):
    """Inductor."""
    line(x, y, x + 6, y)
    line(x + 54, y, x + 60, y)
    d = f"M{x+6},{y} " + " ".join("a6,6 0 0 1 12,0" for _ in range(4))
    e(f'<path d="{d}" fill="none" stroke="#111" stroke-width="2"/>')
    text(x + 30, y - 50, ref, 14, "middle", "bold")
    text(x + 30, y - 33, val, 13, "middle")
    if val2:
        text(x + 30, y - 16, val2, 13, "middle", col="#444")
    return x + L, y


def gnd(x, y):
    line(x, y, x, y + 10)
    line(x - 12, y + 10, x + 12, y + 10)
    line(x - 7, y + 15, x + 7, y + 15)
    line(x - 3, y + 20, x + 3, y + 20)


def coax(x, y, length=70, label="coax"):
    e(f'<rect x="{x}" y="{y-9}" width="{length}" height="18" fill="#e7ecf5" stroke="#556" '
      f'stroke-width="1.5" rx="9"/>')
    line(x - 6, y, x + length + 6, y)
    text(x + length / 2, y - 16, label, 13, "middle", col="#335")
    return x + length + 6, y


def pin(xb, y, name, side="r", length=28):
    """Pin at the edge of a block; returns its outer end."""
    if side == "r":
        line(xb, y, xb + length, y)
        text(xb - 6, y + 5, name, 13, "end")
        return xb + length, y
    line(xb - length, y, xb, y)
    text(xb + 6, y + 5, name, 13)
    return xb - length, y


def netlabel(x, y, s, side="r"):
    """Net name as a flag."""
    w = 8 * len(s) + 14
    if side == "r":
        e(f'<polygon points="{x},{y} {x+8},{y-10} {x+w},{y-10} {x+w},{y+10} {x+8},{y+10}" '
          f'fill="#fff6d6" stroke="#a80" stroke-width="1.5"/>')
        text(x + 10, y + 5, s, 13, col="#640")
    else:
        e(f'<polygon points="{x},{y} {x-8},{y-10} {x-w},{y-10} {x-w},{y+10} {x-8},{y+10}" '
          f'fill="#fff6d6" stroke="#a80" stroke-width="1.5"/>')
        text(x - 10, y + 5, s, 13, "end", col="#640")


def block(x, y, w, h, title, sub=()):
    box(x, y, w, h)
    text(x + w / 2, y + 22, title, 16, "middle", "bold")
    for i, s in enumerate(sub):
        text(x + w / 2, y + 40 + 16 * i, s, 12, "middle", col="#445")



e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="DejaVu Sans, Arial, sans-serif">')
e(f'<rect width="{W}" height="{H}" fill="white"/>')
text(30, 40, "QOKE-100 – QO-100 transceiver with ESP32-P4: wiring", 24, weight="bold")
text(30, 64, "Modules as blocks. Yellow flags = connection to the ESP32-P4 pin of that name. State: December 2026, prototype.", 14, col="#444")

# clock
block(40, 110, 190, 66, "25 MHz TCXO", ["on the Si5351C board"])
block(330, 110, 230, 240, "Si5351C", ["Etherkit breakout, 3.3 V", "steered by the GPS 1 PPS"])
text(336, 175, "XA", 13)
wire((230, 143), (280, 143), (280, 170), (330, 170))
for yy, n, l in ((290, "SDA", "GPIO7"), (315, "SCL", "GPIO8")):
    p = pin(330, yy, n, "l", 14); netlabel(p[0], p[1], l, "l")
a = pin(560, 190, "CLK0", "r", 50); text(566, 182, "32 MHz", 12, col="#335")
x, y = res(a[0], a[1], ref="R1", val="47 Ω"); x, y = cap(x, y, ref="C1", val="100 nF"); x, y = coax(x + 6, y, 60)
x, y = res(x, y, ref="R2", val="330 Ω"); x, y = cap(x, y, ref="C2", val="10 pF"); wire((x, y), (1060, y))
a = pin(560, 265, "CLK4", "r", 50); text(566, 257, "52 MHz", 12, col="#335")
x, y = coax(a[0] + 6, a[1], 60); x, y = res(x, y, ref="R3", val="100 Ω"); wire((x, y), (1000, y), (1000, 560), (1060, 560))
a = pin(560, 330, "CLK2", "r", 50); text(563, 322, "≈ 10 MHz", 12, col="#335")
x, y = res(a[0], a[1], ref="R4", val="100 Ω"); netlabel(x, y, "GPIO47")
text(700, 385, "R2, C2 and R3 sit directly at the module", 12, col="#555")

# optional OCXO at CLKIN
block(760, 440, 220, 100, "Frequency doubler", ["ATtiny1614 (its logic cells)", "10 → 20 MHz, 33 Ω and", "coax to CLKIN"])
wire((870, 440), (870, 412), (445, 412), (445, 350)); text(445, 342, "CLKIN", 13, "middle"); text(455, 404, "20 MHz", 12, col="#335")
line(870, 540, 870, 640); dot(870, 580); line(870, 580, 935, 580)
res(935, 580, vert=True, ref="R8", val="2.2 kΩ"); gnd(935, 640)
res(870, 640, vert=True, ref="R7", val="1 kΩ", side=-1)
block(760, 700, 220, 90, "OCXO 10 MHz", ["optional, CTI OSC5A2B02, 5 V", "better reference than the TCXO,", "falls back to it by itself"])

# GPS
block(40, 215, 190, 175, "GPS receiver", ["u-blox NEO-7M", "9600 Bd, 1 PPS"])
for yy, n, l in ((310, "TX", "GPIO4"), (338, "RX", "GPIO5"), (366, "PPS", "GPIO46")):
    text(50, yy + 5, n, 13); line(84, yy, 100, yy); netlabel(100, yy, l)

# LR2021
block(1060, 110, 300, 340, "LR2021 – receive and transmit", ["Waveshare Core2021-HF", "crystal and its load capacitor removed", "transmits only for half duplex"])
text(1066, 195, "XTA", 13)
for yy, n, l in ((205, "NSS", "GPIO24"), (230, "BUSY", "GPIO25"), (255, "RESET", "GPIO26"), (280, "DIO11", "GPIO27"),
                 (305, "SCK", "GPIO20"), (330, "MOSI", "GPIO21"), (355, "MISO", "GPIO22")):
    p = pin(1360, yy, n, "r", 14); netlabel(p[0], p[1], l)
rx = pin(1360, 385, "LoRa_ANT", "r", 60); tx = pin(1360, 425, "2.4G_ANT", "r", 60)

# receive path
block(1580, 100, 290, 54, "Dish + LNB", ["LO 9750 MHz, IF 739.5 MHz"])
line(1725, 154, 1725, 172)
block(1580, 172, 290, 54, "Bias-T", ["13 V for the LNB (vertical)"])
line(1725, 226, 1725, 244)
block(1580, 244, 290, 36, "DC block")
line(1725, 280, 1725, 298)
block(1580, 298, 290, 54, "15 dB attenuator", ["needed: the LNB is too loud"])
wire((1580, 325), (1500, 325), (1500, 385), rx)
block(1580, 398, 290, 54, "2.4 GHz antenna or 50 Ω", ["never open; only for half duplex"])
wire(tx, (1580, 425))

# SX1280
block(1060, 520, 300, 270, "SX1280 – transmitter", ["20 mW module, crystal/TCXO removed", "full duplex: transmits while receiving"])
text(1066, 565, "XTA", 13)
for yy, n, l in ((595, "NSS", "GPIO45"), (620, "BUSY", "GPIO2"), (645, "NRESET", "GPIO54"), (670, "SCK", "GPIO6"),
                 (695, "MOSI", "GPIO3"), (720, "MISO", "GPIO48")):
    p = pin(1360, yy, n, "r", 14); netlabel(p[0], p[1], l)
ant = pin(1360, 760, "ANT", "r", 60)

# PA
block(1580, 700, 290, 130, "Power amplifier (optional)", ["e.g. SG Labs AMP2400 v3, 28 V"])
wire(ant, (1580, 760)); text(1586, 765, "IN", 13); text(1586, 805, "PTT", 13)
line(1725, 830, 1725, 860)
block(1580, 860, 290, 54, "2.4 GHz antenna", ["helix or patch at the dish"])

# PTT
text(1060, 850, "PTT of the PA (alternative to its RF VOX, not tested yet)", 14, weight="bold")
netlabel(1140, 905, "GPIO23", "l")
x, y = res(1140, 905, ref="R5", val="100 Ω"); wire((x, y), (1240, y)); dot(1240, y)
res(1240, y, vert=True, ref="R6", val="100 kΩ", side=-1); gnd(1240, y + 60)
wire((1240, 905), (1330, 905))
block(1330, 880, 130, 60, "BS170", ["gate left, drain right"])
gnd(1395, 940); text(1408, 954, "S", 12)
wire((1460, 905), (1530, 905), (1530, 800), (1580, 800))

# ESP32-P4
px, py, pw, ph = 40, 430, 690, 540
block(px, py, pw, ph, "Waveshare ESP32-P4-NANO", ["dual core RISC-V, 32 MB PSRAM, audio codec and Ethernet on board"])
rows = [("GPIO20/21/22/24", "LR2021 SPI: SCK / MOSI / MISO / NSS (8 MHz, wires under 10 cm)"), ("GPIO25/26/27", "LR2021 BUSY / RESET / DIO11"),
        ("GPIO6/3/48/45", "SX1280 SPI: SCK / MOSI / MISO / NSS (own bus)"), ("GPIO2/54", "SX1280 BUSY / NRESET"),
        ("GPIO7/8", "I²C SDA / SCL: Si5351C (0x60), OLED (0x3C, planned)"), ("GPIO47", "clock counter (CLK2), checks the reference against GPS"),
        ("GPIO4/5/46", "GPS TX / RX / 1 PPS"), ("GPIO33/36", "CW paddle dot / dash to ground; push-to-talk in SSB"),
        ("GPIO23", "PTT of the PA"), ("GPIO0/1/32", "rotary encoder A / B / button to ground (planned)")]
for i, (g, s) in enumerate(rows):
    yy = py + 78 + 32 * i
    netlabel(px + 20, yy, g); text(px + 210, yy + 5, s, 14)
yy = py + 78 + 32 * len(rows) + 4
line(px + 16, yy - 16, px + pw - 16, yy - 16, 1, col="#99a")
text(px + 20, yy + 8, "Ethernet → PC: control (TCP 7300), search (UDP 7301), I/Q samples (UDP 7302)", 14)
text(px + 20, yy + 32, "USB-C → PC: console 921600 Bd, PC audio for transmitting, firmware", 14)
text(px + 20, yy + 56, "On board: codec ES8311, microphone, speaker/headphones (sidetone, receiver)", 14)
text(px + 20, yy + 80, "Do not use: GPIO9–13, 53 (codec), 28–31, 34, 35, 49–52 (Ethernet)", 14, col="#a00")

# supply
box(40, 1020, 1830, 190, fill="#fffdf5", col="#bb9")
text(56, 1046, "Supply and notes", 16, weight="bold")
for i, s in enumerate(["• 5 V: ESP32-P4-NANO.   3.3 V: Si5351C, LR2021, SX1280, OLED, GPS – star wiring, 100 nF + 10 µF at every module.   28 V: PA, own lines from the supply.",
                       "• The clock lines are the most sensitive ones: coax under 10 cm, shield grounded at both ends. Level before R2: 0.45 to 1 Vpp; never probe the crystal pad itself.",
                       "• Both radio chips need the external clock: remove the crystal of each module. On the Core2021 the single load capacitor at the XTA pad has to go as well.",
                       "• Half duplex: the LR2021 alone receives and transmits, the SX1280 can be left out. Full duplex: the SX1280 transmits while the LR2021 keeps receiving.",
                       "• Never transmit without a load. The PA takes at most 100 mW at its input. Drawn from the notes of the prototype, no guarantee."]):
    text(56, 1074 + 27 * i, s, 14)
e("</svg>")
path = sys.argv[1] if len(sys.argv) > 1 else "docs/img/wiring.svg"
with open(path, "w", encoding="utf-8") as f:
    f.write("\n".join(out))
