"""Generate schematic SVG: XIAO ESP32-S3 + BMI160 (I2C) + 4x AO3404 brushed motor drivers."""
W, H = 1400, 935
RED, BLU, ORG, GRN, PUR, BLK, TEAL = "#cc0000", "#0000aa", "#e07000", "#008800", "#aa00aa", "#222222", "#0a7d8c"
o = []


def ln(x1, y1, x2, y2, c=BLK, w=2, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    o.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="{w}"{d}/>')


def dot(x, y, c=BLK):
    o.append(f'<circle cx="{x}" cy="{y}" r="3.5" fill="{c}"/>')


def tx(x, y, s, size=12, c=BLK, anchor="start", bold=False):
    b = ' font-weight="bold"' if bold else ""
    o.append(f'<text x="{x}" y="{y}" font-family="Arial" font-size="{size}" fill="{c}" text-anchor="{anchor}"{b}>{s}</text>')


def box(x, y, w, h, fill="#fffbe6", stroke=BLK, sw=2):
    o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def gnd(x, y):
    ln(x, y, x, y + 8, BLU)
    ln(x - 12, y + 8, x + 12, y + 8, BLU)
    ln(x - 8, y + 13, x + 8, y + 13, BLU)
    ln(x - 4, y + 18, x + 4, y + 18, BLU)


def res_v(x, y1, y2, label):
    m = (y1 + y2) / 2
    ln(x, y1, x, m - 14)
    ln(x, m + 14, x, y2)
    box(x - 6, m - 14, 12, 28, "#fff", BLK, 1.5)
    tx(x + 10, m + 4, label, 11)


def cap_v(x, y1, y2, label, side=1):
    m = (y1 + y2) / 2
    ln(x, y1, x, m - 4)
    ln(x, m + 4, x, y2)
    ln(x - 10, m - 4, x + 10, m - 4, BLK, 2.5)
    ln(x - 10, m + 4, x + 10, m + 4, BLK, 2.5)
    tx(x + 14 * side, m + 4, label, 11, BLK, "start" if side > 0 else "end")


# ---- title ----
tx(W / 2, 30, "SKEMATIK ESP-DRONE: XIAO ESP32-S3 + BMI160 (I2C) + 4x AO3404 + MOTOR BRUSHED", 16, BLK, "middle", True)
tx(W / 2, 50, "Brushed coreless x4 - 1S LiPo - semua GND disatukan", 12, "#555", "middle")

# ---- battery + switch ----
ln(60, 90, 90, 90, RED)
ln(90, 90, 125, 76, BLK)
ln(130, 90, 170, 90, RED)
dot(90, 90)
dot(130, 90)
tx(110, 68, "SW1", 11, BLK, "middle")
ln(60, 90, 60, 150, RED)
for i in range(3):
    y = 150 + i * 28
    ln(40, y, 80, y, RED if i == 0 else BLK, 3)
    ln(48, y + 12, 72, y + 12, BLK, 2)
ln(60, 234, 60, 780, BLU)
tx(70, 150, "+", 14, RED, "start", True)
tx(70, 232, "-", 16, BLU, "start", True)
tx(14, 345, "BAT1", 12, BLK, "start", True)
tx(14, 360, "LiPo 1S", 11)
tx(14, 374, "3.7V", 11)
# VBAT trunk
ln(170, 90, 170, 450, RED)
dot(170, 90, RED)
dot(170, 170, RED)
tx(176, 84, "VBAT", 12, RED, "start", True)
ln(170, 170, 250, 170, RED)

# ---- XIAO ----
box(250, 120, 180, 320, "#e8f1ff", "#2255aa")
tx(340, 145, "U1  XIAO ESP32-S3", 14, "#113377", "middle", True)
tx(340, 162, "(versi biasa)", 11, "#335", "middle")
ln(250, 200, 215, 200, BLU)
gnd(215, 200)
tx(256, 174, "BAT+", 11)
tx(256, 204, "BAT-", 11)
pwm_pins = [("D0", "GPIO1"), ("D1", "GPIO2"), ("D3", "GPIO4"), ("D8", "GPIO7")]
for i, (d, g) in enumerate(pwm_pins):
    y = 260 + i * 30
    ln(250, y, 226, y, PUR)
    tx(222, y + 4, f"PWM{i + 1}", 11, PUR, "end", True)
    tx(256, y + 4, f"{d} / {g}", 11)
rp = [("3V3", 160, ORG), ("D4 / GPIO5 (SDA)", 240, GRN), ("D5 / GPIO6 (SCL)", 280, GRN),
      ("D9 / GPIO8 (INT)", 320, PUR), ("GND", 370, BLU), ("D10 / GPIO9 (ADC1)", 410, TEAL)]
for name, y, c in rp:
    ln(430, y, 470, y, c)
    tx(424, y + 4, name, 11, BLK, "end")
tx(475, 414, "VBAT_SENSE", 11, TEAL, "start", True)

# ---- BMI160 ----
box(700, 120, 200, 280, "#efffee", "#117733")
tx(800, 145, "U2  GY-BMI160 (modul)", 14, "#064", "middle", True)
tx(800, 162, "IMU 6-axis (I2C 0x68)", 11, "#355", "middle")
for name, y, c in [("VCC", 160, ORG), ("SDA", 240, GRN), ("SCL", 280, GRN), ("INT1", 320, PUR), ("GND", 370, BLU)]:
    ln(670, y, 700, y, c)
    tx(706, y + 4, name, 11)
ln(900, 160, 930, 160, ORG)
tx(894, 164, "CS", 11, BLK, "end")
tx(936, 164, "3V3 (mode I2C)", 11, ORG)
ln(900, 240, 930, 240, BLU)
gnd(930, 240)
tx(894, 244, "SAO/SDO", 11, BLK, "end")
tx(946, 262, "GND (alamat 0x68)", 11, BLU)

# ---- bus wires ----
ln(470, 160, 670, 160, ORG, 2)
ln(470, 240, 670, 240, GRN, 2)
ln(470, 280, 670, 280, GRN, 2)
ln(470, 320, 670, 320, PUR, 2, "6,4")
ln(470, 370, 670, 370, BLU, 2)
dot(600, 370, BLU)
tx(560, 150, "3V3", 11, ORG, "middle", True)
tx(560, 130, "Pull-up SDA/SCL dan dekoupling sudah ada di modul GY-BMI160", 10, "#555", "middle")

# ---- motor rail ----
ln(170, 450, 1330, 450, RED, 2.5)
dot(170, 450, RED)
tx(180, 440, "VBAT (rel motor)", 12, RED, "start", True)
cap_v(205, 450, 780, "C1 220uF/10V", 1)
dot(205, 450, RED)
dot(205, 780, BLU)

# ---- GND rail ----
ln(60, 780, 1330, 780, BLU, 2.5)
dot(60, 780, BLU)
tx(70, 800, "GND", 12, BLU, "start", True)

# ---- VBAT_SENSE divider ----
o.append(f'<rect x="305" y="468" width="160" height="296" rx="6" fill="#f4fbfc" stroke="{TEAL}" stroke-width="1.2" stroke-dasharray="5,3"/>')
tx(368, 486, "VBAT_SENSE", 11, TEAL, "start", True)
tx(368, 499, "VBAT/2 (max 2.1V)", 9.5, "#555", "start")
# R9 (100k): VBAT (after SW1) -> VBAT_SENSE midpoint
dot(355, 450, RED)
ln(355, 450, 355, 521)
box(349, 521, 12, 28, "#fff", BLK, 1.5)
ln(355, 549, 355, 600)
tx(343, 533, "R9", 10, BLK, "end")
tx(343, 545, "100k", 10, "#555", "end")
# Midpoint node & sense tap -> D10 (GPIO9)
dot(355, 600, TEAL)
ln(355, 600, 452, 600, TEAL, 2)
tx(368, 592, "\u2192 D10 (GPIO9)", 10, TEAL, "start", True)
# R10 (100k): VBAT_SENSE midpoint -> GND
ln(355, 600, 355, 676)
box(349, 676, 12, 28, "#fff", BLK, 1.5)
ln(355, 704, 355, 780)
tx(343, 688, "R10", 10, BLK, "end")
tx(343, 700, "100k", 10, "#555", "end")
dot(355, 780, BLU)
# C6 (100nF): noise filter to GND
dot(420, 600, TEAL)
ln(420, 600, 420, 686)
ln(410, 686, 430, 686, BLK, 2.5)
ln(410, 694, 430, 694, BLK, 2.5)
ln(420, 694, 420, 780)
tx(434, 688, "C6", 10, BLK, "start")
tx(434, 700, "100nF", 10, "#555", "start")
dot(420, 780, BLU)

# ---- 4 motor channels ----
for i in range(4):
    lx = 640 + i * 210
    n = i + 1
    ln(lx, 450, lx, 508, RED)
    dot(lx, 450, RED)
    o.append(f'<circle cx="{lx}" cy="530" r="22" fill="#fff" stroke="{BLK}" stroke-width="2"/>')
    tx(lx, 536, "M", 16, BLK, "middle", True)
    tx(lx + 28, 524, f"M{n}", 11, BLK, "start", True)
    tx(lx + 28, 538, "motor", 10, "#555")
    ln(lx, 552, lx, 647, BLK)
    dot(lx, 600)
    # diode (cathode up)
    dx = lx + 45
    ln(dx, 450, dx, 498, RED)
    dot(dx, 450, RED)
    ln(dx - 9, 500, dx + 9, 500, BLK, 2.5)
    o.append(f'<polygon points="{dx - 9},{520} {dx + 9},{520} {dx},{502}" fill="#fff" stroke="{BLK}" stroke-width="2"/>')
    ln(dx, 520, dx, 600)
    dot(dx, 600)
    tx(dx + 12, 515, f"D{n}", 11)
    tx(dx + 12, 528, "1N5819", 10, "#555")
    # cap across motor
    cx_ = lx - 45
    ln(cx_, 450, cx_, 521, RED)
    dot(cx_, 450, RED)
    ln(cx_ - 10, 521, cx_ + 10, 521, BLK, 2.5)
    ln(cx_ - 10, 529, cx_ + 10, 529, BLK, 2.5)
    ln(cx_, 529, cx_, 600)
    dot(cx_, 600)
    tx(cx_ - 14, 528, f"C{n + 1}", 11, BLK, "end")
    tx(cx_ - 14, 541, "100nF", 10, "#555", "end")
    ln(cx_, 600, dx, 600)
    # MOSFET
    ln(lx - 24, 640, lx - 24, 700, BLK, 2.5)
    for ya, yb in [(640, 654), (663, 677), (686, 700)]:
        ln(lx - 14, ya, lx - 14, yb, BLK, 2.5)
    ln(lx - 14, 647, lx, 647)
    ln(lx - 14, 693, lx, 693)
    ln(lx - 14, 670, lx - 4, 670)
    ln(lx - 4, 670, lx - 4, 693)
    ln(lx, 693, lx, 780, BLK)
    dot(lx, 780, BLU)
    tx(lx + 12, 668, f"Q{n}", 12, BLK, "start", True)
    tx(lx + 12, 682, "AO3404", 10, "#555")
    tx(lx + 8, 645, "D (Drain)", 10, "#a00", "start", True)
    tx(lx + 8, 712, "S (Source)", 10, "#a00", "start", True)
    tx(lx - 44, 664, "G", 10, "#a00", "middle", True)
    # gate network
    gy = 670
    ln(lx - 24, gy, lx - 60, gy)
    dot(lx - 60, gy)
    ln(lx - 60, gy, lx - 80, gy)
    box(lx - 110, gy - 7, 30, 14, "#fff", BLK, 1.5)
    tx(lx - 95, gy + 22, f"R{n * 2 - 1}", 10, BLK, "middle")
    tx(lx - 95, gy + 34, "100 ohm", 10, "#555", "middle")
    ln(lx - 130, gy, lx - 110, gy, PUR)
    tx(lx - 134, gy + 4, f"PWM{n}", 11, PUR, "end", True)
    res_v(lx - 60, gy, 780, "")
    tx(lx - 48, 726, f"R{n * 2}", 10)
    tx(lx - 48, 738, "10k", 10, "#555")
    dot(lx - 60, 780, BLU)

# ---- notes ----
notes = [
    "Catatan:",
    "1) Motor ditenagai langsung dari VBAT (baterai), bukan dari pin 5V XIAO. XIAO dapat daya dari pad BAT+/BAT-.",
    "2) GY-BMI160 mode I2C: CS ke 3V3, SAO/SDO ke GND (alamat 0x68). Pull-up SDA/SCL dan dekoupling sudah ada di modul (terukur ~3,9k).",
    "3) Hindari GPIO3 (strapping) dan GPIO0/43/44. Frekuensi PWM motor >= 20 kHz (LEDC).",
    "4) Pin dan nilai komponen adalah rekomendasi - verifikasi dengan pinout resmi Seeed dan datasheet.",
    "5) MOSFET Q1-Q4: G = Gate (dari PWM lewat R seri), D = Drain (ke motor -), S = Source (ke GND). Cek urutan pin SOT-23 AO3404 di datasheet.",
    "6) VBAT_SENSE (R9/R10 100k + C6 100nF) diambil setelah SW1 -> D10/GPIO9 (ADC1_CH8). Di firmware ESP-Drone, ubah channel ADC baterai ke ADC1_CHANNEL_8 (divider 2.0).",
]
for i, t in enumerate(notes):
    tx(60, 825 + i * 16, t, 11, "#333", "start", i == 0)

svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">' \
      f'<rect width="100%" height="100%" fill="#ffffff"/>' + "".join(o) + "</svg>"
open("esp_drone_xiao_bmi160_schematic.svg", "w", encoding="utf-8").write(svg)
print("OK")
