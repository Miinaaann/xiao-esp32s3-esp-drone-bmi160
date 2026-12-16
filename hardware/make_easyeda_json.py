import json

doc = {
    "head": {
        "docType": "1",
        "editorVersion": "6.5.42",
        "newgId": True,
        "c_para": {
            "Prefix Start": "1"
        }
    },
    "canvas": {
        "viewWidth": "1440",
        "viewHeight": "840",
        "backGround": "#FFFFFF",
        "gridVisible": "yes",
        "gridColor": "#CCCCCC",
        "gridSize": "10",
        "canvasWidth": 1440,
        "canvasHeight": 840,
        "gridStyle": "line",
        "snapSize": 10,
        "unit": "pixel",
        "altSnapSize": 5
    },
    "schlib": {},
    "wire": {},
    "junction": {},
    "annotation": {},
    "itemOrder": []
}

gid_counter = 1
def next_gid():
    global gid_counter
    g = f"gge{gid_counter}"
    gid_counter += 1
    return g

def add_wire(pts):
    gid = next_gid()
    doc["wire"][gid] = {
        "gId": gid,
        "strokeColor": "#008800",
        "strokeWidth": "1",
        "strokeStyle": 0,
        "fillColor": "none",
        "pointArr": [{"x": p[0], "y": p[1]} for p in pts]
    }
    doc["itemOrder"].append(gid)

def add_junction(x, y):
    gid = next_gid()
    doc["junction"][gid] = {
        "pinDot": {"x": x, "y": y},
        "r": "2.5",
        "fillColor": "#CC0000",
        "gId": gid
    }
    doc["itemOrder"].append(gid)

def add_component_box(ref, val, x, y, w, h, pins, package=""):
    comp_gid = next_gid()
    item_order = []
    
    # RefDes annotation
    ref_gid = next_gid()
    item_order.append(ref_gid)
    # Value annotation
    val_gid = next_gid()
    item_order.append(val_gid)
    
    # Rect body
    rect_gid = next_gid()
    item_order.append(rect_gid)
    
    pins_dict = {}
    for p in pins:
        p_gid = next_gid()
        item_order.append(p_gid)
        # p is dict: name, num, x, y, rotation ("0", "90", "180", "270")
        rot = p.get("rotation", "0")
        pin_dx = 20 if rot == "180" else (-20 if rot == "0" else 0)
        pin_dy = 20 if rot == "270" else (-20 if rot == "90" else 0)
        
        pins_dict[p_gid] = {
            "configure": {
                "display": "show",
                "electric": "0",
                "spicePin": str(p["num"]),
                "x": str(p["x"]),
                "y": str(p["y"]),
                "rotation": rot,
                "gId": p_gid
            },
            "pinDot": {"x": p["x"], "y": p["y"]},
            "path": {
                "pathString": f"M {p['x']} {p['y']} h {pin_dx}" if pin_dx != 0 else f"M {p['x']} {p['y']} v {pin_dy}",
                "pinColor": "#800000"
            },
            "name": {
                "visible": 1,
                "x": str(p["x"] + (15 if rot == "180" else (-15 if rot == "0" else 0))),
                "y": str(p["y"] + 3),
                "rotation": 0,
                "text": p["name"],
                "textAnchor": "start" if rot == "180" else "end",
                "fontFamily": "",
                "fontSize": ""
            },
            "num": {
                "visible": 1,
                "x": str(p["x"] + (5 if rot == "180" else (-5 if rot == "0" else 0))),
                "y": str(p["y"] - 3),
                "rotation": 0,
                "text": str(p["num"]),
                "textAnchor": "end" if rot == "180" else "start",
                "fontFamily": "",
                "fontSize": ""
            },
            "dot": {"visible": 0, "x": str(p["x"]), "y": str(p["y"])},
            "clock": {}
        }
    
    doc["schlib"][comp_gid] = {
        "head": {
            "gId": comp_gid,
            "x": str(x),
            "y": str(y),
            "c_para": f"package`{package}`pre`{ref[0]}`",
            "importFlag": 0
        },
        "itemOrder": item_order,
        "annotation": {
            ref_gid: {
                "gId": ref_gid,
                "mark": "P",
                "x": str(x + w//2 - 10),
                "y": str(y - 12),
                "rotation": 0,
                "fillColor": "#880088",
                "fontFamily": "Arial",
                "fontSize": "10pt",
                "fontWeight": "bold",
                "fontStyle": "",
                "dominantBaseline": "",
                "type": "comment",
                "string": ref,
                "visible": 1,
                "textAnchor": "start"
            },
            val_gid: {
                "gId": val_gid,
                "mark": "N",
                "x": str(x + w//2 - 20),
                "y": str(y + 16),
                "rotation": 0,
                "fillColor": "#000000",
                "fontFamily": "Arial",
                "fontSize": "9pt",
                "fontWeight": "",
                "fontStyle": "",
                "dominantBaseline": "",
                "type": "comment",
                "string": val,
                "visible": 1,
                "textAnchor": "start"
            }
        },
        "rect": {
            rect_gid: {
                "gId": rect_gid,
                "strokeColor": "#0000CC" if "XIAO" in val else "#333333",
                "strokeWidth": "1.5",
                "strokeStyle": 0,
                "fillColor": "#FFFFFF",
                "x": str(x),
                "y": str(y),
                "rx": "3",
                "ry": "3",
                "width": str(w),
                "height": str(h)
            }
        },
        "pin": pins_dict
    }
    doc["itemOrder"].append(comp_gid)

# 1. Create U1 XIAO ESP32-S3
xiao_pins = [
    # Left side (x=630, rotation="180")
    {"name": "D0/A0", "num": "0", "x": 630, "y": 100, "rotation": "180"},
    {"name": "D1/A1", "num": "1", "x": 630, "y": 120, "rotation": "180"},
    {"name": "D2/A2", "num": "2", "x": 630, "y": 140, "rotation": "180"},
    {"name": "D3/A3", "num": "3", "x": 630, "y": 160, "rotation": "180"},
    {"name": "D4/SDA", "num": "4", "x": 630, "y": 180, "rotation": "180"},
    {"name": "D5/SCL", "num": "5", "x": 630, "y": 200, "rotation": "180"},
    {"name": "D6/TX",  "num": "6", "x": 630, "y": 220, "rotation": "180"},
    # Bottom pads (rotation="270")
    {"name": "BAT-",   "num": "12", "x": 690, "y": 310, "rotation": "270"},
    {"name": "BAT+",   "num": "11", "x": 720, "y": 310, "rotation": "270"},
    # Right side (x=860, rotation="0")
    {"name": "5V",     "num": "5V", "x": 860, "y": 100, "rotation": "0"},
    {"name": "GND",    "num": "GND", "x": 860, "y": 120, "rotation": "0"},
    {"name": "3V3",    "num": "3V3", "x": 860, "y": 140, "rotation": "0"},
    {"name": "D10/MOSI", "num": "10", "x": 860, "y": 160, "rotation": "0"},
    {"name": "D9/MISO",  "num": "9",  "x": 860, "y": 180, "rotation": "0"},
    {"name": "D8/SCK",   "num": "8",  "x": 860, "y": 200, "rotation": "0"},
    {"name": "D7/RX",    "num": "7",  "x": 860, "y": 220, "rotation": "0"}
]
add_component_box("U1", "XIAO_ESP32S3", 650, 70, 190, 220, xiao_pins, "SEEED_XIAO")

# 2. Create U2 MPU6050
mpu_pins = [
    {"name": "VCC", "num": "1", "x": 1030, "y": 90, "rotation": "180"},
    {"name": "GND", "num": "2", "x": 1030, "y": 110, "rotation": "180"},
    {"name": "SCL", "num": "3", "x": 1030, "y": 130, "rotation": "180"},
    {"name": "SDA", "num": "4", "x": 1030, "y": 150, "rotation": "180"},
    {"name": "XDA", "num": "5", "x": 1030, "y": 170, "rotation": "180"},
    {"name": "XCL", "num": "6", "x": 1030, "y": 190, "rotation": "180"},
    {"name": "AD0", "num": "7", "x": 1030, "y": 210, "rotation": "180"},
    {"name": "INT", "num": "8", "x": 1030, "y": 225, "rotation": "180"}
]
add_component_box("U2", "MPU6050", 1050, 60, 115, 175, mpu_pins, "GY-521")

# 3. Create U3 BMP280
bmp_pins = [
    {"name": "VCC", "num": "1", "x": 1030, "y": 285, "rotation": "180"},
    {"name": "GND", "num": "2", "x": 1030, "y": 310, "rotation": "180"},
    {"name": "SCL", "num": "3", "x": 1030, "y": 335, "rotation": "180"},
    {"name": "SDA", "num": "4", "x": 1030, "y": 360, "rotation": "180"},
    {"name": "CSB", "num": "5", "x": 1030, "y": 385, "rotation": "180"},
    {"name": "SDO", "num": "6", "x": 1030, "y": 400, "rotation": "180"}
]
add_component_box("U3", "BMP280", 1050, 260, 115, 155, bmp_pins, "GY-BMP280")

# 4. Motors, Diodes, Caps, MOSFETs, Resistors
motor_channels = [
    {"id": "1", "x": 120, "m": "M1", "d": "D1", "c": "C2", "q": "Q1", "rg": "R3", "rpd": "R4", "in_x": 70, "pwm_pin_y": 100},
    {"id": "2", "x": 400, "m": "M2", "d": "D2", "c": "C3", "q": "Q2", "rg": "R5", "rpd": "R6", "in_x": 350, "pwm_pin_y": 120},
    {"id": "3", "x": 680, "m": "M3", "d": "D3", "c": "C4", "q": "Q3", "rg": "R7", "rpd": "R8", "in_x": 640, "pwm_pin_y": 140},
    {"id": "4", "x": 960, "m": "M4", "d": "D4", "c": "C5", "q": "Q4", "rg": "R9", "rpd": "R10", "in_x": 920, "pwm_pin_y": 160}
]

for ch in motor_channels:
    x = ch["x"]
    # Motor M
    add_component_box(ch["m"], "8520 coreless motor", x + 68, 588, 44, 44, [
        {"name": "M+", "num": "1", "x": x + 90, "y": 540, "rotation": "270"},
        {"name": "M-", "num": "2", "x": x + 90, "y": 660, "rotation": "90"}
    ])
    # Diode D
    add_component_box(ch["d"], "1N5819", x + 18, 590, 24, 24, [
        {"name": "K", "num": "1", "x": x + 30, "y": 540, "rotation": "270"},
        {"name": "A", "num": "2", "x": x + 30, "y": 660, "rotation": "90"}
    ], "DO-41")
    # Cap C
    add_component_box(ch["c"], "100n", x - 32, 595, 24, 15, [
        {"name": "1", "num": "1", "x": x - 20, "y": 540, "rotation": "270"},
        {"name": "2", "num": "2", "x": x - 20, "y": 660, "rotation": "90"}
    ], "C0805")
    # MOSFET Q
    add_component_box(ch["q"], "AOD444", x + 72, 680, 26, 40, [
        {"name": "D", "num": "1", "x": x + 90, "y": 660, "rotation": "270"},
        {"name": "G", "num": "2", "x": x + 52, "y": 700, "rotation": "180"},
        {"name": "S", "num": "3", "x": x + 90, "y": 750, "rotation": "90"}
    ], "TO-252")
    # Gate resistor Rg
    add_component_box(ch["rg"], "33", x + 10, 694, 22, 12, [
        {"name": "1", "num": "1", "x": x - 10, "y": 700, "rotation": "180"},
        {"name": "2", "num": "2", "x": x + 52, "y": 700, "rotation": "0"}
    ], "R0805")
    # Pull-down resistor Rpd
    add_component_box(ch["rpd"], "10k", x + 57, 712, 12, 22, [
        {"name": "1", "num": "1", "x": x + 63, "y": 700, "rotation": "270"},
        {"name": "2", "num": "2", "x": x + 63, "y": 750, "rotation": "90"}
    ], "R0805")

# BAT1 & C1
add_component_box("BAT1", "LIPO-1S", 1290, 460, 40, 40, [
    {"name": "+", "num": "1", "x": 1260, "y": 480, "rotation": "180"},
    {"name": "-", "num": "2", "x": 1325, "y": 480, "rotation": "0"}
], "JST-PH2.0")

add_component_box("C1", "220u", 1220, 465, 30, 30, [
    {"name": "+", "num": "1", "x": 1245, "y": 472, "rotation": "270"},
    {"name": "-", "num": "2", "x": 1245, "y": 500, "rotation": "90"}
], "ELEC-CAP")

# 5. ALL WIRES & JUNCTIONS
# VBAT bus at Y=540
add_wire([(100, 540), (1245, 540)])
add_wire([(1245, 540), (1245, 480), (1260, 480)])
add_junction(1245, 480)
add_junction(1245, 540)

# Connect motors to VBAT
for ch in motor_channels:
    x = ch["x"]
    add_wire([(x - 20, 540), (x + 90, 540)])
    add_junction(x + 30, 540)
    add_junction(x + 90, 540)
    # Drain node connections (Y=660)
    add_wire([(x - 20, 660), (x + 90, 660)])
    add_junction(x + 30, 660)
    add_junction(x + 90, 660)
    # Gate pull-down junction
    add_junction(x + 63, 700)
    # Bottom rail junctions
    add_junction(x + 63, 750)
    add_junction(x + 90, 750)

# XIAO Pin 11 BAT+ to VBAT
add_wire([(720, 310), (720, 540)])
add_junction(720, 540)

# GND Bus at Y=750
add_wire([(50, 750), (1325, 750)])
add_wire([(1325, 480), (1325, 750)])
add_wire([(1245, 500), (1245, 750)])
add_junction(1325, 750)
add_junction(1245, 750)

# XIAO Pin 12 BAT- to GND
add_wire([(690, 310), (690, 520), (620, 520), (620, 750)])
add_junction(620, 750)

# GND to Sensors & U1 GND
add_wire([(860, 120), (980, 120), (980, 440), (1245, 440), (1245, 750)])
add_junction(1245, 440)
add_wire([(1030, 110), (980, 110)])
add_junction(980, 110)
add_wire([(1030, 210), (980, 210)])
add_junction(980, 210)
add_wire([(1030, 310), (980, 310)])
add_junction(980, 310)
add_wire([(1030, 400), (980, 400)])
add_junction(980, 400)

# 3V3 power
add_wire([(860, 140), (960, 140), (960, 90), (1030, 90)])
add_wire([(960, 140), (960, 385)])
add_junction(960, 140)
add_wire([(960, 285), (1030, 285)])
add_junction(960, 285)
add_wire([(960, 385), (1030, 385)])

# I2C SDA
add_wire([(630, 180), (610, 180), (610, 30), (1000, 30), (1000, 360), (1030, 360)])
add_wire([(1000, 150), (1030, 150)])
add_junction(1000, 150)

# I2C SCL
add_wire([(630, 200), (590, 200), (590, 16), (1020, 16), (1020, 335), (1030, 335)])
add_wire([(1020, 130), (1030, 130)])
add_junction(1020, 130)

# MPU INT
add_wire([(630, 220), (570, 220), (570, 245), (1010, 245), (1010, 225), (1030, 225)])

# Motor PWM wires
# M1: D0/A0 (630, 100) -> (70, 100) -> (70, 700) -> (110, 700)
add_wire([(630, 100), (70, 100), (70, 700), (110, 700)])

# M2: D1/A1 (630, 120) -> (350, 120) -> (350, 700) -> (390, 700)
add_wire([(630, 120), (350, 120), (350, 700), (390, 700)])

# M3: D2/A2 (630, 140) -> (640, 140) -> (640, 700) -> (670, 700)
add_wire([(630, 140), (640, 140), (640, 700), (670, 700)])

# M4: D3/A3 (630, 160) -> (550, 160) -> (550, 500) -> (920, 500) -> (920, 700) -> (950, 700)
add_wire([(630, 160), (550, 160), (550, 500), (920, 500), (920, 700), (950, 700)])

# Output JSON
out_path = "d:/Project/ESP-Drone/hardware/ESP_Drone_XIAO_S3.json"
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(doc, f, indent=2)

print(f"Generated EasyEDA JSON successfully: {out_path}")
