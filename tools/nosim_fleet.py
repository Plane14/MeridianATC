"""No-sim worldwide campaign fleet inventory.

The X-Plane entries come from reports/xplane12_install_scan.txt. The MSFS
entries are the first-party MSFS 2024 Standard fleet consolidated from the
public aircraft list; tomorrow's install scan can replace the performance
calibration without changing the campaign schema. The additive Douglas,
Concorde, Colimata, and B2707 entries are explicit user-requested exceptions
to the otherwise stock-only fleet.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass, replace
from pathlib import Path


@dataclass(frozen=True)
class FleetAircraft:
    key: str
    sim: str                    # xplane12 | msfs | additive
    title: str
    icao: str
    mode: str                   # fixed | rotorcraft | powered_lift | glider | airship | balloon | gyroplane
    propulsion: str
    engines: int
    range_nm: int
    cruise_kt: int
    ceiling_ft: int
    runway_ft: int
    stall_kt: float
    vref_kt: float
    fuel_gal: float
    ifr: bool = True
    stock: bool = True
    notes: str = ""


def a(key, sim, title, icao, mode, propulsion, engines, range_nm,
      cruise_kt, ceiling_ft, runway_ft, stall_kt, vref_kt, fuel_gal,
      ifr=True, stock=True, notes=""):
    return FleetAircraft(key, sim, title, icao, mode, propulsion, engines,
                         range_nm, cruise_kt, ceiling_ft, runway_ft,
                         stall_kt, vref_kt, fuel_gal, ifr, stock, notes)


XPLANE12 = [
    a("xp12-a103", "xplane12", "Aerolite 103", "A103", "fixed", "piston", 1, 120, 55, 14000, 500, 27, 35, 10, ifr=False),
    a("xp12-alia", "xplane12", "BETA ALIA-250", "ALIA", "powered_lift", "electric", 5, 250, 135, 12000, 0, 0, 70, 0),
    a("xp12-a333", "xplane12", "Airbus A330-300", "A333", "fixed", "jet", 2, 6350, 470, 41000, 8200, 120, 140, 24000),
    a("xp12-be58", "xplane12", "Beechcraft Baron 58", "BE58", "fixed", "piston", 2, 940, 180, 19700, 2300, 73, 84, 166),
    a("xp12-be9l", "xplane12", "Beechcraft King Air C90B", "BE9L", "fixed", "turboprop", 2, 1260, 220, 30000, 3200, 78, 94, 384),
    a("xp12-b738", "xplane12", "Boeing 737-800", "B738", "fixed", "jet", 2, 2935, 450, 41000, 6800, 115, 145, 6875),
    a("xp12-c172", "xplane12", "Cessna 172SP", "C172", "fixed", "piston", 1, 640, 122, 14000, 1500, 48, 65, 56),
    a("xp12-c172-g1000", "xplane12", "Cessna 172SP G1000", "C172", "fixed", "piston", 1, 640, 122, 14000, 1500, 48, 65, 56),
    a("xp12-c172-float", "xplane12", "Cessna 172SP floats", "C172", "fixed", "piston", 1, 560, 115, 12000, 0, 48, 65, 56, ifr=False, notes="water/float variant"),
    a("xp12-c750", "xplane12", "Cessna Citation X", "C750", "fixed", "jet", 2, 3460, 525, 51000, 5100, 100, 125, 2900),
    a("xp12-sr22", "xplane12", "Cirrus SR22", "SR22", "fixed", "piston", 1, 1040, 183, 17500, 2100, 60, 80, 92),
    a("xp12-sf50", "xplane12", "Cirrus Vision SF50", "SF50", "fixed", "jet", 1, 1200, 300, 31000, 3000, 78, 95, 300),
    a("xp12-f14", "xplane12", "Grumman F-14 Tomcat", "F14", "fixed", "jet", 2, 1600, 500, 50000, 6000, 120, 145, 2400),
    a("xp12-evot", "xplane12", "Lancair Evolution", "EVOT", "fixed", "turboprop", 1, 1100, 260, 28000, 2500, 70, 90, 150),
    a("xp12-f4", "xplane12", "McDonnell Douglas F-4 Phantom", "F4", "fixed", "jet", 2, 1750, 500, 60000, 6000, 130, 150, 2500),
    a("xp12-md82", "xplane12", "McDonnell Douglas MD-82", "MD82", "fixed", "jet", 2, 2050, 430, 37000, 6500, 110, 135, 5800),
    a("xp12-pa18", "xplane12", "Piper PA-18 Super Cub", "PA18", "fixed", "piston", 1, 350, 100, 19000, 800, 43, 55, 36, ifr=False),
    a("xp12-r22", "xplane12", "Robinson R22 Beta II", "R22", "rotorcraft", "piston", 1, 250, 96, 14000, 0, 0, 55, 29, ifr=False),
    a("xp12-r22-mariner", "xplane12", "Robinson R22 Mariner", "R22", "rotorcraft", "piston", 1, 250, 96, 14000, 0, 0, 55, 29, ifr=False),
    a("xp12-ask21", "xplane12", "Schleicher ASK 21", "AS21", "glider", "glider", 0, 300, 60, 20000, 1200, 40, 50, 0, ifr=False),
    a("xp12-s76", "xplane12", "Sikorsky S-76C", "S76", "rotorcraft", "turboshaft", 2, 430, 150, 15000, 0, 0, 80, 280),
    a("xp12-l5", "xplane12", "Stinson L-5 Sentinel", "L5", "fixed", "piston", 1, 375, 100, 15000, 900, 42, 55, 35, ifr=False),
    a("xp12-rv10", "xplane12", "Van's RV-10", "RV10", "fixed", "piston", 1, 825, 170, 18000, 1200, 58, 75, 60),
]

# Explicitly included by the user although not all are stock/default.
ADDITIVE = [
    a("add-dc3", "additive", "Douglas DC-3 / C-47", "DC3", "fixed", "piston", 2, 1500, 180, 23200, 3000, 68, 85, 800),
    a("add-dc3-float", "additive", "Douglas DC-3 / C-47 floats", "DC3", "fixed", "piston", 2, 1300, 165, 18000, 0, 68, 85, 800, ifr=False, notes="float variant"),
    a("add-dc10", "additive", "McDonnell Douglas KC-10 / DC-10", "DC10", "fixed", "jet", 3, 6500, 480, 42000, 9000, 125, 150, 36000),
    a("add-concorde-colimata", "additive", "COLIMATA Concorde FXP", "CONC", "fixed", "jet", 4, 3900, 1150, 60000, 10500, 165, 190, 26000),
    a("add-concorde", "additive", "Concorde", "CONC", "fixed", "jet", 4, 3900, 1150, 60000, 10500, 165, 190, 26000),
    a("add-b2707", "additive", "Devinci Boeing 2707-300", "B273", "fixed", "jet", 4, 3900, 1500, 70000, 12000, 150, 165, 30000),
    a("add-colimata-f104", "additive", "COLIMATA F-104 Starfighter", "F104", "fixed", "jet", 1, 1450, 500, 58000, 6500, 145, 170, 1200),
]

# First-party MSFS 2024 Standard fleet, cross-checked against Microsoft's
# official edition matrix (flightsimulator.zendesk.com article 12702272798364)
# and the Steam Standard Edition aircraft list. Values are campaign
# calibrations, intentionally conservative; the local MSFS package scan should
# replace them once the user's machine is reachable.
MSFS = [
    a("msfs-l39", "msfs", "Aero L-39 Albatross", "L39", "fixed", "jet", 1, 650, 300, 36000, 3300, 90, 115, 400),
    a("msfs-ea7", "msfs", "Edgley EA-7 Optica", "EA7", "fixed", "piston", 1, 550, 105, 14000, 1000, 50, 65, 55, ifr=False),
    a("msfs-at802", "msfs", "Air Tractor AT-802", "AT8T", "fixed", "turboprop", 1, 600, 170, 13000, 1500, 70, 85, 150, ifr=False),
    a("msfs-a310", "msfs", "Airbus A310-300", "A310", "fixed", "jet", 2, 5200, 470, 41000, 7500, 120, 145, 16000),
    a("msfs-a320neo", "msfs", "Airbus A320neo v2", "A20N", "fixed", "jet", 2, 3500, 450, 39000, 6500, 115, 145, 6400),
    a("msfs-a321lr", "msfs", "Airbus A321LR", "A21N", "fixed", "jet", 2, 4000, 450, 39000, 7000, 115, 145, 6400),
    a("msfs-a332", "msfs", "Airbus A330-200", "A332", "fixed", "jet", 2, 7200, 470, 41000, 7800, 120, 140, 24000),
    a("msfs-a333", "msfs", "Airbus A330-300", "A333", "fixed", "jet", 2, 6350, 470, 41000, 8200, 120, 140, 24000),
    a("msfs-a330p2f", "msfs", "Airbus A330-300P2F", "A333", "fixed", "jet", 2, 6100, 470, 41000, 8200, 120, 140, 24000),
    a("msfs-belugaxl", "msfs", "Airbus BelugaXL", "A337", "fixed", "jet", 2, 2200, 420, 35000, 8200, 125, 150, 24000),
    a("msfs-a400m", "msfs", "Airbus A400M Atlas", "A400", "fixed", "turboprop", 4, 3300, 420, 37000, 4500, 100, 130, 15000),
    a("msfs-h125", "msfs", "Airbus H125", "H125", "rotorcraft", "turboshaft", 1, 340, 120, 23000, 0, 0, 60, 143, ifr=False),
    a("msfs-skyship600", "msfs", "Airship Industries Skyship 600", "SHIP", "airship", "piston", 2, 500, 55, 10000, 0, 0, 35, 150, ifr=False),
    a("msfs-midnight", "msfs", "Archer Midnight", "MDNT", "powered_lift", "electric", 12, 100, 130, 10000, 0, 0, 70, 0),
    a("msfs-pitts-s1s", "msfs", "Aviat Pitts S-1S", "PTS1", "fixed", "piston", 1, 300, 150, 15000, 1200, 62, 75, 28, ifr=False),
    a("msfs-pitts-s2s", "msfs", "Aviat Pitts S-2S", "PTS2", "fixed", "piston", 1, 300, 150, 15000, 1200, 62, 75, 28, ifr=False),
    a("msfs-g36", "msfs", "Beechcraft Bonanza G36", "BE36", "fixed", "piston", 1, 920, 176, 18500, 1900, 59, 75, 74),
    a("msfs-b350", "msfs", "Beechcraft King Air 350i", "B350", "fixed", "turboprop", 2, 1800, 300, 35000, 3300, 85, 105, 540),
    a("msfs-b407", "msfs", "Bell 407", "B407", "rotorcraft", "turboshaft", 1, 330, 130, 20000, 0, 0, 65, 128),
    a("msfs-b38m", "msfs", "Boeing 737 MAX 8", "B38M", "fixed", "jet", 2, 3550, 450, 41000, 6500, 115, 145, 6800),
    a("msfs-b748i", "msfs", "Boeing 747-8I", "B748", "fixed", "jet", 4, 7730, 490, 43000, 9500, 135, 155, 63000),
    a("msfs-b748f", "msfs", "Boeing 747-8F", "B748", "fixed", "jet", 4, 4260, 490, 43000, 9500, 135, 155, 63000),
    a("msfs-fa18e", "msfs", "Boeing F/A-18E Super Hornet", "F18S", "fixed", "jet", 2, 1275, 500, 50000, 5000, 125, 145, 2000),
    a("msfs-c152", "msfs", "Cessna 152", "C152", "fixed", "piston", 1, 415, 107, 14700, 1300, 42, 60, 26),
    a("msfs-c172", "msfs", "Cessna 172 Skyhawk G1000", "C172", "fixed", "piston", 1, 640, 122, 14000, 1500, 48, 65, 56),
    a("msfs-c208b", "msfs", "Cessna 208B Grand Caravan", "C208", "fixed", "turboprop", 1, 1070, 175, 25000, 2200, 70, 90, 332),
    a("msfs-c400", "msfs", "Cessna 400 Corvalis TT", "C400", "fixed", "piston", 1, 1000, 190, 25000, 2200, 62, 80, 100),
    a("msfs-cj4", "msfs", "Cessna Citation CJ4", "C25C", "fixed", "jet", 2, 2165, 450, 45000, 3200, 90, 110, 900),
    a("msfs-hawk-arrow", "msfs", "CGS Hawk Arrow II", "HAWK", "fixed", "piston", 1, 250, 75, 10000, 700, 35, 45, 15, ifr=False),
    a("msfs-sf50", "msfs", "Cirrus Vision SF50", "SF50", "fixed", "jet", 1, 1200, 300, 31000, 3000, 78, 95, 300),
    a("msfs-nxcub", "msfs", "CubCrafters NXCub", "CC19", "fixed", "piston", 1, 800, 140, 14000, 700, 43, 55, 50, ifr=False),
    a("msfs-xcub", "msfs", "CubCrafters XCub", "PA18", "fixed", "piston", 1, 800, 125, 14000, 600, 43, 55, 50, ifr=False),
    a("msfs-jn4", "msfs", "Curtiss JN-4 Jenny", "JN4", "fixed", "piston", 1, 150, 75, 11000, 1200, 40, 50, 21, ifr=False),
    a("msfs-tbm930", "msfs", "Daher TBM 930", "TBM9", "fixed", "turboprop", 1, 1730, 330, 31000, 2500, 75, 85, 290),
    a("msfs-cl415", "msfs", "Canadair CL-415", "CL2T", "fixed", "turboprop", 2, 1300, 180, 15000, 3000, 90, 110, 1300),
    a("msfs-dhc2", "msfs", "de Havilland DHC-2 Beaver", "DHC2", "fixed", "piston", 1, 455, 110, 18000, 1000, 55, 70, 95, ifr=False),
    a("msfs-dhc6", "msfs", "de Havilland DHC-6 Twin Otter", "DHC6", "fixed", "turboprop", 2, 775, 170, 25000, 1200, 65, 80, 378),
    a("msfs-dg1001e", "msfs", "DG Flugzeugbau DG-1001E", "DG1T", "glider", "electric", 1, 300, 100, 20000, 1300, 42, 55, 0, ifr=False),
    a("msfs-ls8", "msfs", "DG Flugzeugbau LS8-18", "LS8", "glider", "glider", 0, 300, 70, 20000, 1200, 40, 52, 0, ifr=False),
    a("msfs-da40", "msfs", "Diamond DA40 NG", "DA40", "fixed", "piston", 1, 940, 154, 16400, 1600, 55, 70, 40),
    a("msfs-dc3", "msfs", "Douglas DC-3", "DC3", "fixed", "piston", 2, 1500, 180, 23200, 3000, 68, 85, 800),
    a("msfs-draco", "msfs", "Draco X", "PA18", "fixed", "piston", 1, 500, 140, 18000, 500, 35, 50, 70, ifr=False),
    a("msfs-s64f", "msfs", "Erickson S-64F Aircrane", "S64", "rotorcraft", "turboshaft", 2, 230, 105, 15000, 0, 0, 60, 900, ifr=False),
    a("msfs-extra330", "msfs", "Extra 330LT", "E330", "fixed", "piston", 1, 550, 170, 10000, 1200, 60, 75, 54, ifr=False),
    a("msfs-a10", "msfs", "Fairchild Republic A-10 Thunderbolt II", "A10", "fixed", "jet", 2, 700, 300, 45000, 4000, 110, 130, 1600),
    a("msfs-ctsl", "msfs", "Flight Design CTSL", "CTLS", "fixed", "piston", 1, 850, 120, 14000, 900, 44, 55, 34, ifr=False),
    a("msfs-flydoo", "msfs", "FlyDoo Hot Air Balloon", "BALL", "balloon", "burner", 0, 20, 10, 10000, 0, 0, 10, 0, ifr=False),
    a("msfs-g21a", "msfs", "Grumman G-21A Goose", "G21", "fixed", "piston", 2, 640, 160, 21300, 3000, 70, 90, 200),
    a("msfs-cabri", "msfs", "Guimbal Cabri G2", "CBRI", "rotorcraft", "piston", 1, 375, 100, 13000, 0, 0, 60, 45, ifr=False),
    a("msfs-es30", "msfs", "Heart Aerospace ES-30", "ES30", "fixed", "electric", 4, 125, 160, 20000, 3600, 75, 95, 0),
    a("msfs-balloon", "msfs", "Hot Air Balloon", "BALL", "balloon", "burner", 0, 20, 10, 10000, 0, 0, 10, 0, ifr=False),
    a("msfs-h4", "msfs", "Hughes H-4 Hercules", "H4", "fixed", "piston", 8, 3000, 210, 20900, 6000, 100, 130, 14000),
    a("msfs-icon-a5", "msfs", "ICON A5", "A5", "fixed", "piston", 1, 427, 95, 15000, 900, 45, 60, 20, ifr=False),
    a("msfs-jetson", "msfs", "Jetson ONE", "JAS4", "powered_lift", "electric", 8, 20, 55, 5000, 0, 0, 35, 0, ifr=False),
    a("msfs-vl3", "msfs", "JMB VL-3", "VL3", "fixed", "piston", 1, 1000, 160, 13000, 900, 42, 55, 36, ifr=False),
    a("msfs-joby", "msfs", "Joby S4", "JBY4", "powered_lift", "electric", 6, 150, 175, 15000, 0, 0, 80, 0),
    a("msfs-m24", "msfs", "Magni M-24 Orion", "M24", "gyroplane", "piston", 1, 300, 95, 10000, 500, 0, 55, 20, ifr=False),
    a("msfs-mxsr", "msfs", "MX Aircraft MXS-R", "MXS", "fixed", "piston", 1, 500, 180, 15000, 1100, 60, 75, 50, ifr=False),
    a("msfs-p51", "msfs", "North American P-51 Mustang", "P51", "fixed", "piston", 1, 1650, 360, 41900, 3000, 90, 110, 269),
    a("msfs-t6", "msfs", "North American T-6 Texan", "T6", "fixed", "piston", 1, 750, 180, 21500, 2500, 70, 90, 110),
    a("msfs-pc12", "msfs", "Pilatus PC-12 NGX", "PC12", "fixed", "turboprop", 1, 1800, 285, 30000, 2500, 75, 90, 402),
    a("msfs-pc6", "msfs", "Pilatus PC-6 Porter", "PC6", "fixed", "turboprop", 1, 630, 115, 25000, 1000, 55, 70, 170, ifr=False),
    a("msfs-powrachute", "msfs", "Powrachute Sky Rascal", "PPCH", "powered_parachute", "piston", 1, 100, 30, 10000, 300, 0, 30, 10, ifr=False),
    a("msfs-cap10", "msfs", "Robin CAP 10", "CP10", "fixed", "piston", 1, 400, 140, 16000, 1000, 55, 70, 32, ifr=False),
    a("msfs-dr400", "msfs", "Robin DR400/100", "DR40", "fixed", "piston", 1, 550, 125, 11000, 1200, 52, 65, 30),
    a("msfs-r66", "msfs", "Robinson R66", "R66", "rotorcraft", "turboshaft", 1, 350, 110, 14000, 0, 0, 60, 74, ifr=False),
    a("msfs-nyp", "msfs", "Ryan NYP Spirit of St Louis", "NYP", "fixed", "piston", 1, 4100, 108, 16400, 2000, 50, 65, 450, ifr=False),
    a("msfs-stemme", "msfs", "Stemme S12G", "S12G", "glider", "piston", 1, 900, 130, 30000, 1300, 45, 60, 40),
    a("msfs-volocity", "msfs", "Volocopter VoloCity", "VOLO", "powered_lift", "electric", 18, 22, 60, 7000, 0, 0, 35, 0, ifr=False),
    a("msfs-wright", "msfs", "Wright Flyer", "WFLY", "fixed", "piston", 1, 1, 30, 500, 300, 25, 30, 1, ifr=False),
    a("msfs-edge540", "msfs", "Zivko Edge 540", "EDGE", "fixed", "piston", 1, 500, 190, 15000, 1100, 60, 78, 45, ifr=False),
    a("msfs-savage-cub", "msfs", "Zlin Savage Cub", "SAVC", "fixed", "piston", 1, 450, 100, 14000, 600, 38, 50, 24, ifr=False),

    # First-party aircraft in the official MSFS 2024 Deluxe, Premium Deluxe
    # and Aviator edition matrix. They are stock simulator aircraft even
    # though not every install owns every edition; tomorrow's package scan
    # decides which rows are present locally and refines these conservative
    # performance calibrations. ICAO codes use the type designator where one
    # is established and a stable inventory designator for historic types.
    a("msfs-g111", "msfs", "Albatross G111/HU16", "HU16", "fixed", "piston", 2, 1500, 180, 21500, 3000, 70, 90, 675),
    a("msfs-be58", "msfs", "Beechcraft Baron G58", "BE58", "fixed", "piston", 2, 940, 180, 19700, 2300, 73, 84, 166),
    a("msfs-c152a", "msfs", "Cessna 152 Aerobat", "C152", "fixed", "piston", 1, 415, 107, 14700, 1300, 42, 60, 26, ifr=False),
    a("msfs-c172-steam", "msfs", "Cessna 172 Skyhawk", "C172", "fixed", "piston", 1, 640, 122, 14000, 1500, 48, 65, 56),
    a("msfs-c188", "msfs", "Cessna 188 AGTruck", "C188", "fixed", "piston", 1, 400, 105, 14000, 1000, 55, 65, 42, ifr=False),
    a("msfs-c404", "msfs", "Cessna 404 Titan", "C404", "fixed", "piston", 2, 900, 190, 26000, 2500, 70, 90, 180),
    a("msfs-c408", "msfs", "Cessna 408 SkyCourier", "C408", "fixed", "turboprop", 2, 900, 190, 25000, 3000, 80, 100, 500),
    a("msfs-da40tdi", "msfs", "Diamond DA40 TDI", "DA40", "fixed", "piston", 1, 940, 154, 16400, 1600, 55, 70, 40),
    a("msfs-dv20", "msfs", "Diamond DV20 Katana", "DV20", "fixed", "piston", 1, 600, 120, 13000, 1200, 45, 60, 26, ifr=False),
    a("msfs-seastar", "msfs", "Dornier Seastar CD2", "SEST", "fixed", "turboprop", 2, 900, 180, 15000, 2500, 75, 95, 350, notes="amphibian"),
    a("msfs-h225", "msfs", "Airbus H225", "H225", "rotorcraft", "turboshaft", 2, 500, 140, 20000, 0, 0, 75, 500),
    a("msfs-c90gtx", "msfs", "Beechcraft King Air C90 GTX", "BE9L", "fixed", "turboprop", 2, 1260, 220, 30000, 3200, 78, 94, 384),
    a("msfs-b744gst", "msfs", "Boeing 747-400 Global SuperTanker", "B744", "fixed", "jet", 4, 5000, 490, 45000, 10000, 135, 160, 48000),
    a("msfs-b744lcf", "msfs", "Boeing 747-400 LCF Dreamlifter", "B744", "fixed", "jet", 4, 4200, 490, 43000, 9800, 135, 160, 48000),
    a("msfs-b78x", "msfs", "Boeing 787-10 Dreamliner", "B78X", "fixed", "jet", 2, 6430, 490, 43000, 9000, 125, 150, 33000),
    a("msfs-c17", "msfs", "Boeing C-17 Globemaster III", "C17", "fixed", "jet", 4, 4500, 450, 45000, 7000, 115, 140, 30000),
    a("msfs-ch47d", "msfs", "Boeing CH-47D Chinook", "H47", "rotorcraft", "turboshaft", 2, 400, 140, 20000, 0, 0, 75, 1000),
    a("msfs-c700", "msfs", "Cessna Citation Longitude", "C700", "fixed", "jet", 2, 3500, 480, 45000, 4800, 95, 120, 2200),
    a("msfs-sr22", "msfs", "Cirrus SR22", "SR22", "fixed", "piston", 1, 1040, 183, 17500, 2100, 60, 80, 92),
    a("msfs-pc24", "msfs", "Pilatus PC-24", "PC24", "fixed", "jet", 2, 2000, 440, 45000, 3000, 90, 110, 1300),
    a("msfs-taurus", "msfs", "Pipistrel Taurus M", "TAUR", "glider", "electric", 1, 200, 90, 18000, 1000, 42, 55, 0, ifr=False),
    a("msfs-virus", "msfs", "Pipistrel Virus SW121", "SW12", "fixed", "piston", 1, 850, 140, 22000, 900, 45, 60, 32),
    a("msfs-sf34", "msfs", "Saab 340B", "SF34", "fixed", "turboprop", 2, 935, 280, 25000, 4000, 95, 120, 1400),
    a("msfs-norden", "msfs", "Zlin Savage Norden", "SAVN", "fixed", "piston", 1, 500, 110, 14000, 700, 40, 52, 30, ifr=False),
    a("msfs-shock-ultra", "msfs", "Zlin Shock Ultra", "SHKU", "fixed", "piston", 1, 400, 105, 14000, 500, 38, 50, 24, ifr=False),
    a("msfs-ae45", "msfs", "Aero Ae-45/Ae-145", "AE45", "fixed", "piston", 2, 900, 150, 19000, 1600, 60, 75, 100),
    a("msfs-an2", "msfs", "Antonov An-2", "AN2", "fixed", "piston", 1, 450, 100, 14000, 1500, 45, 60, 320, ifr=False),
    a("msfs-an225", "msfs", "Antonov An-225 Mriya", "A225", "fixed", "jet", 6, 8300, 430, 36000, 11500, 140, 165, 50000),
    a("msfs-at42", "msfs", "ATR 42-600", "AT46", "fixed", "turboprop", 2, 720, 300, 25000, 3500, 90, 115, 1500),
    a("msfs-at72", "msfs", "ATR 72-600", "AT76", "fixed", "turboprop", 2, 825, 300, 25000, 4200, 90, 115, 1500),
    a("msfs-v35", "msfs", "Beechcraft Bonanza V35", "BE35", "fixed", "piston", 1, 850, 175, 18500, 1900, 59, 75, 74),
    a("msfs-be17", "msfs", "Beechcraft Model 17 Staggerwing", "BE17", "fixed", "piston", 1, 700, 175, 20000, 1800, 60, 80, 120, ifr=False),
    a("msfs-be18", "msfs", "Beechcraft Model 18 Twin Beech", "BE18", "fixed", "piston", 2, 1000, 180, 20000, 2200, 70, 90, 200),
    a("msfs-b47j", "msfs", "Bell 47J Ranger", "B47J", "rotorcraft", "piston", 1, 250, 80, 11000, 0, 0, 55, 45, ifr=False),
    a("msfs-b307", "msfs", "Boeing 307 Stratoliner", "B307", "fixed", "piston", 4, 2400, 220, 23000, 4000, 85, 110, 1700),
    a("msfs-b707", "msfs", "Boeing 707-320C", "B703", "fixed", "jet", 4, 5400, 480, 42000, 10500, 120, 150, 24000),
    a("msfs-c195", "msfs", "Cessna 195 Businessliner", "C195", "fixed", "piston", 1, 800, 170, 18000, 1800, 62, 80, 80, ifr=False),
    a("msfs-c207", "msfs", "Cessna 207T Stationair", "C207", "fixed", "piston", 1, 700, 150, 14000, 1800, 60, 80, 65),
    a("msfs-c46", "msfs", "Curtiss C-46 Commando", "C46", "fixed", "piston", 2, 1200, 180, 24000, 4200, 80, 105, 1000),
    a("msfs-dhc4", "msfs", "de Havilland DHC-4 Caribou", "DHC4", "fixed", "piston", 2, 1300, 160, 24000, 1200, 65, 85, 700),
    a("msfs-dojwal", "msfs", "Dornier Do J Wal", "WAL", "fixed", "piston", 2, 1100, 110, 14000, 0, 60, 80, 500, ifr=False, notes="flying boat"),
    a("msfs-do31", "msfs", "Dornier Do 31", "D031", "powered_lift", "jet", 10, 300, 300, 25000, 0, 100, 130, 5000),
    a("msfs-dox", "msfs", "Dornier Do X", "DOX", "fixed", "piston", 12, 1500, 110, 10000, 0, 65, 85, 2000, ifr=False, notes="flying boat"),
    a("msfs-c47d", "msfs", "Douglas C-47D Skytrain", "DC3", "fixed", "piston", 2, 1500, 180, 23200, 3000, 68, 85, 800),
    a("msfs-cg4a", "msfs", "Waco CG-4A", "CG4", "glider", "glider", 0, 150, 70, 12000, 1000, 45, 55, 0, ifr=False),
    a("msfs-fw200", "msfs", "Focke-Wulf FW 200 Condor", "FW20", "fixed", "piston", 4, 2000, 190, 19000, 4200, 85, 110, 2000),
    a("msfs-fvii", "msfs", "Fokker F.VII", "FVII", "fixed", "piston", 3, 750, 100, 13000, 1800, 55, 70, 250, ifr=False),
    a("msfs-ford4at", "msfs", "Ford 4-AT Trimotor", "TRIM", "fixed", "piston", 3, 500, 110, 14000, 1800, 55, 70, 350, ifr=False),
    a("msfs-geebee", "msfs", "Granville Gee Bee R2/Z", "GBEE", "fixed", "piston", 1, 900, 250, 20000, 2500, 80, 100, 100, ifr=False),
    a("msfs-f13", "msfs", "Junkers F 13", "F13", "fixed", "piston", 1, 500, 90, 12000, 1200, 45, 60, 80, ifr=False),
    a("msfs-ju52", "msfs", "Junkers Ju 52", "JU52", "fixed", "piston", 3, 600, 120, 18000, 1800, 60, 80, 500),
    a("msfs-late631", "msfs", "Latécoère 631", "L631", "fixed", "piston", 6, 2500, 180, 20000, 0, 80, 105, 2500, notes="flying boat"),
    a("msfs-mu2", "msfs", "Mitsubishi MU-2", "MU2", "fixed", "turboprop", 2, 1500, 290, 30000, 2200, 90, 110, 400),
    a("msfs-saab17", "msfs", "Saab 17 B", "SB17", "fixed", "piston", 1, 650, 180, 26000, 1600, 65, 85, 120, ifr=False),
    a("msfs-s55", "msfs", "Savoia-Marchetti S.55", "S55", "fixed", "piston", 2, 1200, 110, 16000, 0, 60, 80, 600, ifr=False, notes="flying boat"),
    a("msfs-sc7", "msfs", "Short SC.7 Skyvan", "SC7", "fixed", "turboprop", 2, 600, 170, 22500, 1500, 70, 90, 300),
    a("msfs-scout", "msfs", "Westland Scout", "SCOU", "rotorcraft", "turboshaft", 1, 280, 110, 15000, 0, 0, 60, 100, ifr=False),
    a("msfs-wasp", "msfs", "Westland Wasp", "WASP", "rotorcraft", "turboshaft", 1, 280, 100, 15000, 0, 0, 60, 100, ifr=False),
]

FLEET = XPLANE12 + MSFS + ADDITIVE
BY_KEY = {aircraft.key: aircraft for aircraft in FLEET}


def conventional_fleet():
    """Fleet entries the current fixed-wing/rotorcraft chain harness can fly."""
    return [x for x in FLEET if x.mode in ("fixed", "rotorcraft")]


def _slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")


def fleet_with_msfs_scan(path: str | Path | None = None,
                         fleet: list[FleetAircraft] | None = None) -> list[FleetAircraft]:
    """Merge tomorrow's static MSFS package scan into the inventory.

    The scanner supplies measured package facts but not range or runway
    performance. Positive scanned values replace conservative calibrations;
    missing values deliberately retain the conservative entry. Unmatched
    first-party scan rows are added so a default aircraft present on the
    user's install is not skipped merely because the pre-scan inventory did
    not name it.
    """
    fleet = list(fleet or FLEET)
    scan_path = Path(path) if path else Path(__file__).resolve().parent.parent / "reports" / "msfs_install_scan.json"
    if not scan_path.exists():
        return fleet
    try:
        rows = json.loads(scan_path.read_text(encoding="utf-8")).get("aircraft", [])
    except Exception:
        return fleet
    out = list(fleet)
    by_title = {x.title.lower(): i for i, x in enumerate(out) if x.sim == "msfs"}
    by_icao_mode = {(x.icao.upper(), x.mode): i for i, x in enumerate(out) if x.sim == "msfs"}
    for row in rows:
        if not isinstance(row, dict):
            continue
        title = str(row.get("title") or "").strip()
        icao = str(row.get("icao") or "").strip().upper()
        mode = str(row.get("mode") or "fixed")
        index = by_title.get(title.lower())
        if index is None and icao:
            index = by_icao_mode.get((icao, mode))
        updates = {}
        for attr, key in (
            ("mode", "mode"), ("propulsion", "propulsion"), ("engines", "engines"),
            ("cruise_kt", "cruise_kt"), ("ceiling_ft", "ceiling_ft"),
            ("stall_kt", "stall_kt"), ("vref_kt", "vref_kt"), ("fuel_gal", "fuel_gal"),
        ):
            value = row.get(key)
            if value in (None, "", 0, 0.0, "unknown"):
                continue
            updates[attr] = value
        if index is not None:
            current = out[index]
            note = (current.notes + "; measured MSFS package scan").strip("; ")
            out[index] = replace(current, notes=note, **updates)
            continue
        if not title or not icao:
            continue
        key = "msfs-scan-" + _slug(title)
        if any(x.key == key for x in out):
            continue
        entry = FleetAircraft(
            key=key, sim="msfs", title=title, icao=icao,
            mode=mode if mode in {"fixed", "rotorcraft"} else "fixed",
            propulsion=str(row.get("propulsion") or "piston"),
            engines=max(0, int(row.get("engines") or 1)),
            range_nm=500, cruise_kt=max(35, int(row.get("cruise_kt") or 120)),
            ceiling_ft=max(3000, int(row.get("ceiling_ft") or 14000)),
            runway_ft=0 if mode == "rotorcraft" else 1500,
            stall_kt=float(row.get("stall_kt") or (0.0 if mode == "rotorcraft" else 50.0)),
            vref_kt=float(row.get("vref_kt") or (55.0 if mode == "rotorcraft" else 70.0)),
            fuel_gal=float(row.get("fuel_gal") or 50.0),
            notes="added from first-party MSFS package scan; missing performance values remain conservative",
        )
        out.append(entry)
    return out
