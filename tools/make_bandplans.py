#!/usr/bin/env python3
"""Generates the detailed band plans in root/res/bandplans.

Each plan has three layers: bands (level 0), segments inside them (level 1: what each part of a band is for, with the
mode and bandwidth to use) and markers (single frequencies: calling channels, beacons, APRS, satellites...). The
IARU region plans are built from shared tables; each country plan starts from its region and replaces what differs.
Frequencies are in MHz here and written in Hz. Sources: IARU Region 1/2/3 band plans, RSGB, ARRL, WIA, JARL and DARC
band plans, Ofcom, FCC, ACMA and ITU allocation tables. They change: check the national plan before transmitting.

Run:  python tools/make_bandplans.py   (writes the files and adds a region to the other plans in the folder)
"""
import json
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "root", "res", "bandplans")


def hz(mhz):
    return int(round(mhz * 1e6))


class Plan:
    def __init__(self):
        self.bands, self.segs, self.marks = [], [], []

    def band(self, name, typ, a, b, mode="", bw=0, notes=""):
        self.bands.append(dict(name=name, type=typ, start=a, end=b, mode=mode, bw=bw, notes=notes))

    def seg(self, name, typ, a, b, mode="", bw=0, notes=""):
        self.segs.append(dict(name=name, type=typ, start=a, end=b, mode=mode, bw=bw, notes=notes))

    def mark(self, name, typ, f, mode="", bw=0, notes=""):
        self.marks.append(dict(name=name, type=typ, f=f, mode=mode, bw=bw, notes=notes))

    def clear(self, a, b):
        """Remove everything that lies inside a..b MHz (to replace it with a national version)."""
        self.bands = [x for x in self.bands if not (x["start"] >= a and x["end"] <= b)]
        self.segs = [x for x in self.segs if not (x["start"] >= a and x["end"] <= b)]
        self.marks = [x for x in self.marks if not (a <= x["f"] <= b)]

    def write(self, fname, name, country, code, region):
        def extra(d, x):
            if x["mode"]:
                d["mode"] = x["mode"]
            if x["bw"]:
                d["bandwidth"] = int(round(x["bw"] * 1000))
            if x["notes"]:
                d["notes"] = x["notes"]
            return d

        def item(x, level):
            d = {"name": x["name"], "type": x["type"], "start": hz(x["start"]), "end": hz(x["end"])}
            if level:
                d["level"] = level
            return extra(d, x)

        bands = [item(x, 0) for x in sorted(self.bands, key=lambda x: x["start"])]
        bands += [item(x, 1) for x in sorted(self.segs, key=lambda x: x["start"])]
        marks = [extra({"name": x["name"], "type": x["type"], "frequency": hz(x["f"])}, x)
                 for x in sorted(self.marks, key=lambda x: x["f"])]
        doc = {"name": name, "country_name": country, "country_code": code, "region": region,
               "author_name": "SDR++ band plan generator (tools/make_bandplans.py)",
               "author_url": "https://github.com/frankiehazell-design/SDRPlusPlus", "bands": bands, "markers": marks}
        with open(os.path.join(OUT, fname), "w", encoding="utf-8", newline="\n") as f:
            json.dump(doc, f, indent=2, ensure_ascii=False)
            f.write("\n")
        return len(bands), len(marks)


CW, USB, LSB, AM, NFM, WFM, RAW = "CW", "USB", "LSB", "AM", "NFM", "WFM", "RAW"


# ---------------------------------------------------------------------------------------------------------------
# Services heard everywhere (regional differences are added later)
# ---------------------------------------------------------------------------------------------------------------
def common(p, region):
    p.band("VLF/LF utilities", "utility", 0.009, 0.1485, notes="Navy transmitters, time signals")
    p.band("NDB", "navigation", 0.19, 0.5265, AM, 3, "Aeronautical non-directional beacons: Morse idents")
    p.mark("NAVTEX national", "marine", 0.490, USB, 0.5, "NAVTEX in the national language (SITOR-B, 100 Bd); Utility Decoder: NAVTEX")
    p.mark("NAVTEX", "marine", 0.518, USB, 0.5, "International NAVTEX (SITOR-B, 100 Bd): maritime safety; Utility Decoder: NAVTEX")
    sw = [("120m", 2.3, 2.495), ("90m", 3.2, 3.4), ("60m", 4.75, 5.06), ("49m", 5.9, 6.2), ("41m", 7.2 if region != 2 else 7.3, 7.45),
          ("31m", 9.4, 9.9), ("25m", 11.6, 12.1), ("22m", 13.57, 13.87), ("19m", 15.1, 15.8), ("16m", 17.48, 17.9),
          ("15m", 18.9, 19.02), ("13m", 21.45, 21.85), ("11m", 25.67, 26.1)]
    for n, a, b in sw:
        p.band(n + " Broadcast", "broadcast", a, b, AM, 9 if region != 2 else 10, "Shortwave broadcasting, AM (some DRM)")
    if region != 2:
        p.band("75m Broadcast", "broadcast", 3.95, 4.0, AM, 9)
    for a, b in [(2.85, 3.025), (3.4, 3.5), (4.65, 4.7), (5.45, 5.68), (6.525, 6.685), (8.815, 8.965), (10.005, 10.1),
                 (11.275, 11.4), (13.26, 13.36), (17.9, 17.97), (21.924, 22.0)]:
        p.band("Aero HF", "aviation", a, b, USB, 2.8, "Aeronautical mobile (route): oceanic HF voice, HFDL, Selcal")
    for f, n in [(2.872, "Shanwick"), (5.598, "Shanwick"), (8.879, "Shanwick"), (8.891, "Shanwick"), (11.279, "Shanwick"),
                 (13.306, "Shanwick"), (5.616, "Gander"), (8.864, "Gander"), (13.291, "Gander")]:
        p.mark(n, "aviation", f, USB, 2.8, "North Atlantic oceanic control; Utility Decoder: Selcal")
    for f in [5.505, 8.957, 13.264, 6.604, 10.051, 3.413]:
        p.mark("VOLMET", "aviation", f, USB, 2.8, "Aviation weather broadcasts (Shannon / New York / Gander VOLMET)")
    for f in [8.942, 8.977, 10.081, 11.312, 11.348, 13.276, 13.321, 17.967, 21.937, 6.646, 5.529, 4.681]:
        p.mark("HFDL", "aviation", f, USB, 3, "HF Data Link (1800 Bd PSK bursts); Utility Decoder: HFDL")
    for a, b in [(4.063, 4.438), (6.2, 6.525), (8.195, 8.815), (12.23, 13.2), (16.36, 17.41), (18.78, 18.9), (19.68, 19.8),
                 (22.0, 22.855), (25.07, 25.21), (26.1, 26.175)]:
        p.band("Maritime HF", "marine", a, b, USB, 2.8, "Maritime mobile: ship-shore voice, DSC, NAVTEX, weather fax")
    p.mark("MF distress", "marine", 2.182, USB, 2.8, "Old MF voice distress frequency")
    for f in [2.1875, 4.2075, 6.312, 8.4145, 12.577, 16.8045]:
        p.mark("DSC distress", "emergency", f, USB, 0.5, "GMDSS Digital Selective Calling (100 Bd FSK); DSC decoder")
    p.mark("NAVTEX HF", "marine", 4.2095, USB, 0.5, "HF NAVTEX (SITOR-B)")
    for f in [2.5, 5.0, 10.0, 15.0, 20.0, 25.0]:
        p.mark("WWV/WWVH", "time", f, AM, 6, "US standard time and frequency (Fort Collins / Hawaii)")
    for f in [3.33, 7.85, 14.67]:
        p.mark("CHU", "time", f, USB, 3, "Canadian time signal (voice and 300 Bd time code)")
    p.band("CB 27 MHz", "land_mobile", 26.965, 27.405, AM, 8, "Citizens band, 40 channels (FM in Europe, AM/SSB elsewhere)")
    p.mark("CB ch 9", "emergency", 27.065, AM, 8, "CB emergency channel")
    p.mark("CB ch 19", "land_mobile", 27.185, AM, 8, "CB road / calling channel")
    p.band("Aero Nav", "navigation", 108.0, 117.975, AM, 25, "ILS localisers (108-112 MHz, odd tenths) and VORs; Utility Decoder: ILS")
    p.band("Airband", "aviation", 118.0, 137.0, AM, 8.33, "Civil air traffic control, AM, 25 and 8.33 kHz channels")
    p.mark("Air distress", "emergency", 121.5, AM, 8.33, "International aeronautical emergency; ELT sweep tones (Utility Decoder: ELT)")
    p.mark("SAR", "aviation", 123.1, AM, 8.33, "Search and rescue on-scene")
    p.mark("Air-to-air", "aviation", 123.45, AM, 8.33)
    p.mark("ACARS", "aviation", 131.55, AM, 8.33, "ACARS world primary (2400 Bd MSK); ACARS decoder")
    p.mark("VDL2", "aviation", 136.975, AM, 25, "VDL Mode 2 common signalling channel; VDL2 decoder")
    p.band("Weather sats", "weather", 137.0, 138.0, NFM, 40, "Polar orbiting weather satellites (NOAA APT, Meteor LRPT)")
    p.mark("NOAA 15", "weather", 137.62, NFM, 40, "APT pictures; APT decoder")
    p.mark("NOAA 18", "weather", 137.9125, NFM, 40, "APT pictures; APT decoder")
    p.mark("NOAA 19", "weather", 137.1, NFM, 40, "APT pictures; APT decoder")
    p.mark("Meteor-M LRPT", "weather", 137.9, RAW, 150, "Meteor-M N2-3/N2-4 LRPT (72 kbit/s QPSK); Meteor decoder")
    p.band("Marine VHF", "marine", 156.0, 162.025, NFM, 16, "Maritime VHF, 25 kHz channels")
    for ch, f, n in [(16, 156.8, "distress & calling"), (70, 156.525, "DSC"), (6, 156.3, "ship-ship"),
                     (13, 156.65, "bridge-bridge"), (8, 156.4, "ship-ship"), (12, 156.6, "port operations"),
                     (14, 156.7, "port operations"), (72, 156.625, "ship-ship"), (77, 156.875, "ship-ship")]:
        p.mark("Ch %d" % ch, "emergency" if ch in (16, 70) else "marine", f, NFM, 16, "Marine channel %d: %s" % (ch, n))
    p.mark("AIS 1", "marine", 161.975, NFM, 25, "Ship positions (9600 bit/s GMSK); AIS decoder")
    p.mark("AIS 2", "marine", 162.025, NFM, 25, "Ship positions (9600 bit/s GMSK); AIS decoder")
    p.band("Military air", "military", 225.0, 400.0, AM, 25, "Military aviation UHF (AM)")
    p.mark("Mil guard", "emergency", 243.0, AM, 25, "Military aeronautical emergency")
    p.band("Radiosondes", "weather", 400.15, 406.0, NFM, 12, "Weather balloon sondes (RS41, M10/M20, DFM, iMet); radiosonde decoders")
    p.band("406 beacons", "emergency", 406.0, 406.1, RAW, 3, "COSPAS-SARSAT distress beacons (EPIRB, PLB, ELT); beacon decoder")
    p.band("Radio astronomy", "radio_astronomy", 1400.0, 1427.0, RAW, 0, "Protected: no transmissions")
    p.mark("Hydrogen line", "radio_astronomy", 1420.405751, RAW, 0, "Neutral hydrogen 21 cm line: needs a dish or horn and long averaging")
    p.band("DME/TACAN", "navigation", 960.0, 1164.0, RAW, 0, "Aircraft distance measuring, secondary radar")
    p.mark("Mode S uplink", "aviation", 1030.0, RAW, 2000, "Secondary radar interrogations")
    p.mark("ADS-B / Mode S", "aviation", 1090.0, RAW, 2000, "Aircraft positions and identities; ADS-B decoder")
    p.band("GNSS L5/E5", "navigation", 1164.0, 1215.0)
    p.band("GNSS L2", "navigation", 1215.0, 1240.0)
    p.mark("GPS L5", "navigation", 1176.45, RAW, 2000)
    p.mark("GPS L2", "navigation", 1227.6, RAW, 2000)
    p.band("Inmarsat", "satellite", 1525.0, 1559.0, RAW, 5, "L-band mobile satellite downlinks (needs an L-band patch)")
    p.mark("Inmarsat-C", "satellite", 1537.70, RAW, 5, "Inmarsat-C NCS (1200 Bd BPSK), varies by ocean region; Utility Decoder: Inmarsat-C")
    p.mark("Inmarsat-C", "satellite", 1541.45, RAW, 5, "Inmarsat-C NCS (EMEA region, typical)")
    p.band("GNSS L1", "navigation", 1559.0, 1610.0, RAW, 2000, "GPS, Galileo, BeiDou, GLONASS: needs an active antenna (bias-tee)")
    p.mark("GPS L1", "navigation", 1575.42, RAW, 2000, "GPS/Galileo L1; Utility Decoder: GPS L1 lists the satellites")
    p.mark("GLONASS L1", "navigation", 1602.0, RAW, 8000)
    p.band("Iridium", "satellite", 1616.0, 1626.5, RAW, 40, "Iridium satellite phones and pagers (25 kBd QPSK bursts)")
    p.mark("Iridium ring alert", "satellite", 1626.27, RAW, 40, "Ring alert / simplex channel; Utility Decoder: Iridium")
    p.band("Met sats L-band", "weather", 1690.0, 1710.0, RAW, 2400, "HRPT / AHRPT downlinks: needs a tracking dish")
    p.mark("NOAA 19 HRPT", "weather", 1698.0, RAW, 2400, "665 kbit/s HRPT; Utility Decoder: NOAA HRPT")
    p.mark("Metop AHRPT", "weather", 1701.3, RAW, 3000)
    p.mark("NOAA 15 HRPT", "weather", 1702.5, RAW, 2400)
    p.mark("NOAA 18 HRPT", "weather", 1707.0, RAW, 2400)
    p.band("ISM 2.4 GHz", "ism", 2400.0, 2483.5, RAW, 0, "Wi-Fi, Bluetooth, microwave ovens")
    p.band("QO-100", "satellite", 10489.5, 10500.0, USB, 2.7, "Es'hail-2 amateur transponders (needs a dish and LNB)")
    p.seg("QO-100 NB", "satellite", 10489.5, 10490.0, USB, 2.7, "Narrowband transponder: SSB, CW, digital")
    p.seg("QO-100 WB", "atv", 10491.0, 10499.0, RAW, 0, "Wideband transponder: DVB-S2 amateur TV")
    p.mark("QO-100 CW beacon", "beacon", 10489.5, CW, 0.5, "Lower CW beacon")
    p.mark("QO-100 PSK beacon", "beacon", 10489.75, USB, 2.7, "Middle PSK beacon")


# ---------------------------------------------------------------------------------------------------------------
# Amateur bands: IARU Region 1 (Europe, Africa, Middle East)
# ---------------------------------------------------------------------------------------------------------------
def ham_hf_r1(p):
    A = "amateur"
    p.band("2200m", A, 0.1357, 0.1378, CW, 0.2, "CW and weak signal modes (QRSS, WSPR)")
    p.mark("WSPR", "digital", 0.1375, USB, 0.2)
    p.band("630m", A, 0.472, 0.479, CW, 0.2, "CW and weak signal digital")
    p.mark("FT8", "digital", 0.474, USB, 3)
    p.mark("WSPR", "digital", 0.4742, USB, 0.2)
    p.band("160m", A, 1.81, 2.0)
    p.seg("CW", "cw", 1.81, 1.838, CW, 0.5)
    p.seg("Digi", "digital", 1.838, 1.843, USB, 3, "Narrow digital modes")
    p.seg("All modes", "ssb", 1.843, 2.0, LSB, 2.7, "SSB phone")
    p.mark("QRP CW", "cw", 1.836, CW, 0.5)
    p.mark("WSPR", "digital", 1.8366, USB, 0.2, "Utility Decoder: WSPR")
    p.mark("FT8", "digital", 1.84, USB, 3, "FT8 dial frequency; Utility Decoder: FT8")
    p.band("80m", A, 3.5, 3.8)
    p.seg("CW DX", "cw", 3.5, 3.51, CW, 0.5, "Intercontinental priority")
    p.seg("CW", "cw", 3.51, 3.57, CW, 0.5, "CW contests preferred 3510-3560")
    p.seg("Digi", "digital", 3.57, 3.6, USB, 3, "Narrow digital modes; 3590-3600 automatically controlled")
    p.seg("All modes", "ssb", 3.6, 3.8, LSB, 2.7, "SSB phone (contests 3600-3650 and 3700-3800)")
    p.mark("QRS CW", "cw", 3.555, CW, 0.5)
    p.mark("QRP CW", "cw", 3.56, CW, 0.5)
    p.mark("WSPR", "digital", 3.5686, USB, 0.2, "Utility Decoder: WSPR")
    p.mark("FT8", "digital", 3.573, USB, 3, "Utility Decoder: FT8")
    p.mark("FT4", "digital", 3.575, USB, 3, "Utility Decoder: FT4")
    p.mark("SSB QRP", "ssb", 3.69, LSB, 2.7)
    p.mark("SSTV", "ssb", 3.735, LSB, 2.7, "Image modes centre")
    p.mark("Emergency", "emergency", 3.76, LSB, 2.7, "Region 1 emergency centre of activity")
    p.band("60m", A, 5.3515, 5.3665, USB, 2.7, "WRC-15 secondary allocation (15 W EIRP)")
    p.seg("CW/narrow", "cw", 5.3515, 5.354, CW, 0.5)
    p.seg("All modes", "ssb", 5.354, 5.366, USB, 2.7)
    p.seg("Weak signal", "digital", 5.366, 5.3665, USB, 0.5)
    p.mark("FT8", "digital", 5.357, USB, 3)
    p.band("40m", A, 7.0, 7.2)
    p.seg("CW", "cw", 7.0, 7.04, CW, 0.5)
    p.seg("Digi", "digital", 7.04, 7.06, USB, 3, "Narrow digital; 7047-7053 automatically controlled")
    p.seg("All modes", "ssb", 7.06, 7.2, LSB, 2.7, "SSB phone; DX priority 7175-7200")
    p.mark("QRP CW", "cw", 7.03, CW, 0.5)
    p.mark("WSPR", "digital", 7.0386, USB, 0.2)
    p.mark("FT4", "digital", 7.0475, USB, 3)
    p.mark("Digital voice", "digital", 7.07, LSB, 2.7)
    p.mark("FT8", "digital", 7.074, USB, 3, "FT8 dial (by convention inside the all-mode segment)")
    p.mark("SSB QRP", "ssb", 7.09, LSB, 2.7)
    p.mark("Emergency", "emergency", 7.11, LSB, 2.7, "Region 1 emergency centre of activity")
    p.mark("SSTV", "ssb", 7.165, LSB, 2.7)
    p.band("30m", A, 10.1, 10.15, CW, 0.5, "CW and narrow digital only: no phone")
    p.seg("CW", "cw", 10.1, 10.13, CW, 0.5)
    p.seg("Digi", "digital", 10.13, 10.15, USB, 3)
    p.mark("QRP CW", "cw", 10.116, CW, 0.5)
    p.mark("FT8", "digital", 10.136, USB, 3)
    p.mark("WSPR", "digital", 10.1387, USB, 0.2)
    p.mark("FT4", "digital", 10.14, USB, 3)
    p.band("20m", A, 14.0, 14.35)
    p.seg("CW", "cw", 14.0, 14.07, CW, 0.5, "CW contests 14000-14060")
    p.seg("Digi", "digital", 14.07, 14.099, USB, 3, "Narrow digital; 14089-14099 automatically controlled")
    p.seg("Beacons", "beacon", 14.099, 14.101, CW, 0.5, "IARU/NCDXF beacons")
    p.seg("All modes", "ssb", 14.101, 14.35, USB, 2.7, "SSB phone; 14101-14112 digital automatic")
    p.mark("QRS CW", "cw", 14.055, CW, 0.5)
    p.mark("QRP CW", "cw", 14.06, CW, 0.5)
    p.mark("FT8", "digital", 14.074, USB, 3, "Utility Decoder: FT8")
    p.mark("FT4", "digital", 14.08, USB, 3)
    p.mark("WSPR", "digital", 14.0956, USB, 0.2, "Utility Decoder: WSPR")
    p.mark("NCDXF beacons", "beacon", 14.1, CW, 0.5, "18 beacons in turn, 10 s each")
    p.mark("Digital voice", "digital", 14.13, USB, 2.7)
    p.mark("DXpeditions", "ssb", 14.195, USB, 2.7, "Priority for DXpeditions")
    p.mark("SSTV", "ssb", 14.23, USB, 2.7, "Image modes centre")
    p.mark("SSB QRP", "ssb", 14.285, USB, 2.7)
    p.mark("Emergency", "emergency", 14.3, USB, 2.7, "Global emergency centre of activity")
    p.band("17m", A, 18.068, 18.168)
    p.seg("CW", "cw", 18.068, 18.095, CW, 0.5)
    p.seg("Digi", "digital", 18.095, 18.109, USB, 3)
    p.seg("Beacons", "beacon", 18.109, 18.111, CW, 0.5)
    p.seg("All modes", "ssb", 18.111, 18.168, USB, 2.7)
    p.mark("QRP CW", "cw", 18.086, CW, 0.5)
    p.mark("FT8", "digital", 18.1, USB, 3)
    p.mark("FT4", "digital", 18.104, USB, 3)
    p.mark("WSPR", "digital", 18.1046, USB, 0.2)
    p.mark("NCDXF beacons", "beacon", 18.11, CW, 0.5)
    p.mark("SSB QRP", "ssb", 18.13, USB, 2.7)
    p.mark("Emergency", "emergency", 18.16, USB, 2.7)
    p.band("15m", A, 21.0, 21.45)
    p.seg("CW", "cw", 21.0, 21.07, CW, 0.5)
    p.seg("Digi", "digital", 21.07, 21.12, USB, 3, "21090-21120 automatically controlled")
    p.seg("CW", "cw", 21.12, 21.149, CW, 0.5)
    p.seg("Beacons", "beacon", 21.149, 21.151, CW, 0.5)
    p.seg("All modes", "ssb", 21.151, 21.45, USB, 2.7)
    p.mark("QRP CW", "cw", 21.06, CW, 0.5)
    p.mark("FT8", "digital", 21.074, USB, 3)
    p.mark("WSPR", "digital", 21.0946, USB, 0.2)
    p.mark("FT4", "digital", 21.14, USB, 3)
    p.mark("NCDXF beacons", "beacon", 21.15, CW, 0.5)
    p.mark("Digital voice", "digital", 21.18, USB, 2.7)
    p.mark("SSB QRP", "ssb", 21.285, USB, 2.7)
    p.mark("SSTV", "ssb", 21.34, USB, 2.7)
    p.mark("Emergency", "emergency", 21.36, USB, 2.7)
    p.band("12m", A, 24.89, 24.99)
    p.seg("CW", "cw", 24.89, 24.915, CW, 0.5)
    p.seg("Digi", "digital", 24.915, 24.929, USB, 3)
    p.seg("Beacons", "beacon", 24.929, 24.931, CW, 0.5)
    p.seg("All modes", "ssb", 24.931, 24.99, USB, 2.7)
    p.mark("QRP CW", "cw", 24.906, CW, 0.5)
    p.mark("FT8", "digital", 24.915, USB, 3)
    p.mark("FT4", "digital", 24.919, USB, 3)
    p.mark("WSPR", "digital", 24.9246, USB, 0.2)
    p.mark("NCDXF beacons", "beacon", 24.93, CW, 0.5)
    p.mark("SSB QRP", "ssb", 24.95, USB, 2.7)
    p.band("10m", A, 28.0, 29.7)
    p.seg("CW", "cw", 28.0, 28.07, CW, 0.5)
    p.seg("Digi", "digital", 28.07, 28.19, USB, 3, "28120-28150 automatically controlled")
    p.seg("Beacons", "beacon", 28.19, 28.3, CW, 0.5, "Regional and IARU beacons")
    p.seg("All modes", "ssb", 28.3, 29.1, USB, 2.7, "SSB phone; 28300-28320 digital automatic")
    p.seg("FM simplex", "fm", 29.1, 29.2, NFM, 10)
    p.seg("Digi", "digital", 29.2, 29.3, NFM, 10, "Digital, automatically controlled")
    p.seg("Satellite", "satellite", 29.3, 29.51, USB, 2.7, "Satellite downlinks")
    p.seg("FM rpt in", "repeater", 29.52, 29.59, NFM, 10, "Repeater inputs (RH1-RH8)")
    p.seg("FM", "fm", 29.59, 29.62, NFM, 10, "FM calling and simplex")
    p.seg("FM rpt out", "repeater", 29.62, 29.7, NFM, 10, "Repeater outputs")
    p.mark("QRS CW", "cw", 28.055, CW, 0.5)
    p.mark("QRP CW", "cw", 28.06, CW, 0.5)
    p.mark("FT8", "digital", 28.074, USB, 3)
    p.mark("WSPR", "digital", 28.1246, USB, 0.2)
    p.mark("FT4", "digital", 28.18, USB, 3)
    p.mark("NCDXF beacons", "beacon", 28.2, CW, 0.5)
    p.mark("Digital voice", "digital", 28.33, USB, 2.7)
    p.mark("SSB QRP", "ssb", 28.36, USB, 2.7)
    p.mark("SSTV", "ssb", 28.68, USB, 2.7)
    p.mark("FM calling", "calling", 29.6, NFM, 10)


def ham_vhf_r1(p):
    A = "amateur"
    p.band("6m", A, 50.0, 52.0)
    p.seg("CW", "cw", 50.0, 50.1, CW, 0.5, "CW only; 50.000-50.030 beacons")
    p.seg("SSB/CW DX", "ssb", 50.1, 50.13, USB, 2.7, "Intercontinental")
    p.seg("SSB/CW", "ssb", 50.13, 50.3, USB, 2.7)
    p.seg("MGM", "digital", 50.3, 50.4, USB, 3, "Narrow digital (FT8, MSK144, JT65)")
    p.seg("Beacons", "beacon", 50.4, 50.5, CW, 0.5)
    p.seg("All modes", "all_modes", 50.5, 51.41, USB, 2.7, "Includes digital communications 50.62-50.75")
    p.seg("FM simplex", "fm", 51.41, 51.59, NFM, 12.5)
    p.seg("FM repeaters", "repeater", 51.81, 51.99, NFM, 12.5, "Outputs (inputs 51.21-51.39)")
    p.mark("CW calling", "calling", 50.09, CW, 0.5, "Intercontinental CW calling")
    p.mark("SSB DX calling", "calling", 50.11, USB, 2.7)
    p.mark("SSB calling", "calling", 50.15, USB, 2.7)
    p.mark("MSK144", "digital", 50.28, USB, 3, "Meteor scatter")
    p.mark("FT8", "digital", 50.313, USB, 3)
    p.mark("FT4", "digital", 50.318, USB, 3)
    p.mark("FM calling", "calling", 51.51, NFM, 12.5)
    p.band("2m", A, 144.0, 146.0)
    p.seg("EME", "all_modes", 144.0, 144.025, CW, 0.5, "Moonbounce and satellite")
    p.seg("CW", "cw", 144.025, 144.1, CW, 0.5)
    p.seg("CW/MGM", "cw", 144.1, 144.15, CW, 0.5, "CW and digital (EME JT65 144.120-144.160)")
    p.seg("SSB/CW/MGM", "ssb", 144.15, 144.4, USB, 2.7)
    p.seg("Beacons", "beacon", 144.4, 144.491, CW, 0.5, "Beacons only")
    p.seg("All modes", "all_modes", 144.5, 144.794, USB, 2.7, "SSTV, RTTY, ATV talkback, linear transponders")
    p.seg("Digital", "data", 144.794, 144.99, NFM, 12.5, "Digital communications: APRS, packet")
    p.seg("FM rpt in", "repeater", 144.99, 145.194, NFM, 12.5, "Repeater inputs (RV46-RV63), -600 kHz")
    p.seg("Space", "satellite", 145.194, 145.206, NFM, 12.5)
    p.seg("FM simplex", "fm", 145.206, 145.594, NFM, 12.5, "FM / digital voice simplex")
    p.seg("FM rpt out", "repeater", 145.594, 145.794, NFM, 12.5, "Repeater outputs (RV46-RV63)")
    p.seg("Space", "satellite", 145.794, 145.806, NFM, 12.5)
    p.seg("Satellite", "satellite", 145.806, 146.0, NFM, 12.5, "Amateur satellites only")
    p.mark("CW calling", "calling", 144.05, CW, 0.5)
    p.mark("MS CW", "cw", 144.1, CW, 0.5, "Meteor scatter random CW")
    p.mark("FT4", "digital", 144.17, USB, 3)
    p.mark("FT8", "digital", 144.174, USB, 3)
    p.mark("SSB calling", "calling", 144.3, USB, 2.7)
    p.mark("MSK144", "digital", 144.36, USB, 3, "Meteor scatter")
    p.mark("SSTV", "ssb", 144.5, USB, 2.7)
    p.mark("ATV talkback", "ssb", 144.75, USB, 2.7)
    p.mark("APRS", "data", 144.8, NFM, 12.5, "1200 Bd AFSK packet; APRS decoder")
    p.mark("DV calling", "digital", 145.375, NFM, 12.5, "Digital voice calling (D-STAR/DMR/C4FM)")
    p.mark("FM calling", "calling", 145.5, NFM, 12.5)
    p.mark("ISS voice", "satellite", 145.8, NFM, 12.5, "ISS crew voice / SSTV downlink")
    p.mark("APRS sat", "satellite", 145.825, NFM, 12.5, "ISS and satellite APRS digipeaters")
    p.band("70cm", A, 430.0, 440.0)
    p.seg("FM/digital", "repeater", 430.0, 432.0, NFM, 12.5, "Repeaters (7.6 MHz shift) and links; varies by country")
    p.seg("EME", "all_modes", 432.0, 432.025, CW, 0.5)
    p.seg("CW", "cw", 432.025, 432.1, CW, 0.5)
    p.seg("SSB/CW/MGM", "ssb", 432.1, 432.4, USB, 2.7)
    p.seg("Beacons", "beacon", 432.4, 432.49, CW, 0.5)
    p.seg("All modes", "all_modes", 432.5, 432.994, USB, 2.7, "Linear transponders, digital")
    p.seg("FM rpt out", "repeater", 433.0, 433.4, NFM, 12.5, "Repeater outputs, +1.6 MHz input")
    p.seg("FM simplex", "fm", 433.4, 434.6, NFM, 12.5)
    p.seg("FM rpt in", "repeater", 434.6, 435.0, NFM, 12.5, "Repeater inputs")
    p.seg("Satellite", "satellite", 435.0, 438.0, NFM, 12.5, "Amateur satellites only")
    p.seg("DATV/rpt", "atv", 438.0, 440.0, NFM, 12.5, "Digital ATV, digital voice repeaters (7.6 MHz shift)")
    p.mark("CW centre", "cw", 432.05, CW, 0.5)
    p.mark("FT8", "digital", 432.174, USB, 3)
    p.mark("SSB calling", "calling", 432.2, USB, 2.7)
    p.mark("APRS", "data", 432.5, NFM, 12.5, "70cm APRS (some countries)")
    p.mark("DV calling", "digital", 433.45, NFM, 12.5)
    p.mark("FM calling", "calling", 433.5, NFM, 12.5)
    p.mark("ISS FM", "satellite", 437.8, NFM, 12.5, "ISS cross-band repeater downlink")
    p.band("23cm", A, 1240.0, 1300.0)
    p.seg("All modes", "all_modes", 1240.0, 1243.25, USB, 2.7)
    p.seg("ATV", "atv", 1243.25, 1260.0, RAW, 0)
    p.seg("Satellite up", "satellite", 1260.0, 1270.0, USB, 2.7)
    p.seg("Digital", "data", 1270.0, 1272.0, NFM, 25)
    p.seg("ATV/repeaters", "atv", 1272.0, 1291.0, RAW, 0)
    p.seg("FM rpt in", "repeater", 1291.0, 1291.5, NFM, 12.5)
    p.seg("EME/CW", "cw", 1296.0, 1296.15, CW, 0.5)
    p.seg("SSB/CW", "ssb", 1296.15, 1296.8, USB, 2.7)
    p.seg("Beacons", "beacon", 1296.8, 1296.994, CW, 0.5)
    p.seg("FM rpt out", "repeater", 1297.0, 1297.5, NFM, 12.5)
    p.seg("FM simplex", "fm", 1297.5, 1298.0, NFM, 12.5)
    p.seg("All modes", "all_modes", 1298.0, 1300.0, NFM, 25)
    p.mark("SSB calling", "calling", 1296.2, USB, 2.7)
    p.mark("FM calling", "calling", 1297.5, NFM, 12.5)
    p.band("13cm", A, 2300.0, 2450.0, notes="2320.2 narrowband calling; shared with ISM 2400-2450")
    p.mark("SSB calling", "calling", 2320.2, USB, 2.7)


def services_r1(p):
    p.band("Long Wave", "broadcast", 0.1485, 0.2835, AM, 9)
    p.band("Medium Wave", "broadcast", 0.5265, 1.6065, AM, 9)
    p.band("FM Broadcast", "broadcast", 87.5, 108.0, WFM, 200, "FM radio with RDS")
    p.band("DAB Band III", "broadcast", 174.0, 240.0, RAW, 1536, "Digital radio multiplexes (1.5 MHz each); Utility Decoder: DAB")
    dab = [("5A", 174.928), ("5B", 176.64), ("5C", 178.352), ("5D", 180.064), ("6A", 181.936), ("6B", 183.648), ("6C", 185.36),
           ("6D", 187.072), ("7A", 188.928), ("7B", 190.64), ("7C", 192.352), ("7D", 194.064), ("8A", 195.936), ("8B", 197.648),
           ("8C", 199.36), ("8D", 201.072), ("9A", 202.928), ("9B", 204.64), ("9C", 206.352), ("9D", 208.064), ("10A", 209.936),
           ("10B", 211.648), ("10C", 213.36), ("10D", 215.072), ("11A", 216.928), ("11B", 218.64), ("11C", 220.352), ("11D", 222.064),
           ("12A", 223.936), ("12B", 225.648), ("12C", 227.36), ("12D", 229.072), ("13A", 230.784), ("13B", 232.496), ("13C", 234.208),
           ("13D", 235.776), ("13E", 237.488), ("13F", 239.2)]
    for n, f in dab:
        p.seg("DAB " + n, "broadcast", f - 0.768, f + 0.768, RAW, 1536, "DAB block %s, centre %.3f MHz" % (n, f))
    p.band("SRD 169", "ism", 169.4, 169.475, NFM, 12.5, "Wireless M-Bus N mode meters, social alarms")
    p.band("TETRA", "land_mobile", 380.0, 400.0, RAW, 25, "Emergency services TETRA (encrypted): decoders show cell info only")
    p.band("ISM 433", "ism", 433.05, 434.79, RAW, 200, "Weather stations, sensors, remotes; ISM decoder")
    p.mark("433.92", "ism", 433.92, RAW, 200, "Most 433 MHz devices: weather sensors, TPMS; ISM decoder")
    p.band("PMR446", "land_mobile", 446.0, 446.2, NFM, 12.5, "Licence-free radios: 16 analogue channels, digital dPMR/DMR")
    for i in range(16):
        p.mark("PMR %d" % (i + 1), "land_mobile", 446.00625 + 0.0125 * i, NFM, 12.5, "PMR446 channel %d" % (i + 1))
    p.band("DVB-T", "broadcast", 470.0, 694.0, RAW, 0, "Terrestrial TV: 8 MHz multiplexes, too wide for an RTL-SDR to decode")
    for ch in range(21, 49):
        f = 474 + 8 * (ch - 21)
        p.seg("TV ch %d" % ch, "broadcast", f - 4, f + 4, RAW, 0, "UHF channel %d, centre %d MHz" % (ch, f))
    p.band("LTE 800", "cellular", 791.0, 821.0)
    p.band("LTE 800 up", "cellular", 832.0, 862.0)
    p.band("SRD 868", "ism", 863.0, 870.0, RAW, 125, "Short range devices: LoRa, Sigfox, Z-Wave, M-Bus, alarms")
    p.seg("SRD", "ism", 863.0, 868.0, RAW, 125)
    p.seg("SRD 868.0-868.6", "ism", 868.0, 868.6, RAW, 125, "LoRaWAN EU868 default channels")
    p.seg("SRD 868.7-869.2", "ism", 868.7, 869.2, RAW, 125)
    p.seg("SRD 869.4-869.65", "ism", 869.4, 869.65, RAW, 250, "High power (500 mW): Meshtastic EU, LoRa downlinks")
    for f in [868.1, 868.3, 868.5]:
        p.mark("LoRaWAN", "ism", f, RAW, 125, "EU868 default channel; Utility Decoder: LoRa 125 kHz")
    p.mark("Sigfox", "ism", 868.13, RAW, 1)
    p.mark("wM-Bus S", "ism", 868.3, RAW, 200)
    p.mark("Z-Wave", "ism", 868.42, RAW, 200, "Z-Wave home automation; Utility Decoder")
    p.mark("wM-Bus C/T", "ism", 868.95, RAW, 200, "Wireless M-Bus meters (C/T modes); Utility Decoder")
    p.mark("Meshtastic", "ism", 869.525, RAW, 250, "Meshtastic EU LongFast (SF11, 250 kHz); Utility Decoder: LoRa 250 kHz")
    p.band("GSM 900 up", "cellular", 880.0, 915.0)
    p.band("GSM 900", "cellular", 925.0, 960.0, RAW, 200, "GSM/LTE/5G downlinks")
    p.band("GSM 1800", "cellular", 1805.0, 1880.0)


def region1():
    p = Plan()
    common(p, 1)
    ham_hf_r1(p)
    ham_vhf_r1(p)
    services_r1(p)
    p.mark("MSF", "time", 0.06, USB, 0.5, "UK time signal (Anthorn); Utility Decoder: MSF")
    p.mark("DCF77", "time", 0.0775, USB, 0.5, "German time signal (Mainflingen)")
    p.mark("ACARS Europe 2", "aviation", 131.525, AM, 8.33)
    p.mark("ACARS Europe", "aviation", 131.725, AM, 8.33, "ACARS European primary; ACARS decoder")
    p.mark("NATO SAR", "aviation", 282.8, AM, 25)
    return p


# ---------------------------------------------------------------------------------------------------------------
# IARU Region 2 (the Americas): ARRL-style plan
# ---------------------------------------------------------------------------------------------------------------
def ham_r2(p):
    A = "amateur"
    p.band("2200m", A, 0.1357, 0.1378, CW, 0.2)
    p.band("630m", A, 0.472, 0.479, CW, 0.2)
    p.mark("WSPR", "digital", 0.4742, USB, 0.2)
    p.band("160m", A, 1.8, 2.0)
    p.seg("CW/digital", "cw", 1.8, 1.843, CW, 0.5)
    p.seg("Phone", "ssb", 1.843, 2.0, LSB, 2.7)
    p.mark("WSPR", "digital", 1.8366, USB, 0.2)
    p.mark("FT8", "digital", 1.84, USB, 3)
    p.band("80m", A, 3.5, 4.0)
    p.seg("CW", "cw", 3.5, 3.57, CW, 0.5)
    p.seg("RTTY/data", "digital", 3.57, 3.6, USB, 3)
    p.seg("Phone", "ssb", 3.6, 4.0, LSB, 2.7, "75m phone")
    p.mark("WSPR", "digital", 3.5686, USB, 0.2)
    p.mark("FT8", "digital", 3.573, USB, 3)
    p.mark("SSTV", "ssb", 3.845, LSB, 2.7)
    p.mark("AM calling", "calling", 3.885, AM, 6)
    p.band("60m", A, 5.3305, 5.4065, USB, 2.7, "Five channels plus 5351.5-5366.5 (USB dial frequencies)")
    for f in [5.3305, 5.3465, 5.357, 5.3715, 5.4035]:
        p.mark("60m channel", "ssb", f, USB, 2.7, "USB dial frequency, 100 W ERP")
    p.band("40m", A, 7.0, 7.3)
    p.seg("CW", "cw", 7.0, 7.04, CW, 0.5)
    p.seg("RTTY/data", "digital", 7.04, 7.125, USB, 3)
    p.seg("Phone", "ssb", 7.125, 7.3, LSB, 2.7)
    p.mark("WSPR", "digital", 7.0386, USB, 0.2)
    p.mark("FT4", "digital", 7.0475, USB, 3)
    p.mark("FT8", "digital", 7.074, USB, 3)
    p.mark("SSTV", "ssb", 7.171, LSB, 2.7)
    p.mark("AM calling", "calling", 7.29, AM, 6)
    p.band("30m", A, 10.1, 10.15, CW, 0.5, "CW and data only")
    p.seg("CW", "cw", 10.1, 10.13, CW, 0.5)
    p.seg("RTTY/data", "digital", 10.13, 10.15, USB, 3)
    p.mark("FT8", "digital", 10.136, USB, 3)
    p.mark("WSPR", "digital", 10.1387, USB, 0.2)
    p.band("20m", A, 14.0, 14.35)
    p.seg("CW", "cw", 14.0, 14.07, CW, 0.5)
    p.seg("RTTY/data", "digital", 14.07, 14.0995, USB, 3)
    p.seg("Beacons", "beacon", 14.0995, 14.1005, CW, 0.5)
    p.seg("CW/data", "digital", 14.1005, 14.15, USB, 3)
    p.seg("Phone", "ssb", 14.15, 14.35, USB, 2.7)
    p.mark("FT8", "digital", 14.074, USB, 3)
    p.mark("FT4", "digital", 14.08, USB, 3)
    p.mark("WSPR", "digital", 14.0956, USB, 0.2)
    p.mark("NCDXF beacons", "beacon", 14.1, CW, 0.5)
    p.mark("SSTV", "ssb", 14.23, USB, 2.7)
    p.mark("AM calling", "calling", 14.286, AM, 6)
    p.mark("Emergency", "emergency", 14.3, USB, 2.7, "Maritime mobile service net / global emergency")
    p.band("17m", A, 18.068, 18.168)
    p.seg("CW/data", "cw", 18.068, 18.11, CW, 0.5)
    p.seg("Phone", "ssb", 18.11, 18.168, USB, 2.7)
    p.mark("FT8", "digital", 18.1, USB, 3)
    p.mark("NCDXF beacons", "beacon", 18.11, CW, 0.5)
    p.band("15m", A, 21.0, 21.45)
    p.seg("CW/data", "cw", 21.0, 21.2, CW, 0.5)
    p.seg("Phone", "ssb", 21.2, 21.45, USB, 2.7)
    p.mark("FT8", "digital", 21.074, USB, 3)
    p.mark("FT4", "digital", 21.14, USB, 3)
    p.mark("NCDXF beacons", "beacon", 21.15, CW, 0.5)
    p.mark("SSTV", "ssb", 21.34, USB, 2.7)
    p.band("12m", A, 24.89, 24.99)
    p.seg("CW/data", "cw", 24.89, 24.93, CW, 0.5)
    p.seg("Phone", "ssb", 24.93, 24.99, USB, 2.7)
    p.mark("FT8", "digital", 24.915, USB, 3)
    p.mark("NCDXF beacons", "beacon", 24.93, CW, 0.5)
    p.band("10m", A, 28.0, 29.7)
    p.seg("CW/data", "cw", 28.0, 28.2, CW, 0.5)
    p.seg("Beacons", "beacon", 28.2, 28.3, CW, 0.5)
    p.seg("Phone", "ssb", 28.3, 29.0, USB, 2.7)
    p.seg("AM", "ssb", 29.0, 29.2, AM, 6)
    p.seg("Satellite", "satellite", 29.3, 29.51, USB, 2.7)
    p.seg("FM rpt in", "repeater", 29.52, 29.59, NFM, 10)
    p.seg("FM simplex", "fm", 29.59, 29.62, NFM, 10)
    p.seg("FM rpt out", "repeater", 29.62, 29.69, NFM, 10)
    p.mark("FT8", "digital", 28.074, USB, 3)
    p.mark("NCDXF beacons", "beacon", 28.2, CW, 0.5)
    p.mark("SSB calling", "calling", 28.4, USB, 2.7)
    p.mark("FM calling", "calling", 29.6, NFM, 10)
    p.band("6m", A, 50.0, 54.0)
    p.seg("CW/beacons", "cw", 50.0, 50.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 50.1, 50.3, USB, 2.7)
    p.seg("All modes", "all_modes", 50.3, 50.6, USB, 2.7, "Non-FM; digital weak signal")
    p.seg("Digital", "data", 50.6, 50.8, NFM, 12.5)
    p.seg("RC", "data", 50.8, 51.0, NFM, 12.5, "Radio control")
    p.seg("FM", "fm", 51.0, 52.0, NFM, 15, "Repeaters and simplex")
    p.seg("FM repeaters", "repeater", 52.0, 54.0, NFM, 15, "Repeaters (1 MHz shift) and simplex")
    p.mark("SSB calling", "calling", 50.125, USB, 2.7)
    p.mark("MSK144", "digital", 50.26, USB, 3)
    p.mark("FT8", "digital", 50.313, USB, 3)
    p.mark("FM calling", "calling", 52.525, NFM, 15, "National FM simplex")
    p.band("2m", A, 144.0, 148.0)
    p.seg("EME CW", "cw", 144.0, 144.05, CW, 0.5)
    p.seg("CW", "cw", 144.05, 144.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 144.1, 144.275, USB, 2.7)
    p.seg("Beacons", "beacon", 144.275, 144.3, CW, 0.5)
    p.seg("New modes/sat", "all_modes", 144.3, 144.5, USB, 2.7)
    p.seg("Translators in", "repeater", 144.5, 144.6, USB, 2.7)
    p.seg("FM rpt in", "repeater", 144.6, 144.9, NFM, 15)
    p.seg("Simplex/weak", "fm", 144.9, 145.1, NFM, 15, "Weak signal and FM simplex")
    p.seg("FM rpt out", "repeater", 145.1, 145.5, NFM, 15)
    p.seg("Misc", "all_modes", 145.5, 145.8, NFM, 15, "Miscellaneous and experimental")
    p.seg("Satellite", "satellite", 145.8, 146.0, NFM, 15)
    p.seg("FM rpt in", "repeater", 146.0, 146.4, NFM, 15)
    p.seg("FM simplex", "fm", 146.4, 146.6, NFM, 15)
    p.seg("FM rpt out", "repeater", 146.6, 147.4, NFM, 15)
    p.seg("FM simplex", "fm", 147.4, 147.6, NFM, 15)
    p.seg("FM rpt in", "repeater", 147.6, 148.0, NFM, 15)
    p.mark("FT8", "digital", 144.174, USB, 3)
    p.mark("SSB calling", "calling", 144.2, USB, 2.7)
    p.mark("APRS", "data", 144.39, NFM, 15, "North American APRS; APRS decoder")
    p.mark("ISS voice", "satellite", 145.8, NFM, 15)
    p.mark("APRS sat", "satellite", 145.825, NFM, 15)
    p.mark("FM calling", "calling", 146.52, NFM, 15, "National FM simplex calling")
    p.band("1.25m", A, 222.0, 225.0)
    p.seg("Weak signal", "ssb", 222.0, 222.15, USB, 2.7)
    p.seg("FM rpt in", "repeater", 222.15, 223.38, NFM, 15)
    p.seg("FM simplex", "fm", 223.4, 223.52, NFM, 15)
    p.seg("FM rpt out", "repeater", 223.85, 224.98, NFM, 15)
    p.mark("SSB calling", "calling", 222.1, USB, 2.7)
    p.mark("FM calling", "calling", 223.5, NFM, 15)
    p.band("70cm", A, 420.0, 450.0)
    p.seg("ATV/links", "atv", 420.0, 432.0, RAW, 0)
    p.seg("EME", "cw", 432.0, 432.07, CW, 0.5)
    p.seg("Weak signal", "ssb", 432.07, 433.0, USB, 2.7)
    p.seg("Aux/ATV", "atv", 433.0, 435.0, RAW, 0)
    p.seg("Satellite", "satellite", 435.0, 438.0, NFM, 15)
    p.seg("ATV/rpt", "atv", 438.0, 442.0, RAW, 0)
    p.seg("FM rpt out", "repeater", 442.0, 445.0, NFM, 15, "Repeaters (+5 MHz input)")
    p.seg("FM simplex", "fm", 445.0, 447.0, NFM, 15)
    p.seg("FM rpt out", "repeater", 447.0, 450.0, NFM, 15, "Repeaters (-5 MHz input)")
    p.mark("SSB calling", "calling", 432.1, USB, 2.7)
    p.mark("ISS FM", "satellite", 437.8, NFM, 15)
    p.mark("FM calling", "calling", 446.0, NFM, 15, "National FM simplex calling")
    p.band("33cm", A, 902.0, 928.0, notes="Shared with ISM")
    p.mark("SSB calling", "calling", 903.1, USB, 2.7)
    p.mark("FM calling", "calling", 927.5, NFM, 15)
    p.band("23cm", A, 1240.0, 1300.0)
    p.seg("SSB/CW", "ssb", 1296.0, 1296.2, USB, 2.7)
    p.mark("FM calling", "calling", 1294.5, NFM, 15)
    p.mark("SSB calling", "calling", 1296.1, USB, 2.7)
    p.band("13cm", A, 2300.0, 2450.0)


def services_r2(p):
    p.band("AM Broadcast", "broadcast", 0.53, 1.7, AM, 10)
    p.band("TV VHF low", "broadcast", 54.0, 88.0, RAW, 0, "ATSC TV channels 2-6")
    p.band("FM Broadcast", "broadcast", 88.0, 108.0, WFM, 200, "FM radio (HD Radio sidebands on many)")
    p.band("Land mobile VHF", "land_mobile", 150.8, 162.0, NFM, 12.5, "Public safety, business, MURS (P25, DMR, NXDN, analogue)")
    for f in [151.82, 151.88, 151.94, 154.57, 154.6]:
        p.mark("MURS", "land_mobile", f, NFM, 11.25, "Multi-Use Radio Service (licence free)")
    p.band("NOAA Weather", "weather", 162.4, 162.55, NFM, 12.5, "NOAA Weather Radio (SAME alerts)")
    for i, f in enumerate([162.55, 162.4, 162.475, 162.425, 162.45, 162.5, 162.525]):
        p.mark("WX%d" % (i + 1), "weather", f, NFM, 12.5, "NOAA Weather Radio channel")
    p.band("TV VHF high", "broadcast", 174.0, 216.0, RAW, 0, "ATSC TV channels 7-13")
    p.band("Land mobile UHF", "land_mobile", 450.0, 470.0, NFM, 12.5, "Business, public safety")
    p.band("FRS/GMRS", "land_mobile", 462.55, 467.725, NFM, 12.5, "Family Radio / General Mobile Radio Service")
    for i in range(7):
        p.mark("FRS %d" % (i + 1), "land_mobile", 462.5625 + 0.025 * i, NFM, 12.5)
        p.mark("FRS %d" % (i + 8), "land_mobile", 467.5625 + 0.025 * i, NFM, 12.5)
    for i in range(8):
        p.mark("GMRS %d" % (i + 15), "land_mobile", 462.55 + 0.025 * i, NFM, 20)
    p.band("TV UHF", "broadcast", 470.0, 608.0, RAW, 0, "ATSC TV channels 14-36 (6 MHz each)")
    p.band("700 MHz PS", "land_mobile", 769.0, 775.0, RAW, 12.5, "Public safety narrowband (P25)")
    p.band("800 MHz trunking", "land_mobile", 851.0, 869.0, NFM, 12.5, "Trunked public safety and business")
    p.band("Cellular 850", "cellular", 869.0, 894.0)
    p.band("ISM 902", "ism", 902.0, 928.0, RAW, 125, "LoRa US915, meters, Z-Wave 908.42")
    for f in [903.9, 904.1, 904.3, 904.5]:
        p.mark("LoRaWAN US915", "ism", f, RAW, 125, "Utility Decoder: LoRa 125 kHz")
    p.mark("Meshtastic US", "ism", 906.875, RAW, 250, "Meshtastic US LongFast default slot; Utility Decoder: LoRa 250 kHz")
    p.mark("Z-Wave US", "ism", 908.42, RAW, 200)
    p.mark("UAT", "aviation", 978.0, RAW, 1000, "US Universal Access Transceiver (ADS-B on 978 MHz)")
    p.mark("WWVB", "time", 0.06, USB, 0.5, "US time signal (Fort Collins)")
    p.mark("ACARS US 3", "aviation", 129.125, AM, 8.33)
    p.mark("ACARS US 2", "aviation", 130.025, AM, 8.33)
    p.mark("Marine 22A", "marine", 157.1, NFM, 16, "US Coast Guard liaison")
    p.mark("433.92", "ism", 433.92, RAW, 200, "Sensors and remotes (inside 70cm)")


def region2():
    p = Plan()
    common(p, 2)
    ham_r2(p)
    services_r2(p)
    return p


# ---------------------------------------------------------------------------------------------------------------
# IARU Region 3 (Asia-Pacific)
# ---------------------------------------------------------------------------------------------------------------
def ham_r3(p):
    A = "amateur"
    ham_hf_r1(p)   # HF sub-bands are close to Region 1's; band edges differ
    p.clear(1.8, 2.0)
    p.band("160m", A, 1.8, 2.0)
    p.seg("CW", "cw", 1.8, 1.83, CW, 0.5)
    p.seg("CW/digital", "digital", 1.83, 1.84, USB, 3)
    p.seg("All modes", "ssb", 1.84, 2.0, LSB, 2.7)
    p.mark("FT8", "digital", 1.908, USB, 3, "FT8 in Region 3 (1840 used where allowed)")
    p.clear(3.5, 3.8)
    p.band("80m", A, 3.5, 3.9)
    p.seg("CW", "cw", 3.5, 3.535, CW, 0.5)
    p.seg("Digi", "digital", 3.535, 3.6, USB, 3)
    p.seg("All modes", "ssb", 3.6, 3.9, LSB, 2.7)
    p.mark("FT8", "digital", 3.573, USB, 3)
    p.mark("Emergency", "emergency", 3.6, LSB, 2.7)
    p.clear(7.0, 7.2)
    p.band("40m", A, 7.0, 7.3)
    p.seg("CW", "cw", 7.0, 7.025, CW, 0.5)
    p.seg("Digi", "digital", 7.025, 7.04, USB, 3)
    p.seg("All modes", "ssb", 7.04, 7.3, LSB, 2.7)
    p.mark("WSPR", "digital", 7.0386, USB, 0.2)
    p.mark("FT4", "digital", 7.0475, USB, 3)
    p.mark("FT8", "digital", 7.074, USB, 3)
    p.mark("Emergency", "emergency", 7.11, LSB, 2.7)
    p.band("6m", A, 50.0, 54.0)
    p.seg("CW", "cw", 50.0, 50.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 50.1, 50.3, USB, 2.7)
    p.seg("Digital", "digital", 50.3, 50.5, USB, 3)
    p.seg("All modes", "all_modes", 50.5, 54.0, NFM, 15)
    p.mark("SSB calling", "calling", 50.11, USB, 2.7)
    p.mark("FT8", "digital", 50.313, USB, 3)
    p.band("2m", A, 144.0, 148.0)
    p.seg("CW/EME", "cw", 144.0, 144.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 144.1, 144.4, USB, 2.7)
    p.seg("Beacons", "beacon", 144.4, 144.5, CW, 0.5)
    p.seg("All modes", "all_modes", 144.5, 145.0, NFM, 12.5)
    p.seg("FM", "fm", 145.0, 145.8, NFM, 12.5, "Repeaters and simplex (national plans vary)")
    p.seg("Satellite", "satellite", 145.8, 146.0, NFM, 12.5)
    p.seg("FM", "fm", 146.0, 148.0, NFM, 12.5, "Repeaters and simplex (where allocated)")
    p.mark("FT8", "digital", 144.174, USB, 3)
    p.mark("SSB calling", "calling", 144.2, USB, 2.7)
    p.mark("ISS voice", "satellite", 145.8, NFM, 12.5)
    p.mark("APRS sat", "satellite", 145.825, NFM, 12.5)
    p.band("70cm", A, 430.0, 440.0)
    p.seg("FM/digital", "fm", 430.0, 432.0, NFM, 12.5)
    p.seg("Weak signal", "ssb", 432.0, 432.5, USB, 2.7)
    p.seg("All modes", "all_modes", 432.5, 435.0, NFM, 12.5)
    p.seg("Satellite", "satellite", 435.0, 438.0, NFM, 12.5)
    p.seg("FM/ATV", "fm", 438.0, 440.0, NFM, 12.5)
    p.mark("SSB calling", "calling", 432.1, USB, 2.7)
    p.mark("ISS FM", "satellite", 437.8, NFM, 12.5)
    p.band("23cm", A, 1240.0, 1300.0)
    p.mark("SSB calling", "calling", 1296.1, USB, 2.7)


def services_r3(p):
    p.band("Long Wave", "broadcast", 0.1485, 0.2835, AM, 9, "Little used in Region 3")
    p.band("Medium Wave", "broadcast", 0.5265, 1.6065, AM, 9)
    p.band("FM Broadcast", "broadcast", 87.5, 108.0, WFM, 200)
    p.band("ISM 433", "ism", 433.05, 434.79, RAW, 200)
    p.mark("433.92", "ism", 433.92, RAW, 200)
    p.band("ISM 915-928", "ism", 915.0, 928.0, RAW, 125, "LoRa AS923/AU915 (varies by country)")
    p.mark("LoRa AS923", "ism", 923.2, RAW, 125, "Utility Decoder: LoRa 125 kHz")


def region3():
    p = Plan()
    common(p, 3)
    ham_r3(p)
    services_r3(p)
    return p


# ---------------------------------------------------------------------------------------------------------------
# Countries
# ---------------------------------------------------------------------------------------------------------------
def uk():
    p = region1()
    A = "amateur"
    p.mark("BBC Radio 4 LW", "broadcast", 0.198, AM, 9, "Droitwich (shipping forecast)")
    for f in [2.6185, 4.61, 8.04, 11.0865]:
        p.mark("Northwood fax", "weather", f, USB, 2.7, "Royal Navy weather fax (Northwood); dial 1.9 kHz below")
    for f in [3.855, 7.88, 13.8825]:
        p.mark("DWD fax", "weather", f, USB, 2.7, "German weather fax (Pinneberg), widely received in the UK")
    p.clear(5.25, 5.41)
    p.band("60m (UK)", A, 5.2585, 5.4065, USB, 2.7, "UK 60m: eleven segments, Full licence only")
    for a, b in [(5.2585, 5.264), (5.276, 5.284), (5.2885, 5.292), (5.298, 5.307), (5.313, 5.323), (5.333, 5.338),
                 (5.354, 5.358), (5.362, 5.3745), (5.378, 5.382), (5.395, 5.4015), (5.4035, 5.4065)]:
        p.seg("60m", "ssb", a, b, USB, 2.7, "UK 60m segment")
    p.mark("WSPR", "digital", 5.2872, USB, 0.2)
    p.mark("FT8", "digital", 5.357, USB, 3)
    p.band("4m", A, 70.0, 70.5)
    p.seg("Beacons", "beacon", 70.0, 70.09, CW, 0.5)
    p.seg("CW/SSB/MGM", "ssb", 70.1, 70.25, USB, 2.7)
    p.seg("All modes", "all_modes", 70.25, 70.294, AM, 6)
    p.seg("FM", "fm", 70.294, 70.5, NFM, 12.5, "FM simplex and digital")
    p.mark("FT8", "digital", 70.154, USB, 3)
    p.mark("SSB calling", "calling", 70.2, USB, 2.7)
    p.mark("AM/FM calling", "calling", 70.26, AM, 6)
    p.mark("APRS", "data", 70.4375, NFM, 12.5, "4m packet/APRS")
    p.mark("FM calling", "calling", 70.45, NFM, 12.5)
    p.mark("RTTY/FSK", "digital", 144.6, USB, 2.7)
    p.mark("DV simplex", "digital", 144.6125, NFM, 12.5, "Digital voice simplex")
    p.mark("DV calling", "digital", 438.6125, NFM, 12.5, "Digital voice calling")
    p.band("CB 27/81 (UK FM)", "land_mobile", 27.60125, 27.99125, NFM, 10, "UK FM CB, 40 channels, 10 kHz steps")
    for n, f, what in [(9, 27.68125, "Emergency"), (14, 27.73125, "Calling"), (19, 27.78125, "Road / calling")]:
        p.mark("UK CB %d" % n, "emergency" if n == 9 else "land_mobile", f, NFM, 10, what)
    p.band("Paging", "land_mobile", 153.0, 153.5, NFM, 12.5, "POCSAG/FLEX pagers; POCSAG and FLEX decoders (no message contents shown)")
    p.mark("Ch 0 Coastguard", "marine", 156.0, NFM, 16, "HM Coastguard / lifeboats working channel")
    p.mark("Ch 67 Small craft", "marine", 156.375, NFM, 16, "UK small craft safety (Coastguard)")
    p.mark("Ch M2", "marine", 161.425, NFM, 16, "UK marinas")
    p.mark("Ch M", "marine", 157.85, NFM, 16, "UK marinas and yacht clubs (37A)")
    p.clear(380.0, 400.0)
    p.band("Airwave TETRA", "land_mobile", 380.0, 400.0, RAW, 25, "Emergency services (encrypted): cell info only")
    p.mark("Scottish Volmet", "aviation", 125.725, AM, 8.33)
    p.mark("London Volmet S", "aviation", 128.6, AM, 8.33, "London VOLMET (south)")
    p.mark("London Volmet", "aviation", 135.375, AM, 8.33, "London VOLMET (main)")
    p.mark("Sound Digital", "broadcast", 216.928, RAW, 1536, "Block 11A")
    p.mark("Digital One", "broadcast", 222.064, RAW, 1536, "Block 11D")
    p.mark("BBC National DAB", "broadcast", 225.648, RAW, 1536, "Block 12B; Utility Decoder: DAB lists the stations")
    p.band("PMSE ch 38", "land_mobile", 606.0, 614.0, RAW, 200, "Radio microphones (shared PMSE channel 38)")
    return p


def ireland():
    p = region1()
    A = "amateur"
    p.mark("RTE Radio 1 LW", "broadcast", 0.252, AM, 9, "Clarkstown (limited hours)")
    p.band("4m", A, 69.9, 70.5)
    p.seg("Beacons/CW", "beacon", 69.9, 70.1, CW, 0.5)
    p.seg("CW/SSB", "ssb", 70.1, 70.25, USB, 2.7)
    p.seg("All modes/FM", "fm", 70.25, 70.5, NFM, 12.5)
    p.mark("FT8", "digital", 70.154, USB, 3)
    p.mark("SSB calling", "calling", 70.2, USB, 2.7)
    p.mark("FM calling", "calling", 70.45, NFM, 12.5)
    p.mark("Shannon Volmet", "aviation", 127.0, AM, 8.33)
    p.mark("Ch 0 Coast Guard", "marine", 156.0, NFM, 16)
    return p


def germany():
    p = region1()
    for f in [3.855, 7.88, 13.8825]:
        p.mark("DWD fax", "weather", f, USB, 2.7, "Deutscher Wetterdienst weather fax (Pinneberg)")
    for f in [4.583, 7.646, 10.1005, 11.039, 14.4675]:
        p.mark("DWD RTTY", "weather", f, USB, 2.7, "DWD weather RTTY (50 Bd)")
    p.band("CB (DE, 80 ch)", "land_mobile", 26.565, 26.955, NFM, 10, "German CB channels 41-80")
    p.band("BOS 4m (legacy)", "land_mobile", 84.0, 87.5, NFM, 20, "Former analogue emergency services 4m band")
    p.band("Freenet", "land_mobile", 149.025, 149.1125, NFM, 12.5, "Licence-free 2m radios (6 channels)")
    for i, f in enumerate([149.025, 149.0375, 149.05, 149.0875, 149.1, 149.1125]):
        p.mark("Freenet %d" % (i + 1), "land_mobile", f, NFM, 12.5)
    p.mark("Langen Volmet", "aviation", 127.6, AM, 8.33)
    p.mark("e*Message", "land_mobile", 465.97, NFM, 12.5, "Paging (POCSAG)")
    p.mark("e*Message", "land_mobile", 466.075, NFM, 12.5, "Paging (POCSAG)")
    return p


def france():
    p = region1()
    p.mark("TDF 162 kHz", "time", 0.162, AM, 9, "Allouis time code (phase-modulated carrier)")
    p.mark("Paris Volmet", "aviation", 126.0, AM, 8.33)
    p.clear(380.0, 400.0)
    p.band("INPT", "land_mobile", 380.0, 400.0, RAW, 12.5, "Police/fire digital radio (TETRAPOL, encrypted)")
    return p


def usa():
    p = region2()
    for f in [4.2355, 6.3405, 8.502, 12.75]:
        p.mark("NMF Boston fax", "weather", f, USB, 2.7, "US Coast Guard weather fax (dial 1.9 kHz below)")
    for f in [4.346, 8.682, 12.786, 17.151, 22.527]:
        p.mark("NMC Pt Reyes fax", "weather", f, USB, 2.7, "US Coast Guard weather fax (dial 1.9 kHz below)")
    return p


def canada():
    p = region2()
    p.clear(462.0, 468.0)
    p.band("FRS/GMRS", "land_mobile", 462.55, 467.725, NFM, 12.5, "Licence-free FRS/GMRS (2 W)")
    for i in range(7):
        p.mark("FRS %d" % (i + 1), "land_mobile", 462.5625 + 0.025 * i, NFM, 12.5)
        p.mark("FRS %d" % (i + 8), "land_mobile", 467.5625 + 0.025 * i, NFM, 12.5)
    p.mark("Gander Volmet", "aviation", 135.425, AM, 8.33)
    return p


def australia():
    p = region3()
    A = "amateur"
    p.clear(3.5, 3.9)
    p.band("80m", A, 3.5, 3.8)
    p.seg("CW", "cw", 3.5, 3.535, CW, 0.5)
    p.seg("Digi", "digital", 3.535, 3.7, USB, 3)
    p.seg("Phone", "ssb", 3.7, 3.8, LSB, 2.7, "Also 3776-3800 DX window")
    p.mark("FT8", "digital", 3.573, USB, 3)
    p.clear(144.0, 148.0)
    p.band("2m", A, 144.0, 148.0)
    p.seg("CW/EME", "cw", 144.0, 144.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 144.1, 144.4, USB, 2.7)
    p.seg("Beacons", "beacon", 144.4, 144.6, CW, 0.5)
    p.seg("FM simplex", "fm", 144.6, 145.0, NFM, 12.5)
    p.seg("FM simplex/data", "fm", 145.0, 145.8, NFM, 12.5)
    p.seg("Satellite", "satellite", 145.8, 146.0, NFM, 12.5)
    p.seg("FM rpt in", "repeater", 146.0, 146.6, NFM, 12.5, "-600 kHz")
    p.seg("FM rpt out", "repeater", 146.6, 148.0, NFM, 12.5)
    p.mark("SSB calling", "calling", 144.1, USB, 2.7)
    p.mark("FT8", "digital", 144.174, USB, 3)
    p.mark("APRS", "data", 145.175, NFM, 12.5, "Australian APRS; APRS decoder")
    p.mark("ISS voice", "satellite", 145.8, NFM, 12.5)
    p.mark("FM calling", "calling", 146.5, NFM, 12.5)
    p.clear(420.0, 450.0)
    p.band("70cm", A, 420.0, 450.0)
    p.seg("ATV/links", "atv", 420.0, 430.0, RAW, 0)
    p.seg("FM rpt in", "repeater", 430.0, 432.0, NFM, 12.5)
    p.seg("Weak signal", "ssb", 432.0, 432.6, USB, 2.7)
    p.seg("FM/digital", "fm", 432.6, 435.0, NFM, 12.5)
    p.seg("Satellite", "satellite", 435.0, 438.0, NFM, 12.5)
    p.seg("FM rpt out", "repeater", 438.0, 440.0, NFM, 12.5)
    p.seg("ATV", "atv", 440.0, 450.0, RAW, 0)
    p.mark("SSB calling", "calling", 432.1, USB, 2.7)
    p.mark("ISS FM", "satellite", 437.8, NFM, 12.5)
    p.mark("FM calling", "calling", 439.0, NFM, 12.5)
    p.mark("433.92", "ism", 433.92, RAW, 200)
    p.band("UHF CB", "land_mobile", 476.4125, 477.4125, NFM, 12.5, "80 channels, 12.5 kHz (repeater outputs 1-8/41-48, inputs 31-38/71-78)")
    p.mark("UHF CB 5", "emergency", 476.525, NFM, 12.5, "Emergency")
    p.mark("UHF CB 18", "land_mobile", 476.85, NFM, 12.5, "Caravanning / campers")
    p.mark("UHF CB 40", "land_mobile", 476.9, NFM, 12.5, "Highway / road channel")
    p.mark("UHF CB 35", "emergency", 477.275, NFM, 12.5, "Emergency (repeater input of ch 5)")
    p.band("DAB+ (AU)", "broadcast", 202.0, 207.2, RAW, 1536, "Blocks 9A-9C; Utility Decoder: DAB")
    for n, f in [("9A", 202.928), ("9B", 204.64), ("9C", 206.352)]:
        p.mark("DAB " + n, "broadcast", f, RAW, 1536)
    p.mark("Meshtastic ANZ", "ism", 919.875, RAW, 250, "Meshtastic ANZ LongFast (typical slot)")
    p.mark("VMC fax", "weather", 7.535, USB, 2.7, "Bureau of Meteorology weather fax (Charleville)")
    return p


def japan():
    p = region3()
    A = "amateur"
    p.clear(87.5, 108.0)
    p.band("FM Broadcast (JP)", "broadcast", 76.0, 95.0, WFM, 200, "Japanese FM band (90-95 MHz: AM-station FM relays)")
    p.mark("JJY 40", "time", 0.04, USB, 0.5, "Japanese time signal (Ohtakadoya-yama)")
    p.mark("JJY 60", "time", 0.06, USB, 0.5, "Japanese time signal (Hagane-yama)")
    p.clear(144.0, 148.0)
    p.band("2m", A, 144.0, 146.0)
    p.seg("CW/EME", "cw", 144.0, 144.1, CW, 0.5)
    p.seg("SSB/CW", "ssb", 144.1, 144.5, USB, 2.7)
    p.seg("Digital", "data", 144.5, 144.6, NFM, 12.5)
    p.seg("All modes", "all_modes", 144.6, 145.0, NFM, 12.5)
    p.seg("FM", "fm", 145.0, 145.65, NFM, 12.5)
    p.seg("Narrow digital", "data", 145.65, 145.8, NFM, 12.5)
    p.seg("Satellite", "satellite", 145.8, 146.0, NFM, 12.5)
    p.mark("SSB calling", "calling", 144.2, USB, 2.7)
    p.mark("APRS", "data", 144.64, NFM, 12.5, "Japanese APRS; APRS decoder")
    p.mark("FM calling", "calling", 145.0, NFM, 12.5)
    p.mark("ISS voice", "satellite", 145.8, NFM, 12.5)
    p.clear(430.0, 440.0)
    p.band("70cm", A, 430.0, 440.0)
    p.seg("FM/repeaters", "repeater", 430.0, 431.0, NFM, 12.5)
    p.seg("FM", "fm", 431.0, 432.0, NFM, 12.5)
    p.seg("Weak signal", "ssb", 432.0, 432.5, USB, 2.7)
    p.seg("FM", "fm", 432.5, 435.0, NFM, 12.5)
    p.seg("Satellite", "satellite", 435.0, 438.0, NFM, 12.5)
    p.seg("FM/repeaters", "repeater", 438.0, 440.0, NFM, 12.5, "Repeater outputs (-5 MHz input)")
    p.mark("SSB calling", "calling", 432.1, USB, 2.7)
    p.mark("FM calling", "calling", 433.0, NFM, 12.5)
    p.mark("433.92", "ism", 433.92, RAW, 200)
    p.band("Digital simplex 351", "land_mobile", 351.2, 351.38125, RAW, 6.25, "Digital simplex radio (registration only)")
    p.band("ISM 920 (JP)", "ism", 920.6, 928.0, RAW, 125, "LoRa AS923 Japan")
    return p


def main():
    plans = [
        ("iaru-region-1.json", "IARU Region 1", "Europe, Africa, Middle East", "R1", "IARU Region 1", region1()),
        ("iaru-region-2.json", "IARU Region 2", "The Americas", "R2", "IARU Region 2", region2()),
        ("iaru-region-3.json", "IARU Region 3", "Asia-Pacific", "R3", "IARU Region 3", region3()),
        ("united-kingdom.json", "UK", "United Kingdom", "UK", "IARU Region 1", uk()),
        ("ireland.json", "Ireland", "Ireland", "IE", "IARU Region 1", ireland()),
        ("germany.json", "Germany", "Germany", "DE", "IARU Region 1", germany()),
        ("france.json", "France", "France", "FR", "IARU Region 1", france()),
        ("usa.json", "USA", "United States", "US", "IARU Region 2", usa()),
        ("canada.json", "Canada", "Canada", "CA", "IARU Region 2", canada()),
        ("australia.json", "Australia", "Australia", "AU", "IARU Region 3", australia()),
        ("japan.json", "Japan", "Japan", "JP", "IARU Region 3", japan()),
    ]
    written = set()
    for fname, name, country, code, region, p in plans:
        nb, nm = p.write(fname, name, country, code, region)
        written.add(fname)
        print("%-22s %4d bands/segments %4d markers" % (fname, nb, nm))
    # Older single-layer plans: give them a region so the settings can filter them
    regions = {"AT": 1, "BE": 1, "FR": 1, "DE": 1, "IE": 1, "IT": 1, "NL": 1, "RU": 1, "SK": 1, "TR": 1, "UK": 1,
               "BR": 2, "CA": 2, "US": 2, "AU": 3, "CN": 3, "ID": 3, "KR": 3, "JP": 3}
    for f in sorted(os.listdir(OUT)):
        if not f.endswith(".json") or f in written:
            continue
        path = os.path.join(OUT, f)
        with open(path, encoding="utf-8") as fh:
            d = json.load(fh)
        r = regions.get(d.get("country_code", ""), 0)
        want = "IARU Region %d" % r if r else "Worldwide"
        if "region" not in d:
            # Insert one line after "country_code", so the rest of the file stays as its author wrote it
            with open(path, encoding="utf-8", newline="") as fh:
                text = fh.read()
            i = text.index('"country_code"')
            eol = text.index("\n", i)
            indent = text[text.rindex("\n", 0, i) + 1:i]
            text = text[:eol + 1] + '%s"region": "%s",%s' % (indent, want, "\r\n" if text[eol - 1] == "\r" else "\n") + text[eol + 1:]
            with open(path, "w", encoding="utf-8", newline="") as fh:
                fh.write(text)
            print("%-22s region set to %s" % (f, want))


if __name__ == "__main__":
    main()
