#!/usr/bin/env python3
"""
generate_circular_nmea.py
==========================
Pre-generates a NMEA GGA file for circular drone/phone GPS demo.

WHY THIS APPROACH BEATS UDP:
  - No network dependency between TX and RX laptops at runtime
  - No UDP packet loss or timing races
  - Completely deterministic: what you generate is what gets transmitted
  - Works with usrpgps -g flag (built-in NMEA reader)
  - File can be generated on ANY machine and copied to TX laptop

USAGE:
  python3 generate_circular_nmea.py -lat 8.634023 -lon 77.032108 -r 500 -spd 5 -d 600

THEN RUN usrpgps:
  ./usrpgps -e brdc1570.txt -g circular_path.nmea -T now -G 89

PARAMETERS:
  -lat  Center latitude  (decimal degrees)
  -lon  Center longitude (decimal degrees)
  -r    Circle radius in meters        (default: 500)
  -spd  Angular speed in deg/sec       (default: 5   → 72s per loop)
  -alt  Spoofed altitude in meters     (default: 100)
  -d    Total duration in seconds      (default: 600  → 10 minutes)
  -hz   Update rate in Hz              (default: 10  — match usrpgps internal rate)
  -o    Output filename                (default: circular_path.nmea)
  --loops N   Stop after N loops (0 = fill duration)

PHONE DEMO TIPS:
  • Radius 500–1000m gives obvious movement on Google Maps
  • Speed 5–10 deg/sec = one loop every 36–72 seconds — clearly visible
  • Put phone in AIRPLANE MODE, then re-enable GPS only
  • Position antenna face-toward phone at 0.5–1.5m distance
  • Wait 30–60s for satellite lock, then watch it move in circles
  • If phone doesn't move after 2 minutes: move antenna closer, check gain (-G 89)
"""

import math
import argparse
import struct
import sys
import os
from datetime import datetime, timezone, timedelta

# ── WGS84 constants ──────────────────────────────────────────────────────────
EARTH_RADIUS_M = 6378137.0   # WGS84 semi-major axis
DEG_TO_RAD     = math.pi / 180.0
RAD_TO_DEG     = 180.0 / math.pi

def meters_to_lat_deg(meters):
    """Convert north/south offset in meters to degrees of latitude."""
    return (meters / EARTH_RADIUS_M) * RAD_TO_DEG

def meters_to_lon_deg(meters, ref_lat_deg):
    """Convert east/west offset in meters to degrees of longitude at a given latitude."""
    lat_rad = ref_lat_deg * DEG_TO_RAD
    return (meters / (EARTH_RADIUS_M * math.cos(lat_rad))) * RAD_TO_DEG


# ── NMEA helpers ─────────────────────────────────────────────────────────────

def nmea_checksum(sentence):
    """Compute XOR checksum for NMEA sentence (between $ and *)."""
    csum = 0
    for ch in sentence:
        csum ^= ord(ch)
    return f"{csum:02X}"


def decimal_to_nmea_lat(lat_deg):
    """Convert decimal latitude to NMEA DDDMM.MMMMM format + hemisphere."""
    hemi = 'N' if lat_deg >= 0 else 'S'
    lat_deg = abs(lat_deg)
    deg = int(lat_deg)
    minutes = (lat_deg - deg) * 60.0
    return f"{deg:02d}{minutes:08.5f}", hemi


def decimal_to_nmea_lon(lon_deg):
    """Convert decimal longitude to NMEA DDDMM.MMMMM format + hemisphere."""
    hemi = 'E' if lon_deg >= 0 else 'W'
    lon_deg = abs(lon_deg)
    deg = int(lon_deg)
    minutes = (lon_deg - deg) * 60.0
    return f"{deg:03d}{minutes:08.5f}", hemi


def make_gga(lat_deg, lon_deg, alt_m, time_utc):
    """
    Build a $GPGGA NMEA sentence.
    gpssim's readNmeaGGA parses:
      $GPGGA,hhmmss.ss,DDMM.MMMMM,N,DDDMM.MMMMM,E,1,08,1.0,ALT,M,GEOID,M,,*XX
    """
    hhmm = time_utc.strftime("%H%M%S.00")

    lat_str, lat_hemi = decimal_to_nmea_lat(lat_deg)
    lon_str, lon_hemi = decimal_to_nmea_lon(lon_deg)

    # Altitude above MSL = alt_m, Geoid separation = 0 (usrpgps adds them)
    # gpssim reads: llh[2] = alt_msl + geoid_sep, so set geoid=0
    body = (
        f"GPGGA,{hhmm},"
        f"{lat_str},{lat_hemi},"
        f"{lon_str},{lon_hemi},"
        f"1,08,1.0,"
        f"{alt_m:.1f},M,"
        f"0.0,M,,"
    )
    checksum = nmea_checksum(body)
    return f"${body}*{checksum}\n"


# ── Motion generator ─────────────────────────────────────────────────────────

def generate_circular_nmea(
    center_lat, center_lon, alt_m,
    radius_m, ang_speed_dps, duration_sec,
    update_hz, output_file, loops=0
):
    """
    Generate a NMEA GGA file for circular GPS motion.

    Each line is one GGA sentence; usrpgps reads one per 0.1s (10 Hz internal).
    If update_hz < 10, the same position is repeated to fill the 10 Hz slots.
    """
    dt           = 1.0 / update_hz          # seconds per position step
    deg_per_step = ang_speed_dps * dt       # degrees of arc per step
    period_sec   = 360.0 / ang_speed_dps   # seconds for one full loop
    linear_speed = radius_m * (ang_speed_dps * DEG_TO_RAD)  # m/s

    lat_scale = meters_to_lat_deg(radius_m)
    lon_scale = meters_to_lon_deg(radius_m, center_lat)

    total_steps = int(duration_sec * update_hz)
    if loops > 0:
        max_steps = int(loops * (360.0 / ang_speed_dps) * update_hz)
        total_steps = min(total_steps, max_steps)

    # Lines per NMEA step (to keep the file at 10 Hz for usrpgps)
    repeat = max(1, round(10 / update_hz))

    # Start UTC time (arbitrary — gpssim ignores it but parser needs it)
    t0 = datetime(2025, 6, 6, 0, 0, 0, tzinfo=timezone.utc)

    print()
    print("=" * 65)
    print("  CIRCULAR NMEA GENERATOR — PARAMETERS")
    print("=" * 65)
    print(f"  Center    : {center_lat:.6f}°, {center_lon:.6f}°, {alt_m:.1f} m")
    print(f"  Radius    : {radius_m:.0f} m")
    print(f"  Speed     : {ang_speed_dps:.1f} °/s  →  {linear_speed:.1f} m/s  →  {period_sec:.0f} s/loop")
    print(f"  Duration  : {duration_sec:.0f} s  =  {duration_sec/60:.1f} min  =  {duration_sec/period_sec:.1f} loops")
    print(f"  Steps     : {total_steps} (at {update_hz} Hz)")
    print(f"  Output    : {output_file}")
    print("=" * 65)

    angle_deg  = 0.0
    loop_count = 0
    line_count = 0
    t_current  = t0

    with open(output_file, 'w') as f:
        # ── Phase 1: Hold center for 5 seconds (init / warm-up) ──────────────
        print("\n  Writing 5-second INIT hold at center position...")
        init_steps = 5 * update_hz
        for _ in range(init_steps):
            for _ in range(repeat):
                f.write(make_gga(center_lat, center_lon, alt_m, t_current))
                line_count += 1
                t_current += timedelta(seconds=1.0 / 10)  # always advance at 10 Hz

        # ── Phase 2: Circular motion ──────────────────────────────────────────
        print(f"  Writing {total_steps} circular motion steps...")
        for step in range(total_steps):
            angle_rad = angle_deg * DEG_TO_RAD
            spoof_lat = center_lat + lat_scale * math.sin(angle_rad)
            spoof_lon = center_lon + lon_scale * math.cos(angle_rad)

            for _ in range(repeat):
                f.write(make_gga(spoof_lat, spoof_lon, alt_m, t_current))
                line_count += 1
                t_current += timedelta(seconds=1.0 / 10)

            angle_deg += deg_per_step
            if angle_deg >= 360.0:
                angle_deg -= 360.0
                loop_count += 1
                pct = 100 * step / total_steps
                print(f"    Loop {loop_count} complete  ({pct:.0f}% done, {line_count} lines written)")

            if step % (update_hz * 30) == 0 and step > 0:
                elapsed_sim = step / update_hz
                sys.stdout.write(f"\r    {elapsed_sim:.0f}s / {duration_sec:.0f}s  ({100*step/total_steps:.0f}%)  "
                                 f"loops={loop_count}  lines={line_count}    ")
                sys.stdout.flush()

        # ── Phase 3: Return to center and hold 5 seconds ──────────────────────
        print(f"\n  Writing 5-second FINAL hold at center position...")
        for _ in range(5 * update_hz):
            for _ in range(repeat):
                f.write(make_gga(center_lat, center_lon, alt_m, t_current))
                line_count += 1
                t_current += timedelta(seconds=1.0 / 10)

    file_size_kb = os.path.getsize(output_file) / 1024
    print(f"\n  ✓ Done! {line_count} GGA lines  ({file_size_kb:.0f} KB)  →  {output_file}")
    print()
    print("  NEXT STEPS:")
    print(f"  1. Copy {output_file} to TX laptop (or it's already there)")
    print(f"  2. Run: ./usrpgps -e brdc1570.txt -g {output_file} -T now -d {int(duration_sec+30)} -G 89")
    print(f"  3. Phone: Airplane mode ON → GPS only ON → open Google Maps or GPSTest")
    print(f"  4. Hold log-periodic antenna face-toward phone at 0.5–1.5m")
    print(f"  5. Wait ~30-60s for satellite lock, then watch it trace a {radius_m:.0f}m circle")
    print()
    return line_count, loop_count


# ── Argument parser ───────────────────────────────────────────────────────────

def parse_args():
    p = argparse.ArgumentParser(
        description="Pre-generate a NMEA GGA file for circular GPS spoofing demo",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
EXAMPLES:
  # 500m circle, 5 deg/sec (72s/loop), 10 minutes total
  python3 generate_circular_nmea.py -lat 8.634023 -lon 77.032108 -r 500 -spd 5 -d 600

  # 1km circle, 10 deg/sec (36s/loop), 5 minutes, 1km altitude (drone sim)
  python3 generate_circular_nmea.py -lat 8.634023 -lon 77.032108 -r 1000 -spd 10 -alt 200 -d 300

  # Exactly 5 loops, no time limit
  python3 generate_circular_nmea.py -lat 8.634023 -lon 77.032108 -r 500 -spd 5 --loops 5

THEN RUN usrpgps:
  ./usrpgps -e brdc1570.txt -g circular_path.nmea -T now -G 89

NOTE: The -T now flag is critical — it aligns GPS time with current UTC.
      Without it, satellites won't be visible and no signal will be generated.
"""
    )
    p.add_argument("-lat",  type=float, required=True,   help="Center latitude  (decimal degrees)")
    p.add_argument("-lon",  type=float, required=True,   help="Center longitude (decimal degrees)")
    p.add_argument("-r",    type=float, default=500.0,   help="Circle radius in meters (default: 500)")
    p.add_argument("-spd",  type=float, default=5.0,     help="Angular speed deg/sec (default: 5 = 72s/loop)")
    p.add_argument("-alt",  type=float, default=100.0,   help="Spoofed altitude in meters (default: 100)")
    p.add_argument("-d",    type=float, default=600.0,   help="Total duration in seconds (default: 600)")
    p.add_argument("-hz",   type=int,   default=10,      help="Update rate Hz (default: 10, max: 10)")
    p.add_argument("-o",    type=str,   default="circular_path.nmea", help="Output filename")
    p.add_argument("--loops", type=int, default=0,       help="Stop after N loops (0 = use -d duration)")
    return p.parse_args()


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    args = parse_args()

    if args.hz > 10:
        print("WARNING: usrpgps runs at 10 Hz internally. Setting -hz to 10.")
        args.hz = 10
    if args.hz < 1:
        args.hz = 1

    if args.r < 50:
        print(f"WARNING: Radius {args.r}m is very small — movement will be hard to see on a phone map.")
        print(f"         Recommended: 300m minimum, 500–1000m for obvious demo.")

    if args.spd > 30:
        print(f"WARNING: {args.spd} deg/s is very fast — GPS receivers may struggle to track sudden jumps.")
        print(f"         Recommended: 5–15 deg/s for stable lock.")

    generate_circular_nmea(
        center_lat   = args.lat,
        center_lon   = args.lon,
        alt_m        = args.alt,
        radius_m     = args.r,
        ang_speed_dps= args.spd,
        duration_sec = args.d,
        update_hz    = args.hz,
        output_file  = args.o,
        loops        = args.loops,
    )


if __name__ == "__main__":
    main()
