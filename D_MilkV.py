#!/usr/bin/env python3
"""
Tiangong Space Station Tracker for MilkV
=========================================
- Uses Skyfield to propagate Tiangong (NORAD 48274) and compute its ground track.
- Renders the orbit on a world map using Pygame (framebuffer-friendly).
- Joystick (RC PWM on GPIO 17/27) pans the map.
- Buttons give creative control:
    B (GPIO19)  : Reset view
    A (GPIO26)  : Toggle Ground-track / Sky-view mode
    Up (GPIO0)  : Zoom in
    Down (GPIO6) : Zoom out
    Left (GPIO5) : Scrub time backward (past track)
    Right (GPIO13): Scrub time forward (future track)

Run:  python3 tiangong_tracker.py
"""

import os
import sys
import math
import time
import threading
from datetime import timedelta

# ---------------------------------------------------------------------------
# Framebuffer display setup (must happen BEFORE importing pygame)
# ---------------------------------------------------------------------------
os.environ.setdefault("SDL_VIDEODRIVER", "fbcon")
os.environ.setdefault("SDL_FBDEV", "/dev/fb0")
os.environ.setdefault("SDL_NOMOUSE", "1")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame
import RPi.GPIO as GPIO
from gpiozero import Button
from skyfield.api import load, wgs84, EarthSatellite

# ===========================================================================
#  CONFIG
# ===========================================================================
NORAD_ID          = 48274            # Tiangong / CSS
TLE_URL           = "https://celestrak.org/NORAD/elements/stations.txt"

PAN_STEP          = 1.2              # deg per joystick tick
ZOOM_MIN          = 0.5
ZOOM_MAX          = 6.0
ZOOM_STEP         = 1.08

TRACK_SPAN_MIN    = 90               # minutes of future track to show
TRACK_STEP_MIN    = 2                # sampling interval of track
TRACK_REFRESH_SEC = 30               # recompute track periodically
SKY_PATH_REFRESH  = 2.0              # seconds between sky-path recomputes

TIME_OFFSET_STEP  = 15               # minutes per Left/Right press
TIME_OFFSET_MIN   = -180
TIME_OFFSET_MAX   = 360

FPS               = 20
FONT_SIZE         = 18

# ===========================================================================
#  GPIO – JOYSTICK (from test_joystick_step2.py)
# ===========================================================================
GPIO.setmode(GPIO.BCM)
PIN_X = 17
PIN_Y = 27
LOW_THRESHOLD  = 30
HIGH_THRESHOLD = 200


def read_rc(pin):
    """Measure the RC-time of a PWM signal on `pin`."""
    count = 0
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)
    time.sleep(0.02)
    GPIO.setup(pin, GPIO.IN)
    while GPIO.input(pin) == GPIO.LOW:
        count += 1
        if count > 8000:
            break
    return count


def joystick_dir():
    """Return (dx, dy) in {-1,0,+1}. +x pans east, +y pans north."""
    vx = read_rc(PIN_X)
    vy = read_rc(PIN_Y)
    dx = 1 if vx < LOW_THRESHOLD else (-1 if vx > HIGH_THRESHOLD else 0)
    dy = 1 if vy < LOW_THRESHOLD else (-1 if vy > HIGH_THRESHOLD else 0)
    return dx, dy


# ===========================================================================
#  GPIO – BUTTONS (from test_keyboard.py)
# ===========================================================================
key_b     = Button(19, pull_up=True, bounce_time=0.05)   # B
key_a     = Button(26, pull_up=True, bounce_time=0.05)   # A
key_up    = Button(0,  pull_up=True, bounce_time=0.05)   # Up arrow
key_left  = Button(5,  pull_up=True, bounce_time=0.05)   # Left arrow
key_down  = Button(6,  pull_up=True, bounce_time=0.05)   # Down arrow
key_right = Button(13, pull_up=True, bounce_time=0.05)   # Right arrow
ALL_BUTTONS = [key_b, key_a, key_up, key_down, key_left, key_right]

# ===========================================================================
#  SKYFIELD – load TLE
# ===========================================================================
ts = load.timescale()

def load_tiangong():
    """Load the latest TLE for Tiangong; fall back to a cached TLE on failure."""
    try:
        stations = load.tle_file(TLE_URL, reload=False)
        # Prefer lookup by NORAD ID
        for s in stations:
            if getattr(s.model, "satnum", None) == NORAD_ID:
                print(f"[TLE] Loaded {s.name} (NORAD {NORAD_ID})")
                return s
        # Fallback: match by name
        for s in stations:
            name = s.name.upper()
            if "TIANGONG" in name or "CSS" in name or "TIANHE" in name:
                print(f"[TLE] Loaded {s.name} (name match)")
                return s
        raise RuntimeError("Tiangong not found in TLE list")
    except Exception as exc:
        print(f"[TLE] Could not fetch TLE ({exc}). Using fallback (may be stale).")
        l1 = "1 48274U 21035A   24270.52182524  .00025381  00000-0  29876-3 0  9994"
        l2 = "2 48274  41.4702 131.3957 0005324  93.4582 266.7159 15.60048123192295"
        return EarthSatellite(l1, l2, "TIANGONG", ts)


tiangong = load_tiangong()

# Pre-build a Topos object for the observer; we rebuild it when the user pans.
def make_observer(lat_deg, lon_deg):
    return wgs84.latlon(lat_deg, lon_deg)

# ===========================================================================
#  ORBIT COMPUTATION
# ===========================================================================

def compute_ground_track(sat, ts_scale, offset_min=0, span_min=TRACK_SPAN_MIN,
                         step_min=TRACK_STEP_MIN):
    """Return (lats, lons, alts) sampled over [now+offset, now+offset+span]."""
    now = ts_scale.now()
    t0 = now + timedelta(minutes=offset_min)
    lats, lons, alts = [], [], []
    m = 0
    while m <= span_min:
        t = t0 + timedelta(minutes=m)
        sub = wgs84.subpoint(sat.at(t))
        lats.append(sub.latitude.degrees)
        lons.append(sub.longitude.degrees)
        alts.append(sub.elevation.km)
        m += step_min
    return lats, lons, alts


def compute_sky_path(sat, ts_scale, obs_lat, obs_lon, span_min=TRACK_SPAN_MIN,
                     step_min=2):
    """Return list of (az_deg, el_deg) visible path points in the next span."""
    obs = make_observer(obs_lat, obs_lon)
    diff = sat - obs
    now = ts_scale.now()
    path = []
    m = 0
    while m <= span_min:
        t = now + timedelta(minutes=m)
        alt, az, _ = diff.at(t).altaz()
        if alt.degrees >= 0:
            path.append((az.degrees, alt.degrees))
        m += step_min
    return path


def station_now(sat, ts_scale):
    """Return (lat, lon, alt_km) for the current instant."""
    sub = wgs84.subpoint(sat.at(ts_scale.now()))
    return sub.latitude.degrees, sub.longitude.degrees, sub.elevation.km

# ===========================================================================
#  JOYSTICK WORKER THREAD  (keeps main loop non-blocking)
# ===========================================================================
_joy = {"dx": 0, "dy": 0}
_joy_lock = threading.Lock()
_joy_running = True


def joystick_worker():
    while _joy_running:
        try:
            dx, dy = joystick_dir()
        except Exception as e:
            print(f"[JOY] {e}")
            dx, dy = 0, 0
        with _joy_lock:
            _joy["dx"], _joy["dy"] = dx, dy
        time.sleep(0.05)


joy_thread = threading.Thread(target=joystick_worker, daemon=True)
joy_thread.start()

# ===========================================================================
#  SIMPLIFIED CONTINENT OUTLINES  (lat, lon) pairs
# ===========================================================================
CONTINENTS = [
    # North America
    [(-168,65),(-166,68),(-160,71),(-148,70),(-130,70),(-115,69),(-95,70),
     (-80,73),(-70,68),(-60,58),(-55,50),(-65,45),(-70,42),(-75,35),(-80,26),
     (-82,25),(-90,29),(-97,26),(-105,22),(-112,29),(-118,33),(-124,40),
     (-125,48),(-130,55),(-140,60),(-150,59),(-160,55),(-165,60),(-168,65)],
    # South America
    [(-80,10),(-75,12),(-60,12),(-50,0),(-35,-6),(-35,-22),(-48,-25),
     (-58,-35),(-65,-45),(-70,-55),(-75,-52),(-72,-40),(-70,-20),(-80,-5),
     (-80,10)],
    # Africa
    [(-17,15),(-10,28),(0,35),(10,37),(25,32),(35,30),(43,12),(51,11),
     (42,-2),(40,-15),(35,-25),(25,-34),(18,-34),(12,-18),(9,-1),(5,5),
     (-10,5),(-17,15)],
    # Eurasia
    [(-10,36),(0,44),(5,50),(15,55),(25,60),(30,70),(50,70),(80,72),
     (100,76),(120,73),(140,72),(160,70),(170,68),(179,65),(179,55),
     (160,55),(140,45),(130,35),(122,32),(120,25),(110,20),(100,10),
     (100,5),(95,5),(90,22),(80,8),(72,20),(65,25),(60,25),(50,30),
     (45,40),(35,42),(30,40),(28,36),(20,40),(15,38),(10,44),(0,44),
     (-10,36)],
    # Australia
    [(114,-22),(114,-35),(130,-32),(140,-38),(150,-37),(153,-28),
     (145,-15),(135,-15),(130,-12),(125,-14),(114,-22)],
    # Greenland (rough)
    [(-45,60),(-20,70),(-20,82),(-45,83),(-60,78),(-55,68),(-45,60)],
]

# ===========================================================================
#  PYGAME / DRAWING HELPERS
# ===========================================================================
pygame.init()
pygame.font.init()

try:
    screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
except pygame.error as e:
    print(f"[PYGAME] Display init failed: {e}")
    sys.exit(1)

W, H = screen.get_size()
clock = pygame.time.Clock()
font       = pygame.font.Font(None, FONT_SIZE)
font_small = pygame.font.Font(None, max(12, FONT_SIZE - 4))
font_big   = pygame.font.Font(None, FONT_SIZE + 6)

print(f"[DISPLAY] {W} x {H}")

# Colors
C_SPACE       = (5, 5, 15)
C_GRID        = (30, 40, 55)
C_EQUATOR    = (40, 60, 90)
C_LAND        = (25, 70, 45)
C_LAND_EDGE   = (50, 120, 80)
C_TRACK       = (255, 200, 60)
C_STATION     = (255, 80, 80)
C_STATION_OUT = (255, 255, 255)
C_HUD         = (200, 220, 255)
C_HUD_DIM     = (130, 150, 180)
C_SKY_RING    = (40, 55, 75)
C_SKY_PATH    = (80, 120, 200)
C_WARN        = (255, 160, 60)


def project(lat, lon, center_lat, center_lon, zoom):
    """Map (lat, lon) -> screen pixel, centred on (center_lat, center_lon)."""
    dlon = ((lon - center_lon + 180.0) % 360.0) - 180.0
    x = W / 2.0 + dlon * (W / 360.0) * zoom
    y = H / 2.0 - (lat - center_lat) * (H / 180.0) * zoom
    return x, y


def draw_geo_line(surface, color, p1, p2, center_lat, center_lon, zoom, width=1):
    """Draw a segment (lat,lon)->(lat,lon), correctly handling the dateline wrap."""
    x1, y1 = project(p1[0], p1[1], center_lat, center_lon, zoom)
    x2, y2 = project(p2[0], p2[1], center_lat, center_lon, zoom)
    map_w = W * zoom
    if abs(x2 - x1) > map_w / 2.0:
        if x2 > x1:
            x2 -= map_w
        else:
            x2 += map_w
    # Draw at original, left-wrapped, and right-wrapped positions
    for k in (-1, 0, 1):
        off = k * map_w
        sx1, sx2 = x1 + off, x2 + off
        if max(sx1, sx2) < 0 or min(sx1, sx2) > W:
            continue
        pygame.draw.line(surface, color, (sx1, y1), (sx2, y2), width)


def draw_polygon(surface, points, center_lat, center_lon, zoom,
                 fill_color=None, edge_color=None, edge_width=1):
    """Draw a closed (lat,lon) polygon."""
    if len(points) < 2:
        return
    # Fill: project each point, but only if the polygon doesn't wrap too badly.
    if fill_color is not None:
        pts = [project(lat, lon, center_lat, center_lon, zoom) for lat, lon in points]
        # Only fill if no huge jumps (avoid polygons crossing the dateline)
        ok = True
        for i in range(len(pts) - 1):
            if abs(pts[i + 1][0] - pts[i][0]) > W / 2:
                ok = False
                break
        if ok and abs(pts[0][0] - pts[-1][0]) < W / 2:
            try:
                pygame.draw.polygon(surface, fill_color, pts)
            except Exception:
                pass
    if edge_color is not None:
        for i in range(len(points) - 1):
            draw_geo_line(surface, edge_color, points[i], points[i + 1],
                          center_lat, center_lon, zoom, edge_width)
        draw_geo_line(surface, edge_color, points[-1], points[0],
                      center_lat, center_lon, zoom, edge_width)


def draw_world_map(surface, center_lat, center_lon, zoom):
    # Graticule
    for lon in range(-180, 180, 30):
        x, _ = project(0, lon, center_lat, center_lon, zoom)
        if -50 < x < W + 50:
            pygame.draw.line(surface, C_GRID, (x, 0), (x, H), 1)
    for lat in range(-60, 90, 30):
        _, y = project(lat, 0, center_lat, center_lon, zoom)
        if -50 < y < H + 50:
            pygame.draw.line(surface, C_GRID, (0, y), (W, y), 1)
    # Equator
    _, y_eq = project(0, 0, center_lat, center_lon, zoom)
    if -50 < y_eq < H + 50:
        pygame.draw.line(surface, C_EQUATOR, (0, y_eq), (W, y_eq), 1)
    # Continents
    for poly in CONTINENTS:
        draw_polygon(surface, poly, center_lat, center_lon, zoom,
                     fill_color=C_LAND, edge_color=C_LAND_EDGE, edge_width=1)


def draw_ground_track(surface, lats, lons, center_lat, center_lon, zoom):
    for i in range(len(lats) - 1):
        draw_geo_line(surface, C_TRACK,
                      (lats[i], lons[i]),
                      (lats[i + 1], lons[i + 1]),
                      center_lat, center_lon, zoom, width=2)
    # Mark sampled points
    if zoom > 1.5:
        for lat, lon in zip(lats, lons):
            x, y = project(lat, lon, center_lat, center_lon, zoom)
            if 0 <= x < W and 0 <= y < H:
                pygame.draw.circle(surface, C_TRACK, (int(x), int(y)), 2)


def draw_station(surface, lat, lon, center_lat, center_lon, zoom):
    x, y = project(lat, lon, center_lat, center_lon, zoom)
    if -20 < x < W + 20 and -20 < y < H + 20:
        pygame.draw.circle(surface, C_STATION, (int(x), int(y)), 8)
        pygame.draw.circle(surface, C_STATION_OUT, (int(x), int(y)), 8, 2)
        pygame.draw.circle(surface, C_STATION, (int(x), int(y)), 3)


def draw_sky_view(surface, sky_path, obs_lat, obs_lon):
    """Draw a top-down sky dome (zenith at centre, horizon at edge)."""
    cx, cy = W // 2, H // 2
    radius = min(W, H) // 2 - 60

    # Rings
    for r_frac in (1.0, 0.66, 0.33):
        r = int(radius * r_frac)
        pygame.draw.circle(surface, C_SKY_RING, (cx, cy), r, 1)
    # Cross
    pygame.draw.line(surface, C_SKY_RING, (cx - radius, cy), (cx + radius, cy), 1)
    pygame.draw.line(surface, C_SKY_RING, (cx, cy - radius), (cx, cy + radius), 1)

    # Cardinal labels
    for label, ang in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
        rad = math.radians(ang)
        lx = cx + int((radius + 22) * math.sin(rad))
        ly = cy - int((radius + 22) * math.cos(rad))
        t = font.render(label, True, (210, 210, 210))
        surface.blit(t, (lx - t.get_width() // 2, ly - t.get_height() // 2))

    # Zenith label
    t = font_small.render("Z", True, C_HUD_DIM)
    surface.blit(t, (cx + 4, cy + 4))

    # Future path dots
    for az_deg, el_deg in sky_path:
        r = (90.0 - el_deg) / 90.0 * radius
        rad = math.radians(az_deg)
        px = cx + r * math.sin(rad)
        py = cy - r * math.cos(rad)
        pygame.draw.circle(surface, C_SKY_PATH, (int(px), int(py)), 2)

    # Observer info
    t = font_small.render(
        f"Observer: {obs_lat:+.2f}°, {obs_lon:+.2f}°", True, C_HUD_DIM)
    surface.blit(t, (10, H - 24))
    return cx, cy, radius


def draw_hud(surface, lines, title=None):
    y = 8
    if title:
        t = font_big.render(title, True, C_HUD)
        surface.blit(t, (10, y))
        y += t.get_height() + 4
    for line in lines:
        t = font_small.render(line, True, C_HUD)
        surface.blit(t, (10, y))
        y += t.get_height() + 2


def draw_legend(surface):
    legend = [
        "A: mode   B: reset",
        "Up/Down: zoom",
        "Left/Right: time",
    ]
    y = H - 8 - len(legend) * (font_small.get_height() + 2)
    for line in legend:
        t = font_small.render(line, True, C_HUD_DIM)
        surface.blit(t, (W - t.get_width() - 10, y))
        y += t.get_height() + 2

# ===========================================================================
#  STATE
# ===========================================================================
center_lat   = 0.0
center_lon   = 0.0
zoom         = 1.0
mode         = "ground"      # "ground" | "sky"
time_offset  = 0             # minutes relative to "now"
track_dirty  = True

track_lats, track_lons, track_alts = [], [], []
last_track_time  = 0.0
sky_path         = []
last_sky_time    = 0.0

prev_a = prev_b = prev_left = prev_right = False


def reset_view():
    global center_lat, center_lon, zoom, time_offset, track_dirty
    center_lat, center_lon = 0.0, 0.0
    zoom = 1.0
    time_offset = 0
    track_dirty = True


def toggle_mode():
    global mode
    mode = "sky" if mode == "ground" else "ground"

# ===========================================================================
#  MAIN LOOP
# ===========================================================================
running = True
frame_count = 0

print("[RUN] Starting main loop. Ctrl+C to exit.")

try:
    while running:
        frame_count += 1
        now = time.time()

        # -------- Pygame events -------------------------------------------------
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE:
                running = False

        # -------- Buttons -------------------------------------------------------
        # Edge-detected actions
        a_now    = key_a.is_pressed
        b_now    = key_b.is_pressed
        left_now = key_left.is_pressed
        right_now = key_right.is_pressed

        if a_now and not prev_a:
            toggle_mode()
            if mode == "sky":
                last_sky_time = 0.0
        if b_now and not prev_b:
            reset_view()
        if left_now and not prev_left:
            time_offset = max(TIME_OFFSET_MIN, time_offset - TIME_OFFSET_STEP)
            track_dirty = True
        if right_now and not prev_right:
            time_offset = min(TIME_OFFSET_MAX, time_offset + TIME_OFFSET_STEP)
            track_dirty = True

        prev_a, prev_b, prev_left, prev_right = a_now, b_now, left_now, right_now

        # Continuous zoom
        if key_up.is_pressed:
            zoom = min(ZOOM_MAX, zoom * ZOOM_STEP)
        if key_down.is_pressed:
            zoom = max(ZOOM_MIN, zoom / ZOOM_STEP)

        # -------- Joystick pan -------------------------------------------------
        with _joy_lock:
            dx, dy = _joy["dx"], _joy["dy"]
        if dx or dy:
            center_lon += dx * PAN_STEP
            center_lat = max(-90.0, min(90.0, center_lat + dy * PAN_STEP))
            # keep center_lon in [-180, 180]
            if center_lon > 180:
                center_lon -= 360
            elif center_lon < -180:
                center_lon += 360

        # -------- Orbit data refresh -------------------------------------------
        if track_dirty or (now - last_track_time) > TRACK_REFRESH_SEC:
            try:
                track_lats, track_lons, track_alts = compute_ground_track(
                    tiangong, ts, offset_min=time_offset)
                last_track_time = now
                track_dirty = False
            except Exception as e:
                print(f"[TRACK] {e}")

        if mode == "sky" and (now - last_sky_time) > SKY_PATH_REFRESH:
            try:
                sky_path = compute_sky_path(tiangong, ts, center_lat, center_lon)
                last_sky_time = now
            except Exception as e:
                print(f"[SKY] {e}")

        # -------- Current station position -------------------------------------
        try:
            s_lat, s_lon, s_alt = station_now(tiangong, ts)
        except Exception:
            s_lat, s_lon, s_alt = 0.0, 0.0, 0.0

        # -------- Render -------------------------------------------------------
        screen.fill(C_SPACE)

        if mode == "ground":
            draw_world_map(screen, center_lat, center_lon, zoom)
            if track_lats:
                draw_ground_track(screen, track_lats, track_lons,
                                  center_lat, center_lon, zoom)
            draw_station(screen, s_lat, s_lon, center_lat, center_lon, zoom)

            off_txt = ("+%d min" % time_offset) if time_offset >= 0 else ("%d min" % time_offset)
            draw_hud(screen, [
                f"Lat {s_lat:+7.2f}°  Lon {s_lon:+8.2f}°",
                f"Alt {s_alt:7.1f} km",
                f"View {center_lat:+6.1f}°, {center_lon:+7.1f}°  Zoom x{zoom:.2f}",
                f"Track window: {off_txt}",
                f"UTC {ts.now().utc_strftime('%Y-%m-%d %H:%M:%S')}",
            ], title="TIANGONG — GROUND TRACK")
        else:
            cx, cy, radius = draw_sky_view(screen, sky_path, center_lat, center_lon)
            # Station on the sky dome
            try:
                obs = make_observer(center_lat, center_lon)
                diff = tiangong - obs
                alt, az, dist = diff.at(ts.now()).altaz()
                if alt.degrees >= 0:
                    r = (90.0 - alt.degrees) / 90.0 * radius
                    rad = math.radians(az.degrees)
                    px = cx + r * math.sin(rad)
                    py = cy - r * math.cos(rad)
                    pygame.draw.circle(screen, C_STATION, (int(px), int(py)), 9)
                    pygame.draw.circle(screen, C_STATION_OUT, (int(px), int(py)), 9, 2)
                    sky_info = (f"AZ {az.degrees:6.1f}°   EL {alt.degrees:5.1f}°   "
                                f"RANGE {dist.km:7.0f} km")
                else:
                    sky_info = f"Station below horizon (EL {alt.degrees:+.1f}°)"
            except Exception as e:
                sky_info = f"Computation error: {e}"

            draw_hud(screen, [
                sky_info,
                f"Observer lat {center_lat:+7.2f}°  lon {center_lon:+8.2f}°",
                f"UTC {ts.now().utc_strftime('%Y-%m-%d %H:%M:%S')}",
            ], title="TIANGONG — SKY VIEW")

        draw_legend(screen)
        pygame.display.flip()
        clock.tick(FPS)

except KeyboardInterrupt:
    print("\n[EXIT] Interrupted by user.")

finally:
    print("[CLEANUP] Shutting down…")
    _joy_running = False
    try:
        joy_thread.join(timeout=1.0)
    except Exception:
        pass
    for k in ALL_BUTTONS:
        try:
            k.close()
        except Exception:
            pass
    try:
        GPIO.cleanup()
    except Exception:
        pass
    pygame.quit()
    print("[CLEANUP] Done.")