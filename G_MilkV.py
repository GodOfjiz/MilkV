#!/usr/bin/env python3
"""
Tiangong Space Station (NORAD 48274) Live Orbital Tracker
Hardware: Milk-V / Raspberry Pi OS + Attached Display + GPIO Buttons + RC Joystick
"""

import math
import os
import threading
import time
from datetime import datetime, timedelta, timezone

import numpy as np
import pygame
import RPi.GPIO as GPIO
from astropy import units as u
from astropy.coordinates import Angle
from gpiozero import Button
from skyfield.api import EarthSatellite, Loader, wgs84

# ============================================================================
# 1. CONFIGURATION & TLE DATA (NORAD 48274 - CSS / TIANHE)
# ============================================================================
DATA_DIR = os.path.expanduser("~/tiangong_tracker/skyfield_data")
os.makedirs(DATA_DIR, exist_ok=True)
load = Loader(DATA_DIR)

CELESTRAK_URL = "https://celestrak.org/NORAD/elements/gp.php?CATNR=48274&FORMAT=tle"
TLE_FILENAME = "tiangong_48274.tle"

# Fallback TLE in case the board is offline
FALLBACK_TLE = (
    "CSS (TIANHE)",
    "1 48274U 21035A   26340.13684289  .00021095  00000-0  25603-3 0  9998",
    "2 48274  41.4712 356.9967 0008098   4.9165 355.1752 15.60065721320029",
)

# Default Observer: Hong Kong (adjustable in real-time with Joystick)
DEFAULT_LAT = 22.3193
DEFAULT_LON = 114.1694

# Simplified continent polygons (lon, lat) for fast offline map rendering
CONTINENTS = [
    # North America
    [(-168, 65), (-140, 70), (-95, 70), (-60, 52), (-75, 35), (-82, 25),
     (-97, 26), (-105, 20), (-84, 10), (-78, 9), (-92, 15), (-110, 24),
     (-124, 40), (-135, 58), (-168, 65)],
    # South America
    [(-78, 9), (-62, 11), (-50, 1), (-35, -6), (-40, -22), (-54, -34),
     (-68, -54), (-74, -46), (-71, -18), (-81, -5), (-78, 9)],
    # Europe
    [(-9, 37), (-9, 43), (-2, 43), (2, 51), (8, 54), (5, 61), (20, 70),
     (40, 68), (60, 68), (55, 50), (40, 45), (28, 41), (18, 40), (12, 44),
     (4, 43), (-5, 36), (-9, 37)],
    # Africa
    [(-17, 15), (-6, 36), (11, 37), (32, 31), (43, 12), (51, 12), (40, -10),
     (35, -25), (20, -35), (14, -22), (12, -6), (9, 4), (-8, 5), (-17, 15)],
    # Asia
    [(28, 41), (40, 45), (55, 50), (60, 68), (105, 75), (170, 66), (160, 55),
     (140, 52), (130, 42), (122, 38), (121, 30), (114, 22), (108, 16),
     (103, 1), (98, 16), (88, 22), (80, 8), (72, 20), (62, 25), (50, 29),
     (35, 31), (28, 41)],
    # Australia
    [(114, -22), (130, -12), (142, -11), (153, -28), (148, -38), (136, -35),
     (115, -34), (114, -22)],
]


# ============================================================================
# 2. HARDWARE INPUT HANDLER (test_keyboard.py + test_joystick_step2.py)
# ============================================================================
class HardwareInput:
    def __init__(self, callbacks):
        self.callbacks = callbacks
        self.running = True

        # --- Buttons from test_keyboard.py (gpiozero) ---
        self.btn_b = Button(19, pull_up=True, bounce_time=0.05)      # Button B
        self.btn_a = Button(26, pull_up=True, bounce_time=0.05)      # Button A
        self.btn_up = Button(0, pull_up=True, bounce_time=0.05)      # Up arrow
        self.btn_left = Button(5, pull_up=True, bounce_time=0.05)    # Left arrow
        self.btn_down = Button(6, pull_up=True, bounce_time=0.05)    # Down arrow
        self.btn_right = Button(13, pull_up=True, bounce_time=0.05)  # Right arrow

        self.btn_a.when_pressed = lambda: callbacks["on_a"]()
        self.btn_b.when_pressed = lambda: callbacks["on_b"]()
        self.btn_up.when_pressed = lambda: callbacks["on_up"]()
        self.btn_down.when_pressed = lambda: callbacks["on_down"]()
        self.btn_left.when_pressed = lambda: callbacks["on_left"]()
        self.btn_right.when_pressed = lambda: callbacks["on_right"]()

        # --- RC Joystick from test_joystick_step2.py (RPi.GPIO) ---
        GPIO.setmode(GPIO.BCM)
        self.PIN_X = 17
        self.PIN_Y = 27
        self.joy_dx = 0
        self.joy_dy = 0

        # Auto-calibrate resting center (don't touch joystick for ~0.3s on boot)
        self.center_x, self.center_y = self._calibrate_center()
        print(f"Joystick calibrated: center_x={self.center_x}, center_y={self.center_y}")

        self.joy_thread = threading.Thread(target=self._joystick_loop, daemon=True)
        self.joy_thread.start()

    def _read_rc(self, pin):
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

    def _calibrate_center(self, samples=8):
        xs = sorted(self._read_rc(self.PIN_X) for _ in range(samples))
        ys = sorted(self._read_rc(self.PIN_Y) for _ in range(samples))
        return xs[samples // 2], ys[samples // 2]

    def _axis_dir(self, val, center):
        # Ignore axis if pin appears floating/disconnected (timed out at 8000)
        if center >= 7500 or val >= 7500:
            return 0
        deadzone = max(20, int(center * 0.35))
        if val < center - deadzone:
            return 1
        if val > center + deadzone:
            return -1
        return 0

    def _joystick_loop(self):
        while self.running:
            try:
                val_x = self._read_rc(self.PIN_X)
                val_y = self._read_rc(self.PIN_Y)
                self.joy_dx = self._axis_dir(val_x, self.center_x)
                self.joy_dy = self._axis_dir(val_y, self.center_y)
            except Exception:
                self.joy_dx = 0
                self.joy_dy = 0
            time.sleep(0.06)

    def cleanup(self):
        self.running = False
        time.sleep(0.1)
        GPIO.cleanup()


# ============================================================================
# 3. ORBITAL ENGINE (SKYFIELD + ASTROPY)
# ============================================================================
class TiangongEngine:
    def __init__(self):
        self.ts = load.timescale()
        self.sat = None
        self.tle_source = "Fallback"
        self.load_tle(force_download=False)

    def load_tle(self, force_download=False):
        tle_path = os.path.join(DATA_DIR, TLE_FILENAME)
        if force_download and os.path.exists(tle_path):
            os.remove(tle_path)

        try:
            if not os.path.exists(tle_path) or (
                time.time() - os.path.getmtime(tle_path) > 86400
            ):
                load.download(CELESTRAK_URL, filename=TLE_FILENAME)

            with open(tle_path, "r", encoding="utf-8") as f:
                lines = [ln.strip() for ln in f if ln.strip()]

            if len(lines) >= 3:
                self.sat = EarthSatellite(lines[1], lines[2], lines[0], self.ts)
                self.tle_source = "CelesTrak Live"
                return
        except Exception:
            pass

        self.sat = EarthSatellite(
            FALLBACK_TLE[1], FALLBACK_TLE[2], FALLBACK_TLE[0], self.ts
        )
        self.tle_source = "Offline Fallback"

    def get_state(self, dt_utc, obs_lat, obs_lon):
        t = self.ts.from_datetime(dt_utc)
        geocentric = self.sat.at(t)
        subpoint = wgs84.subpoint_of(geocentric)

        lat = subpoint.latitude.degrees
        lon = subpoint.longitude.degrees
        alt_km = (subpoint.elevation.km * u.km).to(u.km).value
        vel_kms = (np.linalg.norm(geocentric.velocity.km_per_s) * (u.km / u.s)).value

        observer = wgs84.latlon(obs_lat, obs_lon)
        difference = self.sat - observer
        topocentric = difference.at(t)
        alt, az, distance = topocentric.altaz()

        lat_str = Angle(lat * u.deg).to_string(unit=u.deg, precision=2)
        lon_str = Angle(lon * u.deg).to_string(unit=u.deg, precision=2)

        return {
            "lat": lat,
            "lon": lon,
            "lat_str": lat_str,
            "lon_str": lon_str,
            "alt_km": alt_km,
            "vel_kms": vel_kms,
            "obs_el": alt.degrees,
            "obs_az": az.degrees,
            "obs_dist_km": distance.km,
        }

    def get_ground_track(self, dt_utc, minutes_back=46, minutes_ahead=92, step_sec=60):
        offsets = np.arange(-minutes_back * 60, minutes_ahead * 60 + 1, step_sec)
        times = self.ts.from_datetimes(
            [dt_utc + timedelta(seconds=int(s)) for s in offsets]
        )
        geocentric = self.sat.at(times)
        lat, lon = wgs84.latlon_of(geocentric)
        return list(zip(lat.degrees, lon.degrees))

    def get_upcoming_passes(self, dt_utc, obs_lat, obs_lon, hours=48):
        observer = wgs84.latlon(obs_lat, obs_lon)
        t0 = self.ts.from_datetime(dt_utc)
        t1 = self.ts.from_datetime(dt_utc + timedelta(hours=hours))
        times, events = self.sat.find_events(observer, t0, t1, altitude_degrees=10.0)

        passes = []
        current = {}
        for ti, event in zip(times, events):
            if event == 0:
                current = {"rise": ti.utc_datetime()}
            elif event == 1 and "rise" in current:
                alt, az, _ = (self.sat - observer).at(ti).altaz()
                current["max_el"] = alt.degrees
                current["max_time"] = ti.utc_datetime()
            elif event == 2 and "rise" in current:
                current["set"] = ti.utc_datetime()
                passes.append(current)
                current = {}
        return passes[:5]


# ============================================================================
# 4. PYGAME VISUALIZER & INTERACTION LOOP
# ============================================================================
class TiangongApp:
    def __init__(self):
        pygame.init()
        info = pygame.display.Info()
        self.width = min(info.current_w, 1280)
        self.height = min(info.current_h, 720)
        self.screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("Tiangong (CSS) Orbital Tracker")

        self.font_lg = pygame.font.SysFont("dejavusansmono", 24, bold=True)
        self.font_md = pygame.font.SysFont("dejavusansmono", 17)
        self.font_sm = pygame.font.SysFont("dejavusansmono", 13)

        self.engine = TiangongEngine()
        self.mode = 0  # 0: World Map, 1: Sky Radar, 2: Telemetry & Passes
        self.time_offset_min = 0
        self.zoom_level = 1  # 1x, 2x, 4x
        self.obs_lat = DEFAULT_LAT
        self.obs_lon = DEFAULT_LON
        self.min_el_ring = 10
        self.pass_scroll = 0
        self.last_pass_calc = 0
        self.cached_passes = []

        self.hw = HardwareInput({
            "on_a": self.on_button_a,
            "on_b": self.on_button_b,
            "on_up": self.on_up,
            "on_down": self.on_down,
            "on_left": self.on_left,
            "on_right": self.on_right,
        })

    # --- Button Callbacks ---
    def on_button_a(self):
        self.mode = (self.mode + 1) % 3

    def on_button_b(self):
        if self.mode == 2:
            threading.Thread(
                target=self.engine.load_tle, args=(True,), daemon=True
            ).start()
        else:
            self.time_offset_min = 0
            self.obs_lat = DEFAULT_LAT
            self.obs_lon = DEFAULT_LON
            self.zoom_level = 1

    def on_up(self):
        if self.mode == 0:
            self.zoom_level = min(4, self.zoom_level * 2)
        elif self.mode == 1:
            self.min_el_ring = min(60, self.min_el_ring + 10)
        elif self.mode == 2:
            self.pass_scroll = max(0, self.pass_scroll - 1)

    def on_down(self):
        if self.mode == 0:
            self.zoom_level = max(1, self.zoom_level // 2)
        elif self.mode == 1:
            self.min_el_ring = max(0, self.min_el_ring - 10)
        elif self.mode == 2:
            self.pass_scroll = min(3, self.pass_scroll + 1)

    def on_left(self):
        self.time_offset_min -= 10

    def on_right(self):
        self.time_offset_min += 10

    # --- Coordinate Helpers ---
    def latlon_to_xy(self, lat, lon, map_rect, center_lat=0.0, center_lon=0.0, wrap=True):
        span_lon = 360.0 / self.zoom_level
        span_lat = 180.0 / self.zoom_level
        if wrap:
            dlon = ((lon - center_lon + 180.0) % 360.0) - 180.0
        else:
            dlon = lon - center_lon
        x = map_rect.x + ((dlon + span_lon / 2.0) / span_lon) * map_rect.w
        y = map_rect.y + ((span_lat / 2.0 - (lat - center_lat)) / span_lat) * map_rect.h
        return int(x), int(y)

    # --- Rendering Modes ---
    def draw_world_map(self, state, track, map_rect):
        center_lat = 0.0 if self.zoom_level == 1 else self.obs_lat
        center_lon = 0.0 if self.zoom_level == 1 else self.obs_lon

        if self.zoom_level > 1:
            half_lat = 90.0 / self.zoom_level
            center_lat = max(-90.0 + half_lat, min(90.0 - half_lat, center_lat))

        pygame.draw.rect(self.screen, (10, 18, 32), map_rect)
        self.screen.set_clip(map_rect)

        # Lat/Lon Grid
        for glon in range(-180, 181, 30):
            x, _ = self.latlon_to_xy(0, glon, map_rect, center_lat, center_lon)
            if map_rect.left <= x <= map_rect.right:
                pygame.draw.line(self.screen, (22, 36, 58), (x, map_rect.top), (x, map_rect.bottom))
        for glat in range(-60, 61, 30):
            _, y = self.latlon_to_xy(glat, 0, map_rect, center_lat, center_lon)
            if map_rect.top <= y <= map_rect.bottom:
                pygame.draw.line(self.screen, (22, 36, 58), (map_rect.left, y), (map_rect.right, y))

        # Continents (shift whole polygon by -360, 0, or +360 to prevent wrapping tears)
        for poly in CONTINENTS:
            avg_lon = sum(lon for lon, _ in poly) / len(poly)
            shift = 0.0
            if avg_lon - center_lon > 180.0:
                shift = -360.0
            elif avg_lon - center_lon < -180.0:
                shift = 360.0

            pts = [
                self.latlon_to_xy(lat, lon + shift, map_rect, center_lat, center_lon, wrap=False)
                for lon, lat in poly
            ]
            pygame.draw.polygon(self.screen, (28, 52, 48), pts)
            pygame.draw.lines(self.screen, (60, 115, 95), True, pts, 1)

        # Ground Track (split at antimeridian wrap)
        prev_pt = None
        prev_lon = None
        for idx, (tlat, tlon) in enumerate(track):
            pt = self.latlon_to_xy(tlat, tlon, map_rect, center_lat, center_lon)
            if (
                prev_pt is not None
                and abs(tlon - prev_lon) < 180
                and abs(pt[0] - prev_pt[0]) < map_rect.w * 0.5
            ):
                color = (90, 160, 255) if idx < len(track) // 3 else (255, 195, 70)
                pygame.draw.line(self.screen, color, prev_pt, pt, 2)
            prev_pt = pt
            prev_lon = tlon

        # Observer Crosshair (Joystick controlled)
        ox, oy = self.latlon_to_xy(self.obs_lat, self.obs_lon, map_rect, center_lat, center_lon)
        pygame.draw.circle(self.screen, (80, 240, 150), (ox, oy), 6, 2)
        pygame.draw.line(self.screen, (80, 240, 150), (ox - 10, oy), (ox + 10, oy), 1)
        pygame.draw.line(self.screen, (80, 240, 150), (ox, oy - 10), (ox, oy + 10), 1)

        # Tiangong Position + Visibility Footprint
        sx, sy = self.latlon_to_xy(state["lat"], state["lon"], map_rect, center_lat, center_lon)
        footprint_r = int(28 * self.zoom_level)
        pygame.draw.circle(self.screen, (255, 90, 90), (sx, sy), footprint_r, 1)
        pygame.draw.circle(self.screen, (255, 70, 70), (sx, sy), 7)
        lbl = self.font_sm.render("TIANGONG (CSS)", True, (255, 220, 220))
        self.screen.blit(lbl, (sx + 10, sy - 8))

        self.screen.set_clip(None)
        pygame.draw.rect(self.screen, (40, 70, 110), map_rect, 2)

    def draw_sky_radar(self, state, map_rect):
        cx, cy = map_rect.centerx, map_rect.centery
        radius = min(map_rect.w, map_rect.h) // 2 - 30

        for el in (0, 30, 60):
            r = int(radius * (90 - el) / 90)
            pygame.draw.circle(self.screen, (40, 80, 110), (cx, cy), r, 1)
        r_min = int(radius * (90 - self.min_el_ring) / 90)
        pygame.draw.circle(self.screen, (80, 200, 120), (cx, cy), r_min, 1)

        pygame.draw.line(self.screen, (40, 80, 110), (cx - radius, cy), (cx + radius, cy), 1)
        pygame.draw.line(self.screen, (40, 80, 110), (cx, cy - radius), (cx, cy + radius), 1)
        for label, pos in [("N", (cx - 5, cy - radius - 20)), ("S", (cx - 5, cy + radius + 5)),
                           ("E", (cx + radius + 8, cy - 8)), ("W", (cx - radius - 20, cy - 8))]:
            self.screen.blit(self.font_md.render(label, True, (160, 200, 230)), pos)

        el = state["obs_el"]
        az_rad = math.radians(state["obs_az"])
        if el >= 0:
            r_sat = radius * (90.0 - el) / 90.0
            sx = int(cx + r_sat * math.sin(az_rad))
            sy = int(cy - r_sat * math.cos(az_rad))
            pygame.draw.circle(self.screen, (255, 80, 80), (sx, sy), 9)
            status = f"VISIBLE IN SKY: El {el:.1f}° | Az {state['obs_az']:.1f}°"
            col = (100, 255, 140)
        else:
            sx = int(cx + radius * math.sin(az_rad))
            sy = int(cy - radius * math.cos(az_rad))
            pygame.draw.circle(self.screen, (255, 160, 60), (sx, sy), 6, 2)
            status = f"BELOW HORIZON: El {el:.1f}° | Az {state['obs_az']:.1f}°"
            col = (255, 180, 90)

        self.screen.blit(self.font_md.render(status, True, col), (map_rect.x + 20, map_rect.y + 15))
        self.screen.blit(
            self.font_sm.render(f"Min El Ring (Up/Down): {self.min_el_ring}°", True, (140, 220, 170)),
            (map_rect.x + 20, map_rect.y + 40),
        )

    def draw_telemetry(self, state, dt_utc, map_rect):
        pygame.draw.rect(self.screen, (14, 22, 36), map_rect)
        pygame.draw.rect(self.screen, (40, 70, 110), map_rect, 2)

        y = map_rect.y + 20
        x = map_rect.x + 24
        lines = [
            f"SPACECRAFT : CSS (TIANHE) | NORAD 48274 | TLE: {self.engine.tle_source}",
            f"SUBPOINT   : Lat {state['lat_str']}  |  Lon {state['lon_str']}",
            f"ALTITUDE   : {state['alt_km']:.2f} km  |  VELOCITY: {state['vel_kms']:.3f} km/s",
            f"OBSERVER   : {self.obs_lat:.2f}°, {self.obs_lon:.2f}° (Range: {state['obs_dist_km']:.0f} km)",
            "",
            "UPCOMING PASSES (>10° Elevation, UTC):",
        ]
        for ln in lines:
            self.screen.blit(self.font_md.render(ln, True, (210, 230, 250)), (x, y))
            y += 28

        if time.time() - self.last_pass_calc > 30:
            self.cached_passes = self.engine.get_upcoming_passes(
                dt_utc, self.obs_lat, self.obs_lon
            )
            self.last_pass_calc = time.time()

        visible_passes = self.cached_passes[self.pass_scroll:]
        if not visible_passes:
            self.screen.blit(self.font_md.render("  No passes >10° in next 48h.", True, (180, 180, 180)), (x, y))
        for idx, p in enumerate(visible_passes):
            rise_s = p["rise"].strftime("%Y-%m-%d %H:%M")
            set_s = p["set"].strftime("%H:%M")
            max_el = p.get("max_el", 0.0)
            txt = f"  {idx + 1 + self.pass_scroll}. {rise_s} -> {set_s} UTC  (Max El: {max_el:.1f}°)"
            self.screen.blit(self.font_md.render(txt, True, (120, 240, 170)), (x, y))
            y += 28

    # --- Main Loop ---
    def run(self):
        clock = pygame.time.Clock()
        running = True

        try:
            while running:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                        running = False

                if self.hw.joy_dx != 0 or self.hw.joy_dy != 0:
                    self.obs_lon = ((self.obs_lon + self.hw.joy_dx * 1.5 + 180) % 360) - 180
                    self.obs_lat = max(-85.0, min(85.0, self.obs_lat + self.hw.joy_dy * 1.5))

                dt_utc = datetime.now(timezone.utc) + timedelta(minutes=self.time_offset_min)
                state = self.engine.get_state(dt_utc, self.obs_lat, self.obs_lon)
                track = self.engine.get_ground_track(dt_utc)

                self.screen.fill((8, 12, 22))

                mode_names = ["1: WORLD TRACK", "2: SKY RADAR", "3: TELEMETRY & PASSES"]
                header = f"TIANGONG TRACKER | {mode_names[self.mode]} | Zoom {self.zoom_level}x | T{self.time_offset_min:+d}m | {dt_utc.strftime('%H:%M:%S UTC')}"
                self.screen.blit(self.font_lg.render(header, True, (255, 215, 90)), (20, 12))

                map_rect = pygame.Rect(20, 52, self.width - 40, self.height - 125)
                if self.mode == 0:
                    self.draw_world_map(state, track, map_rect)
                elif self.mode == 1:
                    self.draw_sky_radar(state, map_rect)
                else:
                    self.draw_telemetry(state, dt_utc, map_rect)

                hud1 = (
                    f"Lat: {state['lat']:.2f}°  Lon: {state['lon']:.2f}°  "
                    f"Alt: {state['alt_km']:.1f} km  Vel: {state['vel_kms']:.2f} km/s  "
                    f"| Obs({self.obs_lat:.1f}°, {self.obs_lon:.1f}°)"
                )
                hud2 = "[A] Mode  [B] Reset/TLE  [Left/Right] Time -/+10m  [Up/Down] Zoom/Scroll  [Joystick] Move Observer"
                self.screen.blit(self.font_md.render(hud1, True, (210, 230, 255)), (20, self.height - 62))
                self.screen.blit(self.font_sm.render(hud2, True, (130, 160, 195)), (20, self.height - 32))

                pygame.display.flip()
                clock.tick(15)

        except KeyboardInterrupt:
            pass
        finally:
            self.hw.cleanup()
            pygame.quit()


if __name__ == "__main__":
    TiangongApp().run()
