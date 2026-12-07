#!/usr/bin/env python3
"""
Tiangong Space Station Orbital Tracker
For MilkV Board with GPIO buttons and display
"""

import pygame
import math
import time
from datetime import datetime, timedelta
from skyfield.api import load, wgs84, EarthSatellite
from skyfield.timelib import Time
from gpiozero import Button
import threading

# ============== GPIO SETUP (from test_keyboard.py) ==============
key_b = Button(19, pull_up=True, bounce_time=0.05)      # Button B - Toggle info panel
key_a = Button(26, pull_up=True, bounce_time=0.05)      # Button A - Toggle ground track
key_up = Button(0, pull_up=True, bounce_time=0.05)      # Up - Zoom in
key_left = Button(5, pull_up=True, bounce_time=0.05)    # Left - Slow down time
key_down = Button(6, pull_up=True, bounce_time=0.05)    # Down - Zoom out
key_right = Button(13, pull_up=True, bounce_time=0.05)  # Right - Speed up time

# ============== PYGAME SETUP ==============
pygame.init()
info = pygame.display.Info()
WIDTH, HEIGHT = info.current_w, info.current_h
screen = pygame.display.set_mode((WIDTH, HEIGHT), pygame.FULLSCREEN)
pygame.display.set_caption("Tiangong Space Station Tracker")
clock = pygame.time.Clock()

# Colors
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
BLUE = (30, 100, 200)
GREEN = (0, 255, 100)
RED = (255, 50, 50)
YELLOW = (255, 255, 0)
CYAN = (0, 255, 255)
ORANGE = (255, 165, 0)
DARK_BLUE = (10, 20, 50)

# Fonts
font_small = pygame.font.Font(None, 24)
font_medium = pygame.font.Font(None, 32)
font_large = pygame.font.Font(None, 48)

# ============== LOAD SKYFIELD DATA ==============
print("Loading ephemeris data...")
ts = load.timescale()
eph = load('de421.bsp')
earth = eph['earth']

# Tiangong TLE (will be updated from online source)
TIANGONG_TLE_URL = 'https://celestrak.org/NORAD/elements/gp.php?CATNR=48274&FORMAT=TLE'

def load_tiangong():
    """Load Tiangong satellite from TLE data"""
    try:
        satellites = load.tle_file(TIANGONG_TLE_URL, reload=True)
        for sat in satellites:
            if 'TIANGONG' in sat.name.upper() or 'CSS' in sat.name.upper():
                print(f"Loaded: {sat.name}")
                return sat
        # If not found by name, return first satellite
        if satellites:
            print(f"Loaded: {satellites[0].name}")
            return satellites[0]
    except Exception as e:
        print(f"Error loading TLE: {e}")
        # Fallback TLE (update these periodically)
        line1 = "1 48274U 21035A   24001.50000000  .00010000  00000-0  10000-3 0  9999"
        line2 = "2 48274  41.4700 200.0000 0006000  90.0000 270.0000 15.60000000 10000"
        return EarthSatellite(line1, line2, "TIANGONG", ts)
    return None

tiangong = load_tiangong()

# ============== APPLICATION STATE ==============
class AppState:
    def __init__(self):
        self.zoom = 1.0
        self.time_speed = 1.0  # Real-time multiplier
        self.time_offset = 0   # Seconds offset from now
        self.show_info = True
        self.show_ground_track = True
        self.show_orbit_path = True
        self.ground_track_points = []
        self.orbit_path_points = []
        
state = AppState()

# ============== BUTTON HANDLERS ==============
def on_button_a():
    state.show_ground_track = not state.show_ground_track
    print(f"Ground track: {'ON' if state.show_ground_track else 'OFF'}")

def on_button_b():
    state.show_info = not state.show_info
    print(f"Info panel: {'ON' if state.show_info else 'OFF'}")

def on_up():
    state.zoom = min(state.zoom * 1.2, 5.0)
    print(f"Zoom: {state.zoom:.1f}x")

def on_down():
    state.zoom = max(state.zoom / 1.2, 0.5)
    print(f"Zoom: {state.zoom:.1f}x")

def on_left():
    state.time_speed = max(state.time_speed / 2, 0.25)
    print(f"Time speed: {state.time_speed}x")

def on_right():
    state.time_speed = min(state.time_speed * 2, 64)
    print(f"Time speed: {state.time_speed}x")

key_a.when_pressed = on_button_a
key_b.when_pressed = on_button_b
key_up.when_pressed = on_up
key_down.when_pressed = on_down
key_left.when_pressed = on_left
key_right.when_pressed = on_right

# ============== PROJECTION FUNCTIONS ==============
def lat_lon_to_screen(lat, lon, center_x, center_y, scale):
    """Convert lat/lon to screen coordinates (Equirectangular projection)"""
    x = center_x + (lon / 180) * (WIDTH // 2) * scale
    y = center_y - (lat / 90) * (HEIGHT // 2) * scale
    return int(x), int(y)

def draw_earth_map(surface, center_x, center_y, scale):
    """Draw a simple Earth map with continents outline"""
    # Draw ocean background
    map_width = int(WIDTH * scale)
    map_height = int(HEIGHT * scale)
    map_rect = pygame.Rect(
        center_x - map_width // 2,
        center_y - map_height // 2,
        map_width,
        map_height
    )
    pygame.draw.rect(surface, DARK_BLUE, map_rect)
    
    # Draw grid lines
    for lon in range(-180, 181, 30):
        x1, y1 = lat_lon_to_screen(90, lon, center_x, center_y, scale)
        x2, y2 = lat_lon_to_screen(-90, lon, center_x, center_y, scale)
        pygame.draw.line(surface, (30, 50, 80), (x1, y1), (x2, y2), 1)
    
    for lat in range(-90, 91, 30):
        x1, y1 = lat_lon_to_screen(lat, -180, center_x, center_y, scale)
        x2, y2 = lat_lon_to_screen(lat, 180, center_x, center_y, scale)
        pygame.draw.line(surface, (30, 50, 80), (x1, y1), (x2, y2), 1)
    
    # Simplified continent outlines (key points)
    continents = [
        # North America
        [(-170, 65), (-140, 70), (-100, 70), (-80, 65), (-60, 45), (-80, 25), 
         (-90, 15), (-105, 20), (-120, 35), (-125, 50), (-170, 65)],
        # South America
        [(-80, 10), (-60, 5), (-35, -5), (-40, -20), (-55, -25), (-70, -55), 
         (-75, -45), (-70, -20), (-80, 0), (-80, 10)],
        # Europe
        [(-10, 35), (0, 40), (10, 45), (30, 45), (40, 50), (50, 55), 
         (60, 70), (30, 70), (10, 60), (-10, 50), (-10, 35)],
        # Africa
        [(-15, 35), (10, 35), (35, 30), (50, 10), (40, -5), (30, -35), 
         (20, -35), (10, -20), (0, 5), (-15, 15), (-15, 35)],
        # Asia
        [(60, 70), (100, 75), (170, 65), (140, 50), (130, 40), (120, 25), 
         (100, 20), (80, 10), (70, 20), (60, 30), (40, 40), (50, 55), (60, 70)],
        # Australia
        [(115, -20), (150, -15), (155, -25), (150, -40), (135, -35), 
         (120, -35), (115, -20)],
    ]
    
    for continent in continents:
        points = [lat_lon_to_screen(lat, lon, center_x, center_y, scale) 
                  for lon, lat in continent]
        if len(points) > 2:
            pygame.draw.polygon(surface, GREEN, points, 0)
            pygame.draw.polygon(surface, (0, 150, 50), points, 2)

def calculate_ground_track(satellite, t_start, duration_minutes=90, steps=180):
    """Calculate ground track for one orbit"""
    points = []
    for i in range(steps):
        t = ts.utc(t_start.utc_datetime() + timedelta(minutes=i * duration_minutes / steps))
        geocentric = satellite.at(t)
        subpoint = wgs84.subpoint(geocentric)
        points.append((subpoint.latitude.degrees, subpoint.longitude.degrees))
    return points

def draw_ground_track(surface, points, center_x, center_y, scale, color=YELLOW):
    """Draw the ground track with line breaks at map edges"""
    if len(points) < 2:
        return
    
    prev_x, prev_y = None, None
    for lat, lon in points:
        x, y = lat_lon_to_screen(lat, lon, center_x, center_y, scale)
        if prev_x is not None:
            # Check for wrap-around
            if abs(x - prev_x) < WIDTH // 2:
                pygame.draw.line(surface, color, (prev_x, prev_y), (x, y), 2)
        prev_x, prev_y = x, y

def draw_satellite(surface, lat, lon, center_x, center_y, scale, t):
    """Draw the Tiangong space station with animation"""
    x, y = lat_lon_to_screen(lat, lon, center_x, center_y, scale)
    
    # Pulsing effect
    pulse = abs(math.sin(time.time() * 3)) * 5 + 10
    
    # Draw satellite icon
    pygame.draw.circle(surface, RED, (x, y), int(pulse))
    pygame.draw.circle(surface, WHITE, (x, y), int(pulse) - 3)
    pygame.draw.circle(surface, RED, (x, y), 5)
    
    # Draw solar panels
    panel_len = 20
    pygame.draw.rect(surface, CYAN, (x - panel_len - 5, y - 3, panel_len, 6))
    pygame.draw.rect(surface, CYAN, (x + 5, y - 3, panel_len, 6))
    
    # Label
    label = font_small.render("TIANGONG", True, WHITE)
    surface.blit(label, (x - label.get_width() // 2, y - 30))
    
    return x, y

def draw_info_panel(surface, lat, lon, alt, velocity, t):
    """Draw information panel"""
    panel_width = 280
    panel_height = 200
    panel = pygame.Surface((panel_width, panel_height), pygame.SRCALPHA)
    panel.fill((0, 0, 0, 180))
    
    # Title
    title = font_medium.render("TIANGONG STATION", True, CYAN)
    panel.blit(title, (10, 10))
    
    # Data
    dt = t.utc_datetime()
    info_lines = [
        f"UTC: {dt.strftime('%Y-%m-%d %H:%M:%S')}",
        f"Latitude:  {lat:+.4f}°",
        f"Longitude: {lon:+.4f}°",
        f"Altitude:  {alt:.1f} km",
        f"Velocity:  {velocity:.1f} km/s",
        f"Time Speed: {state.time_speed}x",
        f"Zoom: {state.zoom:.1f}x",
    ]
    
    y_offset = 45
    for line in info_lines:
        text = font_small.render(line, True, WHITE)
        panel.blit(text, (10, y_offset))
        y_offset += 22
    
    surface.blit(panel, (10, 10))

def draw_controls_help(surface):
    """Draw controls help"""
    help_lines = [
        "Controls:",
        "A: Toggle ground track",
        "B: Toggle info panel",
        "↑/↓: Zoom in/out",
        "←/→: Time speed",
        "ESC: Exit"
    ]
    
    y = HEIGHT - len(help_lines) * 20 - 10
    for line in help_lines:
        text = font_small.render(line, True, (150, 150, 150))
        surface.blit(text, (10, y))
        y += 20

# ============== MAIN LOOP ==============
def main():
    running = True
    last_time = time.time()
    center_x, center_y = WIDTH // 2, HEIGHT // 2
    
    # Pre-calculate initial ground track
    t_now = ts.now()
    state.ground_track_points = calculate_ground_track(tiangong, t_now)
    last_track_update = time.time()
    
    print("Tiangong Tracker started!")
    print("Press ESC to exit")
    
    while running:
        current_time = time.time()
        dt = current_time - last_time
        last_time = current_time
        
        # Update time offset based on speed
        state.time_offset += dt * (state.time_speed - 1)
        
        # Handle events
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_a:
                    on_button_a()
                elif event.key == pygame.K_b:
                    on_button_b()
                elif event.key == pygame.K_UP:
                    on_up()
                elif event.key == pygame.K_DOWN:
                    on_down()
                elif event.key == pygame.K_LEFT:
                    on_left()
                elif event.key == pygame.K_RIGHT:
                    on_right()
        
        # Calculate current time with offset
        sim_time = ts.utc(datetime.utcnow() + timedelta(seconds=state.time_offset))
        
        # Get satellite position
        geocentric = tiangong.at(sim_time)
        subpoint = wgs84.subpoint(geocentric)
        lat = subpoint.latitude.degrees
        lon = subpoint.longitude.degrees
        alt = subpoint.elevation.km
        
        # Calculate velocity
        velocity = geocentric.velocity.km_per_s
        speed = math.sqrt(sum(v**2 for v in velocity))
        
        # Update ground track periodically
        if current_time - last_track_update > 60:
            state.ground_track_points = calculate_ground_track(tiangong, sim_time)
            last_track_update = current_time
        
        # Clear screen
        screen.fill(BLACK)
        
        # Draw Earth map
        draw_earth_map(screen, center_x, center_y, state.zoom)
        
        # Draw ground track
        if state.show_ground_track:
            draw_ground_track(screen, state.ground_track_points, 
                            center_x, center_y, state.zoom)
        
        # Draw satellite
        draw_satellite(screen, lat, lon, center_x, center_y, state.zoom, sim_time)
        
        # Draw info panel
        if state.show_info:
            draw_info_panel(screen, lat, lon, alt, speed, sim_time)
        
        # Draw controls help
        draw_controls_help(screen)
        
        # Update display
        pygame.display.flip()
        clock.tick(30)
    
    pygame.quit()

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nExiting...")
    finally:
        pygame.quit()