#!/usr/bin/env python3
import csv
import math
import os
import sys
import time
import datetime

try:
    import numpy as np
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    from matplotlib.lines import Line2D
    from matplotlib.widgets import Button
    from matplotlib.transforms import Affine2D
    from PIL import Image
except ImportError:
    print("matplotlib, numpy, and pillow are required. Install them with: python3 -m pip install matplotlib numpy pillow")
    sys.exit(1)

CSV_FILE = "Accelerometer.csv"
LOCATION_FILE = "Location.csv"
WINDOW_SIZE = 16          
COOLDOWN_SAMPLES = 30     
PRAG_ACTIVARE = 4.0
FERESTRA_ANALIZA = 6
CAR_IMAGE = "car.png"

# --- Parametri pentru profilul de viteza derivat din date ---
STATIONARY_WINDOW_S = 1.5   
STATIONARY_THRESHOLD = 0.4  
VELOCITY_DECAY = 0.999      
MAX_SPEED_MS = 30.0
GPS_SANITY_MAX_SPEED_MS = 75.0         
SPEED_THRESHOLD_MS = 0.15   

def read_sensor_data(csv_path):
    times = []
    acc_x = []
    acc_y = []
    acc_z = []

    if not os.path.exists(csv_path):
        raise FileNotFoundError(f"Eroare: Fisierul {csv_path} nu a fost gasit!")

    with open(csv_path, newline="", encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        for row in reader:
            if not row or len(row) < 4:
                continue
            try:
                times.append(float(row[0]))
                acc_x.append(float(row[1]))
                acc_y.append(float(row[2]))
                acc_z.append(float(row[3]))
            except ValueError:
                continue

    if len(times) > 10:
        dt = times[1] - times[0]
        if dt > 0:
            hz = 1.0 / dt
            target_hz = 20.0 
            if hz > target_hz * 1.5:
                step = int(hz / target_hz)
                times = times[::step]
                acc_x = acc_x[::step]
                acc_y = acc_y[::step]
                acc_z = acc_z[::step]
                print(f"[!] Info: Date reduse automat la ~{int(hz/step)}Hz pentru fluiditate.")

    return times, acc_x, acc_y, acc_z

def read_location_data(csv_path):
    """Citeste Location.csv (export Phyphox) si extrage timpul + viteza GPS reala (m/s).
    Esantioanele fara fix GPS valid (Velocity = NaN) sunt ignorate.
    Returneaza (None, None) daca fisierul nu exista sau nu contine nicio viteza valida."""
    if not os.path.exists(csv_path):
        return None, None

    times = []
    velocities = []
    with open(csv_path, newline="", encoding="utf-8") as f:
        reader = csv.reader(f)
        next(reader, None)  # header
        for row in reader:
            if not row or len(row) < 5:
                continue
            try:
                t = float(row[0])
                v = float(row[4])  # "Velocity (m/s)"
            except ValueError:
                continue
            if math.isnan(v):
                continue
            times.append(t)
            velocities.append(v)

    if len(times) < 2:
        return None, None

    # Sortam temporal pentru siguranta (Phyphox le scrie deja in ordine, dar nu garantam)
    order = sorted(range(len(times)), key=lambda i: times[i])
    times = [times[i] for i in order]
    velocities = [velocities[i] for i in order]
    return times, velocities


def detect_anomalies(acc_z, window_size):
    window = [0.0] * window_size
    index = 0
    full = False
    anomaly_types = []
    
    cooldown_counter = 0 
    stare_analiza = 0
    esantioane_analizate = 0
    max_pozitiv = 0.0
    max_negativ = 0.0

    for value in acc_z:
        window[index] = value
        index += 1
        if index >= window_size:
            index = 0
            full = True

        if not full:
            anomaly_types.append(0)
            continue

        if cooldown_counter > 0:
            cooldown_counter -= 1
            anomaly_types.append(0)
            continue

        mean = sum(window) / window_size
        diff = value - mean
        
        if stare_analiza == 0:
            if abs(diff) > PRAG_ACTIVARE:
                stare_analiza = 1
                esantioane_analizate = 0
                max_pozitiv = diff
                max_negativ = diff
                anomaly_types.append(0)
            else:
                anomaly_types.append(0)
        else:
            if diff > max_pozitiv: max_pozitiv = diff
            if diff < max_negativ: max_negativ = diff
            
            esantioane_analizate += 1
            
            if esantioane_analizate >= FERESTRA_ANALIZA:
                stare_analiza = 0
                cooldown_counter = COOLDOWN_SAMPLES
                
                if max_pozitiv >= abs(max_negativ):
                    anomaly_types.append(1)
                else:
                    anomaly_types.append(-1)
            else:
                anomaly_types.append(0)

    return anomaly_types

def compute_moving_average(acc_z, window_size):
    moving_average = []
    window = []
    for value in acc_z:
        window.append(value)
        if len(window) > window_size:
            window.pop(0)
        moving_average.append(sum(window) / len(window))
    return moving_average

def compute_velocity_profile_gps(times, loc_times, loc_velocities):
    """Construieste profilul de viteza/distanta direct din viteza GPS reala (Location.csv),
    interpolata pe grila de timp a accelerometrului. Distanta este integrata trapezoidal."""
    times_np = np.asarray(times, dtype=float)
    loc_t = np.asarray(loc_times, dtype=float)
    loc_v = np.asarray(loc_velocities, dtype=float)
    n = len(times_np)

    velocities = np.interp(times_np, loc_t, loc_v, left=loc_v[0], right=loc_v[-1])
    velocities = np.clip(velocities, 0.0, GPS_SANITY_MAX_SPEED_MS)
    velocities[velocities < SPEED_THRESHOLD_MS] = 0.0

    distances = np.zeros(n)
    for i in range(1, n):
        dt = times_np[i] - times_np[i - 1]
        distances[i] = distances[i - 1] + 0.5 * (velocities[i] + velocities[i - 1]) * dt

    return velocities, distances


def compute_velocity_profile(times, acc_x, acc_y):
    times_np = np.asarray(times, dtype=float)
    ax_np = np.asarray(acc_x, dtype=float)
    ay_np = np.asarray(acc_y, dtype=float)
    n = len(times_np)

    dt_med = np.median(np.diff(times_np)) if n > 1 else 0.05
    win = max(1, int(round(STATIONARY_WINDOW_S / dt_med)))

    def rolling_std(arr, w):
        out = np.empty(len(arr))
        for i in range(len(arr)):
            lo = max(0, i - w + 1)
            out[i] = arr[lo:i + 1].std()
        return out

    std_ax = rolling_std(ax_np, win)
    std_ay = rolling_std(ay_np, win)
    is_stationary = (std_ax < STATIONARY_THRESHOLD) & (std_ay < STATIONARY_THRESHOLD)

    if is_stationary.any():
        gravity_bias = ay_np[is_stationary].mean()
    else:
        gravity_bias = np.median(ay_np)

    net_acc = ay_np - gravity_bias

    velocities = np.zeros(n)
    distances = np.zeros(n)

    for i in range(1, n):
        dt = times_np[i] - times_np[i - 1]

        if is_stationary[i]:
            v = 0.0
        else:
            v = velocities[i - 1] * VELOCITY_DECAY + net_acc[i] * dt
            v = max(0.0, min(v, MAX_SPEED_MS))
            if abs(v) < SPEED_THRESHOLD_MS:
                v = 0.0

        velocities[i] = v
        distances[i] = distances[i - 1] + v * dt

    return velocities, distances

def animate_data(times, acc_z, moving_average, anomalies, acc_x, acc_y, csv_path=None, loc_times=None, loc_velocities=None):
    fig, (ax1, ax2) = plt.subplots(2, 1, gridspec_kw={"height_ratios": [3, 1.6]})

    # Force the window into Full Screen / Maximized mode automatically
    try:
        mng = plt.get_current_fig_manager()
        if hasattr(mng, 'full_screen_toggle'):
            mng.full_screen_toggle()  # Standard fullscreen borderless
        elif hasattr(mng, 'window') and hasattr(mng.window, 'state'):
            mng.window.state('zoomed')  # Windows Tkinter fallback
        elif hasattr(mng, 'window') and hasattr(mng.window, 'showMaximized'):
            mng.window.showMaximized()  # Qt fallback
    except Exception:
        pass

    times_np = np.array(times)
    acc_z_np = np.array(acc_z)
    ma_np = np.array(moving_average)
    dev_np = acc_z_np - ma_np 

    # --- Sincronizare Ceas Inteligentă bazată pe time.csv ---
    is_unix_timestamp = times[0] > 946684800  
    base_datetime = None

    if not is_unix_timestamp:
        # Pasul 1: Încearcă să citească direct din time.csv-ul exportat de Phyphox
        dir_name = os.path.dirname(csv_path) if csv_path else ""
        time_csv_path = os.path.join(dir_name, "time.csv")
        if os.path.exists(time_csv_path):
            try:
                with open(time_csv_path, newline="", encoding="utf-8") as f:
                    reader = csv.reader(f)
                    next(reader, None)  # treci de header
                    for row in reader:
                        if row and row[0] == "START":
                            # Extrage epoch timestamp exact (ex: 1781988770.633)
                            base_datetime = datetime.datetime.fromtimestamp(float(row[2]))
                            break
            except Exception:
                pass

        # Pasul 2: Fallback la data modificării fișierului dacă time.csv lipsește
        if base_datetime is None and csv_path and os.path.exists(csv_path):
            try:
                file_mtime = os.path.getmtime(csv_path)
                total_duration = times[-1] - times[0]
                base_datetime = datetime.datetime.fromtimestamp(file_mtime - total_duration)
            except Exception:
                pass

        # Pasul 3: Ultimul fallback de siguranță dacă totul e indisponibil (Ora 12)
        if base_datetime is None:
            base_datetime = datetime.datetime.now().replace(hour=12, minute=0, second=0, microsecond=0)

    if loc_times is not None and loc_velocities is not None:
        print("[+] Info: Viteza reala (GPS, din Location.csv) este folosita pentru afisare.")
        velocities_np, distances_np = compute_velocity_profile_gps(times, loc_times, loc_velocities)
    else:
        print("[!] Info: Nu exista viteza GPS valida in Location.csv, se estimeaza viteza din accelerometru.")
        velocities_np, distances_np = compute_velocity_profile(times, acc_x, acc_y)
    orig_ylim = (min(acc_z) - 0.75, max(acc_z) + 0.75)

    ax1.plot(times, acc_z, label="Acc Z", color="#1f77b4", linewidth=1.2)
    ax1.plot(times, moving_average, label="Mean", color="#ff7f0e", linestyle="--", linewidth=1.4)
    ax1.set_ylim(orig_ylim)
    ax1.set_title("Simulator Dinamic Sincronizat (Viteză Reală)", y=1.05)
    ax1.set_ylabel("Accelerație Z (m/s^2)") 
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower left", bbox_to_anchor=(0.0, 1.02), borderaxespad=0.0, frameon=True)

    ax1.tick_params(axis='x', labelbottom=True)
    ax1.set_xlabel("Timp (s)", labelpad=8)

    ax2.set_ylim(0.0, 1.0)
    ax2.tick_params(axis='x', which='both', bottom=False, top=False, labelbottom=False)
    ax2.tick_params(axis='y', which='both', left=False, right=False, labelleft=False)
    for spine in ax2.spines.values():
        spine.set_visible(False)

    try:
        car_img = Image.open(CAR_IMAGE)
        car_img_array = np.array(car_img)
    except FileNotFoundError:
        car_img_array = np.zeros((50, 100, 4), dtype=np.uint8)
        car_img_array[:, :, 0] = 31; car_img_array[:, :, 1] = 119; car_img_array[:, :, 2] = 180; car_img_array[:, :, 3] = 255  

    car_height_data = 0.18
    car_width_data = 1.8
    car_bottom_offset = 0.03

    ROAD_SURFACE_BOTTOM = 0.45
    ROAD_SURFACE_TOP = 0.90
    ROAD_MIDDLE = (ROAD_SURFACE_BOTTOM + ROAD_SURFACE_TOP) / 2.0
    POTHOLE_Y_CENTER = ROAD_SURFACE_BOTTOM + 0.095

    ax2.fill_between([distances_np[0] - 100, distances_np[-1] + 100], ROAD_SURFACE_BOTTOM, ROAD_SURFACE_TOP, color="#3a3a3c", zorder=4) 
    ax2.fill_between([distances_np[0] - 100, distances_np[-1] + 100], 0.20, ROAD_SURFACE_BOTTOM, color="#2c2c2e", zorder=3) 
    
    ax2.plot([distances_np[0] - 100, distances_np[-1] + 100], [ROAD_SURFACE_TOP, ROAD_SURFACE_TOP], color="#636366", linewidth=1, zorder=5)
    ax2.plot([distances_np[0] - 100, distances_np[-1] + 100], [ROAD_SURFACE_BOTTOM, ROAD_SURFACE_BOTTOM], color="#aeaeac", linewidth=1.5, zorder=5)
    ax2.plot([distances_np[0] - 100, distances_np[-1] + 100], [ROAD_MIDDLE, ROAD_MIDDLE], color="white", linestyle="--", linewidth=1, alpha=0.4, zorder=5)

    marker_x = np.arange(distances_np[0] - 50, distances_np[-1] + 60, 10.0)
    marker_y1 = ROAD_SURFACE_BOTTOM + 0.03
    marker_y2 = ROAD_SURFACE_TOP - 0.03
    for mx in marker_x:
        ax2.plot([mx, mx + 1.2], [marker_y1, marker_y1], color="white", linewidth=2, alpha=0.8, solid_capstyle="butt", zorder=6)
        ax2.plot([mx, mx + 1.2], [marker_y2, marker_y2], color="white", linewidth=2, alpha=0.8, solid_capstyle="butt", zorder=6)

    speedbump_width = 0.65   
    pothole_width = 0.4     
    events_list = []

    for i, anom in enumerate(anomalies):
        s_center = distances_np[i] 
        if anom != 0:
            events_list.append((s_center, anom))
        
        if anom == 1: 
            y_vals = np.linspace(ROAD_SURFACE_BOTTOM, ROAD_SURFACE_TOP, 35)
            bulge = 0.05 * np.sin(np.pi * (y_vals - ROAD_SURFACE_BOTTOM) / (ROAD_SURFACE_TOP - ROAD_SURFACE_BOTTOM))
            num_slices = 16
            for s_idx in range(num_slices):
                pct1 = s_idx / num_slices; pct2 = (s_idx + 1) / num_slices
                x_off1 = speedbump_width * (pct1 - 0.5); x_off2 = speedbump_width * (pct2 - 0.5)
                stripe_idx = int(pct1 * 4)
                base_rgb = np.array([255, 204, 0]) if stripe_idx % 2 == 0 else np.array([28, 28, 30])
                shading = np.sin(np.pi * pct1) 
                shaded_rgb = (base_rgb * (0.55 + 0.45 * shading)) / 255.0
                hex_color = '#%02x%02x%02x' % (int(shaded_rgb[0]*255), int(shaded_rgb[1]*255), int(shaded_rgb[2]*255))
                ax2.fill_betweenx(y_vals, s_center + x_off1 + bulge, s_center + x_off2 + bulge, color=hex_color, zorder=6)
            
        elif anom == -1: 
            px = np.linspace(s_center - pothole_width/2, s_center + pothole_width/2, 25)
            py_bottom = POTHOLE_Y_CENTER - 0.035 * np.sin(np.pi * (px - (s_center - pothole_width/2)) / pothole_width)
            py_top = POTHOLE_Y_CENTER + 0.035 * np.sin(np.pi * (px - (s_center - pothole_width/2)) / pothole_width)
            ax2.fill_between(px, py_bottom, py_top, color="#1c1c1e", zorder=6)
            ax2.plot(px, py_bottom, color="#0f0f10", linewidth=1.2, zorder=7)
            ax2.plot(px, py_top, color="#444444", linewidth=1, alpha=0.6, zorder=7)

    car_image = ax2.imshow(car_img_array, aspect='auto', origin='upper', zorder=20)

    num_potholes = anomalies.count(-1)
    num_speedbumps = anomalies.count(1)
    total_events = num_potholes + num_speedbumps

    status_text = fig.text(0.08, 0.14, "Ora: --:--:--   Timp Scurs: 0.0s   Viteză: 0.0 km/h   Eveniment: Normal", fontsize=12, weight="bold")
    stats_string = f"Total evenimente detectate: {total_events}  |  Gropi: {num_potholes}  |  Limitatoare: {num_speedbumps}"
    stats_text = fig.text(0.08, 0.09, stats_string, fontsize=11, color="#444444", weight="bold")
    
    event_text = ax1.text(0.02, 0.93, "", transform=ax1.transAxes, fontsize=11, bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "gray"})

    fig.subplots_adjust(bottom=0.24, top=0.88, hspace=0.45)
    timer = fig.canvas.new_timer(interval=40)

    state = {
        "playback_time": times[0], "last_tick": None, "running": False, "panning": False,
        "mouse_start_x": 0.0, "playback_time_start": times[0], 
        "graph_view_width": 5.0,  
        "road_view_meters": 25.0, 
        "rewind_pressed": False, "ff_pressed": False, "press_start_time": 0.0, "was_held": False
    }

    def get_obstacle_profile_height(s_wheel):
        h = 0.0
        for s_anom, anom_type in events_list:
            if anom_type == 1: 
                half_w = speedbump_width / 2.0
                if abs(s_wheel - s_anom) < half_w:
                    h_bump = 0.06 * math.cos(math.pi * (s_wheel - s_anom) / speedbump_width)
                    h = max(h, h_bump)
            elif anom_type == -1: 
                half_w = pothole_width / 2.0
                if abs(s_wheel - s_anom) < half_w:
                    h_dip = -0.045 * math.cos(math.pi * (s_wheel - s_anom) / pothole_width)
                    h = min(h, h_dip)
        return h

    def update_display():
        t = state["playback_time"]
        g_vw = state["graph_view_width"]
        r_vm = state["road_view_meters"]
        
        idx = np.searchsorted(times_np, t, side="right") - 1
        idx = max(0, min(idx, len(distances_np) - 1))
        v = velocities_np[idx]
        if abs(v) < SPEED_THRESHOLD_MS:
            v = 0.0
            s = distances_np[idx]
        else:
            s = np.interp(t, times_np, distances_np)
        
        ax1.set_xlim(t - g_vw * 0.30, t + g_vw * 0.70)
        ax2.set_xlim(s - r_vm * 0.30, s + r_vm * 0.70)

        car_height_data = 0.35
        wheelbase_s = car_width_data * 0.62  
        
        s_front = s + wheelbase_s / 2
        s_rear = s - wheelbase_s / 2
        
        dev_front = np.interp(t, times_np, dev_np)
        SCALE_FACTOR = 0.004
        jitter = dev_front * SCALE_FACTOR
        
        profile_front = get_obstacle_profile_height(s_front)
        profile_rear = get_obstacle_profile_height(s_rear)
        
        total_front = profile_front + jitter
        total_rear = profile_rear + jitter

        y_center_offset = (total_front + total_rear) / 2.0
        pitch_rad = math.atan2(total_front - total_rear, wheelbase_s)
        pitch_deg = math.degrees(pitch_rad)

        car_y_bottom = ROAD_SURFACE_BOTTOM + car_bottom_offset
        car_image.set_extent([
            s - car_width_data / 2, 
            s + car_width_data / 2, 
            car_y_bottom, 
            car_y_bottom + car_height_data
        ])
        
        transform = (
            Affine2D()
            .rotate_deg_around(s, ROAD_SURFACE_BOTTOM, pitch_deg)
            .translate(0, y_center_offset)
            + ax2.transData
        )
        car_image.set_transform(transform)
        
        active_event = 0
        for s_anom, anom_type in events_list:
            w = speedbump_width if anom_type == 1 else pothole_width
            if (s_anom - w/2) <= s_front and s_rear <= (s_anom + w/2):
                active_event = anom_type

        status = "Normal"; event_color = "white"; event_edge = "gray"
        if active_event == 1: status = "Speedbump ↑"; event_color = "#fff3cd"; event_edge = "#ff9800"
        elif active_event == -1: status = "Pothole ↓"; event_color = "#ffcdd2"; event_edge = "#f44336"

        elapsed_seconds = t - times[0]
        if is_unix_timestamp:
            clock_str = time.strftime('%H:%M:%S', time.localtime(t))
        else:
            current_clock = base_datetime + datetime.timedelta(seconds=elapsed_seconds)
            clock_str = current_clock.strftime('%H:%M:%S')

        status_text.set_text(f"Ora: {clock_str}   Timp Scurs: {elapsed_seconds:.1f}s   Viteză: {v*3.6:.1f} km/h   Eveniment: {status}")
        event_text.set_bbox({"facecolor": event_color, "alpha": 0.9, "edgecolor": event_edge, "linewidth": 2})
        event_text.set_text(f"Detecție: {status}" if active_event != 0 else "Detecție: normal")
        fig.canvas.draw_idle()

    def zoom_on_scroll(event):
        if event.inaxes != ax1 and event.inaxes != ax2: return
        base_scale = 1.2
        factor = (1.0 / base_scale) if event.button == 'up' else base_scale

        if event.inaxes == ax1:
            state["graph_view_width"] *= factor
            state["graph_view_width"] = max(1.5, min(state["graph_view_width"], times[-1] - times[0]))
        elif event.inaxes == ax2:
            state["road_view_meters"] *= factor
            state["road_view_meters"] = max(5.0, min(state["road_view_meters"], 150.0))

        update_display()

    def on_mouse_press(event):
        if event.button != 1: return
        if event.inaxes == ax1 or event.inaxes == ax2:
            state["panning"] = True
            state["mouse_start_x"] = event.x
            state["playback_time_start"] = state["playback_time"]
        elif event.inaxes == rewind_ax:
            state["rewind_pressed"] = True; state["press_start_time"] = time.time(); state["was_held"] = False; state["last_tick"] = time.time()
        elif event.inaxes == ff_ax:
            state["ff_pressed"] = True; state["press_start_time"] = time.time(); state["was_held"] = False; state["last_tick"] = time.time()

    def on_mouse_move(event):
        if state["panning"]:
            if event.x is None: return
            active_ax = ax1 if event.inaxes == ax1 else ax2
            dx_time = ((event.x - state["mouse_start_x"]) / active_ax.get_window_extent().width) * state["graph_view_width"]
            state["playback_time"] = state["playback_time_start"] - dx_time
            if state["playback_time"] < times[0]: state["playback_time"] = times[0]
            if state["playback_time"] > times[-1]: state["playback_time"] = times[-1]
            update_display()

    def on_mouse_release(event):
        if event.button != 1: return
        state["panning"] = False
        now = time.time()
        if state["rewind_pressed"]:
            state["rewind_pressed"] = False
            if not state["was_held"] or (now - state["press_start_time"] <= 0.3): state["playback_time"] -= 1.0  
        if state["ff_pressed"]:
            state["ff_pressed"] = False
            if not state["was_held"] or (now - state["press_start_time"] <= 0.3): state["playback_time"] += 1.0  
        if state["playback_time"] < times[0]: state["playback_time"] = times[0]
        if state["playback_time"] > times[-1]: state["playback_time"] = times[-1]
        update_display()

    fig.canvas.mpl_connect('scroll_event', zoom_on_scroll)
    fig.canvas.mpl_connect('button_press_event', on_mouse_press)
    fig.canvas.mpl_connect('motion_notify_event', on_mouse_move)
    fig.canvas.mpl_connect('button_release_event', on_mouse_release)

    def timer_tick():
        now = time.time()
        dt = 0.04 if state["last_tick"] is None else now - state["last_tick"]
        state["last_tick"] = now

        if state["rewind_pressed"]:
            if now - state["press_start_time"] > 0.3:
                state["was_held"] = True; state["playback_time"] -= dt * 6.0  
        elif state["ff_pressed"]:
            if now - state["press_start_time"] > 0.3:
                state["was_held"] = True; state["playback_time"] += dt * 6.0  
        elif state["running"]:
            state["playback_time"] += dt

        if state["playback_time"] < times[0]: state["playback_time"] = times[0]
        if state["playback_time"] >= times[-1]:
            state["playback_time"] = times[-1]
            if state["running"]: state["running"] = False; play_button.label.set_text("Play")

        update_display()

    timer.add_callback(timer_tick)

    rewind_ax = fig.add_axes([0.31, 0.02, 0.10, 0.045], facecolor="#f0f0f0")
    button_ax = fig.add_axes([0.44, 0.02, 0.12, 0.045], facecolor="#f0f0f0")
    ff_ax     = fig.add_axes([0.59, 0.02, 0.10, 0.045], facecolor="#f0f0f0")

    rewind_button = Button(rewind_ax, "<<", color="#2196F3", hovercolor="#0b7dda")
    play_button   = Button(button_ax, "Play", color="#4CAF50", hovercolor="#45A049")
    ff_button     = Button(ff_ax, ">>", color="#2196F3", hovercolor="#0b7dda")

    rewind_button.label.set_color('white'); rewind_button.label.set_weight('bold')
    ff_button.label.set_color('white'); ff_button.label.set_weight('bold')

    def toggle_play(event):
        if state["running"]:
            state["running"] = False; play_button.label.set_text("Play")
        else:
            state["running"] = True; state["last_tick"] = time.time(); play_button.label.set_text("Pause")

    play_button.on_clicked(toggle_play)
    
    timer.start()
    plt.show()

def main():
    csv_path = CSV_FILE if len(sys.argv) == 1 else sys.argv[1]
    try: times, acc_x, acc_y, acc_z = read_sensor_data(csv_path)
    except FileNotFoundError as e: print(e); sys.exit(1)

    location_path = os.path.join(os.path.dirname(csv_path), LOCATION_FILE)
    loc_times, loc_velocities = read_location_data(location_path)

    anomalies = detect_anomalies(acc_z, WINDOW_SIZE)
    moving_average = compute_moving_average(acc_z, WINDOW_SIZE)
    
    print("--- Pornire Interfață Media Player (FSM Signature Matching) ---")
    animate_data(times, acc_z, moving_average, anomalies, acc_x, acc_y, csv_path, loc_times, loc_velocities)

if __name__ == "__main__":
    main()