#!/usr/bin/env python3
"""3D two-link arm tracking with two MPU6050s and Madgwick 6-axis.

No separate Madgwick package required. UDP mode uses only the Python standard library.
USB serial mode still supports pyserial.
Python's built-in tkinter renders a procedural anatomical-style left arm or engineering cylinders with an orbiting camera.

    python arm3d.py --upper /dev/ttyUSB0 --forearm /dev/ttyUSB1
    python arm3d.py --udp
    python arm3d.py --demo

Quick zero: C while BOTH segments hang straight down.
Guided LEFT-arm calibration: M, capture four straight-arm poses and a
90-degree bent-elbow pose. Pose 5 is first checked independently against
the preliminary four-pose fit, then included in the final five-pose fit.
Camera: presets 1-9 (or 3x3 buttons), drag to orbit, wheel to zoom.
H: toggle Human arm / Engineering cylinders. Palm/hand is illustrative, not separately tracked.
WARNING: 6-axis IMUs cannot fix heading (yaw); expect heading drift.
"""
import argparse
import json
from pathlib import Path
import math
import socket
import threading
import time
import tkinter as tk
from dataclasses import dataclass

from left_arm_calibration import (
    POSES, fit_sensor, qaverage, qangle_deg, validate_bent_pose,
    direction_error_deg, norm as vecnorm, rz,
)
from human_arm_mesh import build_human_arm

try:
    import serial
except ImportError:
    serial = None


def normalize(q):
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q) if n > 1e-12 else (1.0, 0.0, 0.0, 0.0)


def conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def multiply(q, r):
    a, b, c, d = q
    w, x, y, z = r
    return (a*w-b*x-c*y-d*z, a*x+b*w+c*z-d*y,
            a*y-b*z+c*w+d*x, a*z+b*y-c*x+d*w)


def rotate(q, v):
    # For a normalized quaternion, perform q * (0, v) * q^(-1).
    p = multiply(multiply(q, (0.0, *v)), conjugate(q))
    return p[1:]


def from_accel(ax, ay, az):
    """Initial sensor-to-world attitude: sensor-specific force -> world +Z.

    Yaw remains inherently arbitrary without a magnetometer; initially the
    two sensors must have approximately matching forward/outward axes.
    """
    norm = math.sqrt(ax*ax + ay*ay + az*az)
    if norm < 0.15:
        return (1.0, 0.0, 0.0, 0.0)
    x, y, z = ax / norm, ay / norm, az / norm
    if z < -0.9999:
        return (0.0, 1.0, 0.0, 0.0)
    return normalize((1.0 + z, y, -x, 0.0))


def axis_angle(axis, angle):
    s = math.sin(angle/2)
    return (math.cos(angle/2), axis[0]*s, axis[1]*s, axis[2]*s)


class Madgwick:
    """Original-style IMU (6-axis) Madgwick update, gyro in deg/s."""
    def __init__(self, beta=0.09):
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.beta = beta
        self.started = False

    def update(self, gx, gy, gz, ax, ay, az, dt):
        if not self.started:
            self.q = from_accel(ax, ay, az)
            self.started = True
        q0, q1, q2, q3 = self.q
        gx, gy, gz = [math.radians(v) for v in (gx, gy, gz)]
        qd0 = .5 * (-q1*gx - q2*gy - q3*gz)
        qd1 = .5 * ( q0*gx + q2*gz - q3*gy)
        qd2 = .5 * ( q0*gy - q1*gz + q3*gx)
        qd3 = .5 * ( q0*gz + q1*gy - q2*gx)

        a2 = ax*ax + ay*ay + az*az
        if a2 > 1e-9:
            inv = 1.0 / math.sqrt(a2)
            ax, ay, az = ax*inv, ay*inv, az*inv
            _2q0, _2q1, _2q2, _2q3 = 2*q0, 2*q1, 2*q2, 2*q3
            _4q0, _4q1, _4q2 = 4*q0, 4*q1, 4*q2
            _8q1, _8q2 = 8*q1, 8*q2
            q00, q11, q22, q33 = q0*q0, q1*q1, q2*q2, q3*q3
            s0 = _4q0*q22 + _2q2*ax + _4q0*q11 - _2q1*ay
            s1 = (_4q1*q33 - _2q3*ax + 4*q00*q1 - _2q0*ay - _4q1
                  + _8q1*q11 + _8q1*q22 + _4q1*az)
            s2 = (4*q00*q2 + _2q0*ax + _4q2*q33 - _2q3*ay - _4q2
                  + _8q2*q11 + _8q2*q22 + _4q2*az)
            s3 = 4*q11*q3 - _2q1*ax + 4*q22*q3 - _2q2*ay
            sn = math.sqrt(s0*s0+s1*s1+s2*s2+s3*s3)
            if sn > 1e-10:
                inv_s = 1.0 / sn
                qd0 -= self.beta*s0*inv_s
                qd1 -= self.beta*s1*inv_s
                qd2 -= self.beta*s2*inv_s
                qd3 -= self.beta*s3*inv_s
        self.q = normalize((q0+qd0*dt, q1+qd1*dt, q2+qd2*dt, q3+qd3*dt))
        return self.q


@dataclass
class Snapshot:
    q: tuple = (1.0, 0.0, 0.0, 0.0)
    count: int = 0
    timestamp: float = 0.0
    error: str = ''
    missed: int = 0
    epoch: int = 0


class SensorReader:
    def __init__(self, port, name):
        self.port = port
        self.name = name
        self.lock = threading.Lock()
        self.data = Snapshot()
        self.filter = Madgwick(beta=.09)
        self.last_ms = None
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def snapshot(self):
        with self.lock:
            return Snapshot(self.data.q, self.data.count,
                            self.data.timestamp, self.data.error)

    def _loop(self):
        try:
            with serial.Serial(self.port, 115200, timeout=.25) as conn:
                # Opening a serial port may reset the ESP8266; initial '#' lines
                # and the first ~1.5s of gyro calibration are expected.
                while not self.stopping.is_set():
                    line = conn.readline().decode('ascii', errors='replace').strip()
                    if not line or line.startswith('#'):
                        continue
                    parts = line.split(',')
                    if len(parts) != 7:
                        continue
                    try:
                        ms = int(parts[0])
                        ax, ay, az, gx, gy, gz = map(float, parts[1:])
                    except ValueError:
                        continue
                    if self.last_ms is None:
                        dt = .01
                    else:
                        dt = ((ms - self.last_ms) & 0xFFFFFFFF) / 1000.0
                        if not (.004 < dt < .040):
                            dt = .01
                    self.last_ms = ms
                    q = self.filter.update(gx, gy, gz, ax, ay, az, dt)
                    with self.lock:
                        self.data.q = q
                        self.data.count += 1
                        self.data.timestamp = time.monotonic()
        except (OSError, Exception) as exc:
            with self.lock:
                self.data.error = str(exc)

    def stop(self):
        self.stopping.set()



class UdpSensorReader:
    """Receives one identified UDP stream and survives Wi-Fi dropout/reconnect.

    Packet: NAME,seq,ms,ax,ay,az,gx,gy,gz
    seq allows monitoring loss; ms, not network receive time, drives Madgwick.
    """
    def __init__(self, port, name):
        self.port = port
        self.name = name
        self.expected_id = 'IMU_UPPER' if name == 'upper' else 'IMU_FOREARM'
        self.lock = threading.Lock()
        self.data = Snapshot()
        self.filter = Madgwick(beta=.09)
        self.last_ms = None
        self.last_seq = None
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stopping.set()

    def snapshot(self):
        with self.lock:
            return Snapshot(self.data.q, self.data.count, self.data.timestamp,
                            self.data.error, self.data.missed, self.data.epoch)

    def _loop(self):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind(('0.0.0.0', self.port))
                sock.settimeout(.3)
                while not self.stopping.is_set():
                    try:
                        packet, _remote = sock.recvfrom(512)
                    except socket.timeout:
                        continue
                    try:
                        fields = packet.decode('ascii').strip().split(',')
                        if len(fields) != 9 or fields[0] != self.expected_id:
                            continue
                        seq = int(fields[1]); ms = int(fields[2])
                        ax, ay, az, gx, gy, gz = map(float, fields[3:])
                        if not (0 <= seq < 2**32 and 0 <= ms < 2**32):
                            continue
                        if not all(math.isfinite(x) for x in (ax,ay,az,gx,gy,gz)):
                            continue
                    except (UnicodeError, ValueError):
                        continue

                    rebooted = False
                    if self.last_seq is not None:
                        delta_seq = (seq - self.last_seq) & 0xFFFFFFFF
                        if delta_seq == 0:
                            continue  # duplicate
                        if delta_seq >= 2**31:
                            # The device sequence has restarted at ~0 after reset,
                            # rather than a slightly out-of-order UDP datagram.
                            if (seq < 1000 and self.last_seq > 1000 and
                                self.last_seq < 0xFFFF0000):
                                rebooted = True
                            else:
                                continue
                    if rebooted:
                        self.filter = Madgwick(beta=.09)
                        self.last_ms = None
                        with self.lock:
                            self.data.epoch += 1
                            self.data.count = 0
                            self.data.missed = 0
                            self.data.error = ''
                    elif self.last_seq is not None:
                        delta_seq = (seq - self.last_seq) & 0xFFFFFFFF
                        if delta_seq > 1:
                            with self.lock:
                                self.data.missed += delta_seq - 1

                    if self.last_ms is None:
                        dt = .01
                    else:
                        dt = ((ms - self.last_ms) & 0xFFFFFFFF) / 1000.0
                        if not (.004 < dt < .080):
                            dt = .01
                    self.last_ms = ms
                    self.last_seq = seq
                    q = self.filter.update(gx, gy, gz, ax, ay, az, dt)
                    with self.lock:
                        self.data.q = q
                        self.data.count += 1
                        self.data.timestamp = time.monotonic()
                        self.data.error = ''
        except OSError as exc:
            with self.lock:
                self.data.error = str(exc)

def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def scale(v, s):
    return tuple(x*s for x in v)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def subtract(a, b):
    return tuple(x-y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1],
            a[2]*b[0]-a[0]*b[2],
            a[0]*b[1]-a[1]*b[0])


def unit(v):
    length = math.sqrt(dot(v, v))
    return scale(v, 1.0/length) if length > 1e-12 else (0.0, 0.0, 0.0)


def shade_color(rgb, brightness):
    # Material diffuse shading for Tk Canvas; no OpenGL dependency.
    return '#%02x%02x%02x' % tuple(
        max(0, min(255, round(c*brightness))) for c in rgb)


# Camera positions are expressed in the viewer's calibrated Z-up frame.
# Following the left-arm mounting convention at calibration: +X = forward,
# +Y = user's left, +Z = up. These names describe virtual viewpoints, not
# measured absolute compass directions (6-axis IMUs have unobservable yaw).
CAMERA_PRESETS = (
    ('Front (+X)',    0,   0),
    ('Back (-X)',   180,   0),
    ('Left (+Y)',    90,   0),
    ('Right (-Y)',  270,   0),
    ('Top (+Z)',      0,  90),
    ('Bottom (-Z)',   0, -90),
    ('ISO Front',    45,  30),
    ('ISO Back',    225,  30),
    ('ISO Side',    135,  30),
)


class Viewer:
    def __init__(self, root, upper, forearm, demo, upper_length=.35, forearm_length=.29, view_mode='human'):
        self.root = root
        self.upper = upper
        self.forearm = forearm
        self.demo = demo
        self.visual_mode = view_mode
        self.upper_length = upper_length
        self.forearm_length = forearm_length
        # Two modes: original straight-down quick zero, or a guided fit of
        # fixed IMU-to-bone directions plus per-session yaw reference.
        self.fit_upper = None
        self.fit_forearm = None
        self.mode = 'none'
        self.guided_win = None
        self.guided_step = 0
        self.guided_samples = []
        self.capture_buffer = None
        self.twist_baseline = None
        self.twist_peak_cm = 0.0
        self.validation_report = None
        self.last_twist_feedback = 0.0
        self.ref_upper = None
        self.ref_forearm = None
        self.cal_epoch_upper = None
        self.cal_epoch_forearm = None
        self.azimuth = math.radians(38)
        self.elevation = math.radians(27)
        self.camera_transition = None
        self.active_view = None
        self.zoom = 1.0
        self.drag = None
        self.t0 = time.monotonic()
        self.status_var = tk.StringVar(value='Press M for guided LEFT-arm calibration, or C for quick down-zero')
        root.title('Dual MPU6050 | 3D Arm | Madgwick 6-axis | USB / Wi-Fi UDP')
        root.geometry('1080x760')
        root.minsize(660, 510)
        bg = '#101722'
        self.canvas = tk.Canvas(root, bg=bg, highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)

        # Persistent on-canvas buttons; clearing Canvas draw items doesn't
        # delete these native Tk widgets. No extra packages or GPU required.
        self.camera_panel = tk.Frame(self.canvas, bg='#182333', bd=1,
                                     relief='solid', padx=7, pady=6)
        tk.Label(self.camera_panel, text='CAMERA  |  KEYS 1-9',
                 font=('DejaVu Sans', 9, 'bold'), bg='#182333',
                 fg='#d6e4f3').grid(row=0, column=0, columnspan=3, pady=(0, 5))
        self.view_buttons = []
        for i, (name, _az, _el) in enumerate(CAMERA_PRESETS):
            button = tk.Button(
                self.camera_panel, text=f'{i+1}  {name.split(" (")[0]}',
                width=11, font=('DejaVu Sans', 9),
                bg='#26354b', fg='#f1f6fb', activebackground='#45648b',
                activeforeground='white', relief='flat', bd=0,
                padx=2, pady=5, command=lambda idx=i: self.set_view(idx),
            )
            button.grid(row=1+i//3, column=i%3, padx=2, pady=2, sticky='ew')
            self.view_buttons.append(button)
        self.view_var = tk.StringVar(value='FREE ORBIT · drag mouse')
        tk.Label(self.camera_panel, textvariable=self.view_var,
                 font=('DejaVu Sans', 9), bg='#182333', fg='#a8bfd9'
                 ).grid(row=4, column=0, columnspan=3, pady=(6, 0))
        self.camera_panel.place(relx=1.0, x=-12, y=12, anchor='ne')

        bar = tk.Frame(root, bg='#182333')
        bar.pack(fill='x')
        tk.Button(bar, text='Quick zero [C]', command=self.calibrate).pack(side='left', padx=(10, 4), pady=8)
        tk.Button(bar, text='Guided LEFT arm [M]', command=self.open_guided).pack(side='left', padx=4, pady=8)
        self.mode_button = tk.Button(bar, text='', command=self.toggle_visual_mode)
        self.mode_button.pack(side='left', padx=4, pady=8)
        self.update_visual_mode_button()
        tk.Label(bar, textvariable=self.status_var, fg='#e6edf7', bg='#182333',
                 anchor='w').pack(side='left', padx=10, fill='x', expand=True)
        self.canvas.bind('<ButtonPress-1>', self.mouse_down)
        self.canvas.bind('<B1-Motion>', self.mouse_move)
        self.canvas.bind('<MouseWheel>', self.mouse_wheel)
        self.canvas.bind('<Button-4>', lambda e: self.change_zoom(1.10))
        self.canvas.bind('<Button-5>', lambda e: self.change_zoom(1/1.10))
        root.bind_all('<c>', lambda e: self.calibrate())
        root.bind_all('<C>', lambda e: self.calibrate())
        root.bind_all('<m>', lambda e: self.open_guided())
        root.bind_all('<M>', lambda e: self.open_guided())
        root.bind_all('<h>', lambda e: self.toggle_visual_mode())
        root.bind_all('<H>', lambda e: self.toggle_visual_mode())
        for i in range(9):
            root.bind_all(f'<KeyPress-{i+1}>',
                          lambda e, idx=i: self.set_view(idx))
            root.bind_all(f'<KP_{i+1}>',
                          lambda e, idx=i: self.set_view(idx))
        root.bind_all('<Escape>', lambda e: self.close())
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.canvas.after(33, self.render)

    def close(self):
        if self.upper: self.upper.stop()
        if self.forearm: self.forearm.stop()
        if self.guided_win is not None:
            self.guided_win.destroy()
            self.guided_win = None
        self.root.destroy()

    def update_visual_mode_button(self):
        self.mode_button.configure(text=('View: Human [H]' if self.visual_mode=='human'
                                         else 'View: Cylinders [H]'))

    def toggle_visual_mode(self):
        self.visual_mode = ('engineering' if self.visual_mode == 'human'
                            else 'human')
        self.update_visual_mode_button()

    def forearm_thumb_direction(self, q_current):
        """Estimate a neutral left-hand thumb direction from the forearm IMU.

        Anchors thumb +X in the DOWN reference pose. In guided mode this
        reference is transformed by the fitted session heading; in quick
        mode it follows the relative forearm quaternion. This is only a
        forearm-relative *visual* hand orientation, not wrist/palm tracking.
        """
        if self.mode=='guided' and self.fit_forearm and self.guided_samples:
            q_down = self.guided_samples[0][1]
            gamma = self.fit_forearm.heading_rad
            thumb_sensor = rotate(conjugate(q_down), rz((1.,0.,0.),-gamma))
            return rz(rotate(q_current, thumb_sensor),gamma)
        if self.mode=='quick' and self.ref_forearm:
            delta = multiply(q_current,conjugate(self.ref_forearm))
            return rotate(delta,(1.,0.,0.))
        return (1.,0.,0.)

    def set_view(self, index):
        """Ease camera to one of nine views; never modify IMU quaternions."""
        if not 0 <= index < len(CAMERA_PRESETS):
            return
        self.update_camera_transition()
        name, az_deg, el_deg = CAMERA_PRESETS[index]
        target_az = math.radians(az_deg)
        # Take the shortest arc around Z, even across 0/360 degrees.
        delta_az = (target_az-self.azimuth+math.pi) % (2*math.pi)-math.pi
        self.camera_transition = (time.monotonic(), 0.45,
                                  self.azimuth, self.elevation,
                                  self.azimuth+delta_az, math.radians(el_deg))
        self.active_view = index
        self.view_var.set(f'{name} · {az_deg}° / {el_deg:+d}°')
        self.update_view_buttons()

    def update_view_buttons(self):
        for i, button in enumerate(self.view_buttons):
            button.configure(bg='#486b98' if i == self.active_view else '#26354b')

    def update_camera_transition(self):
        if self.camera_transition is None:
            return
        started, duration, az0, el0, az1, el1 = self.camera_transition
        t = max(0.0, min(1.0, (time.monotonic()-started)/duration))
        eased = t*t*(3-2*t)  # smoothstep, ease in/out
        self.azimuth = az0+(az1-az0)*eased
        self.elevation = el0+(el1-el0)*eased
        if t >= 1.0:
            self.camera_transition = None

    def mouse_down(self, evt):
        self.update_camera_transition()
        self.camera_transition = None
        self.active_view = None
        self.view_var.set('FREE ORBIT · drag mouse')
        self.update_view_buttons()
        self.drag = (evt.x, evt.y)

    def mouse_move(self, evt):
        if self.drag is not None:
            dx, dy = evt.x-self.drag[0], evt.y-self.drag[1]
            self.azimuth += dx*.009
            self.elevation = max(math.radians(-80), min(math.radians(80),
                                                         self.elevation + dy*.009))
            self.drag = (evt.x, evt.y)

    def change_zoom(self, f):
        self.zoom = max(.5, min(2.5, self.zoom*f))

    def mouse_wheel(self, evt):
        self.change_zoom(1.10 if evt.delta > 0 else 1/1.10)

    def quats(self):
        if self.demo:
            t = time.monotonic()-self.t0
            yaw = axis_angle((0,0,1), .8*math.sin(t*.32))
            shoulder = multiply(yaw, multiply(axis_angle((0,1,0),
                             .5*math.sin(t*.85)), axis_angle((1,0,0),
                             .35*math.sin(t*.51))))
            elbow = multiply(shoulder, axis_angle((0,1,0),
                              .9 + .30*math.sin(t*1.13)))
            return Snapshot(shoulder, 100, time.monotonic()), Snapshot(elbow, 100, time.monotonic())
        return self.upper.snapshot(), self.forearm.snapshot()

    def calibrate(self):
        a, b = self.quats()
        if a.count < 20 or b.count < 20:
            self.status_var.set('No fresh samples yet: check connections / wait for gyro calibration')
            return
        if not self.demo and (time.monotonic()-a.timestamp > .8 or
                              time.monotonic()-b.timestamp > .8):
            self.status_var.set('Cannot calibrate: one or both IMUs have no recent data')
            return
        self.ref_upper, self.ref_forearm = a.q, b.q
        self.cal_epoch_upper, self.cal_epoch_forearm = a.epoch, b.epoch
        self.fit_upper = self.fit_forearm = None
        self.mode = 'quick'
        self.twist_baseline = None
        self.capture_buffer = None
        self.guided_samples = []
        self.guided_step = 0
        self._guided_update_display('Quick zero replaced guided calibration. Restart at ARM DOWN if needed.')
        self.status_var.set('Quick down-zero active. Press M to run five-pose calibration')

    def _fresh(self, a, b):
        if a.count < 20 or b.count < 20:
            return False
        if self.demo:
            return False
        now = time.monotonic()
        return (now-a.timestamp < .35 and now-b.timestamp < .35 and
                not a.error and not b.error)

    def _guided_close(self):
        self.capture_buffer = None
        if self.guided_win is not None:
            win = self.guided_win
            self.guided_win = None
            win.destroy()

    def open_guided(self):
        if self.demo:
            self.status_var.set('Guided poses require two live IMUs, not animated demo data')
            return
        if self.guided_win is not None:
            self.guided_win.lift()
            return
        win = tk.Toplevel(self.root)
        self.guided_win = win
        win.title('LEFT-arm guided calibration — 5 poses')
        win.transient(self.root)
        win.geometry('570x410')
        win.minsize(510, 370)
        win.configure(bg='#182333')
        self.guide_pose_var = tk.StringVar()
        self.guide_instruction_var = tk.StringVar()
        self.guide_palm_var = tk.StringVar()
        self.guide_status_var = tk.StringVar()
        tk.Label(win, text='LEFT ARM — +X FORWARD · +Y DOWN AT START',
                 bg='#182333',fg='#b9d7f4',font=('DejaVu Sans',12,'bold')).pack(pady=(15,12))
        tk.Label(win,textvariable=self.guide_pose_var,bg='#182333',fg='white',
                 font=('DejaVu Sans',17,'bold')).pack(pady=4)
        tk.Label(win,textvariable=self.guide_instruction_var,bg='#182333',fg='#f0f6ff',
                 wraplength=520,justify='center',font=('DejaVu Sans',11)).pack(pady=8)
        tk.Label(win,textvariable=self.guide_palm_var,bg='#182333',fg='#85deb8',
                 wraplength=520,justify='center',font=('DejaVu Sans',11)).pack(pady=5)
        tk.Label(win,text='Hold the pose still for ~2 s before Capture; then keep still during capture.',
                 bg='#182333',fg='#99aac1',wraplength=520).pack(pady=(9,6))
        tk.Label(win,textvariable=self.guide_status_var,bg='#182333',fg='#e5e8f3',
                 wraplength=520,justify='center',font=('DejaVu Sans',10)).pack(pady=4)
        buttons=tk.Frame(win,bg='#182333'); buttons.pack(pady=14)
        self.capture_button=tk.Button(buttons,text='Capture pose [Space]',command=self.capture_pose)
        self.capture_button.pack(side='left',padx=5)
        tk.Button(buttons,text='Restart',command=self.restart_guided).pack(side='left',padx=5)
        self.twist_button=tk.Button(buttons,text='Start twist check',command=self.start_twist_test)
        self.twist_button.pack(side='left',padx=5)
        tk.Button(buttons,text='Close',command=self._guided_close).pack(side='left',padx=5)
        # Space is bound to this pop-up, not the entire camera viewer.
        win.bind('<space>',lambda e: self.capture_pose())
        win.protocol('WM_DELETE_WINDOW',self._guided_close)
        self._guided_update_display()
        win.lift()
        win.focus_set()

    def restart_guided(self):
        self.capture_buffer = None
        self.guided_step = 0
        self.guided_samples = []
        self.validation_report = None
        self.twist_baseline = None
        self.twist_peak_cm = 0.0
        # Retain prior calibrated display until a new fit is complete.
        self._guided_update_display('Restarted. Begin with your LEFT arm straight down.')

    def _guided_update_display(self, message=''):
        if self.guided_win is None:
            return
        if self.guided_step < len(POSES):
            pose=POSES[self.guided_step]
            self.guide_pose_var.set(pose.title)
            self.guide_instruction_var.set(pose.instruction)
            self.guide_palm_var.set('PALM: '+pose.palm)
            self.capture_button.configure(state='normal' if self.capture_buffer is None else 'disabled')
        else:
            self.guide_pose_var.set('GUIDED CALIBRATION COMPLETE')
            self.guide_instruction_var.set('Keep upper arm down and forearm forward for twist check.')
            self.guide_palm_var.set('Rotate palm up/down without moving elbow or wrist in space.')
            self.capture_button.configure(state='disabled')
        self.twist_button.configure(state='normal' if self.guided_step>=5 and
                                    self.mode=='guided' else 'disabled')
        if message:
            self.guide_status_var.set(message)

    def capture_pose(self):
        if self.guided_win is None or self.guided_step>=len(POSES) or self.capture_buffer is not None:
            return
        a,b=self.quats()
        if not self._fresh(a,b):
            self._guided_update_display('Both UDP/USB feeds must be FRESH before capture.')
            return
        self.capture_buffer={
            'started':time.monotonic(), 'upper':[], 'forearm':[],
            'counts':(a.count,b.count),'epochs':(a.epoch,b.epoch),
        }
        self.capture_button.configure(state='disabled')
        self.guide_status_var.set('Capturing 1.4 seconds: keep arm AND palm stationary...')
        self.root.after(35,self._capture_tick)

    def _capture_tick(self):
        capture=self.capture_buffer
        if capture is None or self.guided_win is None:
            return
        a,b=self.quats()
        if not self._fresh(a,b) or (a.epoch,b.epoch)!=capture['epochs']:
            self.capture_buffer=None
            self._guided_update_display('Capture rejected: stale feed or tracker reboot. Retry pose.')
            return
        counts=(a.count,b.count)
        if counts != capture['counts']:
            if counts[0] > capture['counts'][0] and counts[1] > capture['counts'][1]:
                capture['upper'].append(a.q)
                capture['forearm'].append(b.q)
            capture['counts']=counts
        elapsed=time.monotonic()-capture['started']
        if elapsed < 1.4:
            self.guide_status_var.set(f'Capturing — {1.4-elapsed:.1f} s remaining')
            self.root.after(35,self._capture_tick)
            return
        self.capture_buffer=None
        if min(len(capture['upper']),len(capture['forearm']))<15:
            self._guided_update_display('Too few fresh paired samples. Hold still and retry.')
            return
        q1=qaverage(capture['upper']);q2=qaverage(capture['forearm'])
        peak1=max(qangle_deg(q,q1) for q in capture['upper'])
        peak2=max(qangle_deg(q,q2) for q in capture['forearm'])
        if max(peak1,peak2)>4.0:
            self._guided_update_display(
                f'Movement detected (max {peak1:.1f}° upper, {peak2:.1f}° forearm). Retry after settling.')
            return
        self.guided_samples.append((q1,q2,capture['epochs']))
        self.guided_step+=1
        if self.guided_step==4:
            self._fit_guided()
        elif self.guided_step==5:
            self._validate_guided()
        else:
            self._guided_update_display(f'Pose captured (max motion {max(peak1,peak2):.1f}°). Next pose.')

    def _fit_guided(self):
        assert len(self.guided_samples)>=4
        if any(item[2]!=self.guided_samples[0][2] for item in self.guided_samples):
            self.guided_step=0;self.guided_samples=[]
            self._guided_update_display('Tracker rebooted during calibration. Start all poses again.')
            return
        qu=[s[0] for s in self.guided_samples[:4]]
        qf=[s[1] for s in self.guided_samples[:4]]
        try:
            fu=fit_sensor(qu,[p.upper_direction for p in POSES[:4]])
            ff=fit_sensor(qf,[p.forearm_direction for p in POSES[:4]])
        except ValueError as exc:
            self.guided_step=0;self.guided_samples=[]
            self._guided_update_display(f'Fit failed: {exc}. Restart at ARM DOWN.')
            return
        if max(fu.rms_error_deg,ff.rms_error_deg)>15.0:
            self.guided_step=0;self.guided_samples=[]
            self._guided_update_display(
                f'Fit inconsistent: upper RMS {fu.rms_error_deg:.1f}°, '
                f'forearm RMS {ff.rms_error_deg:.1f}°. Restart; check arm/palm poses.')
            return
        self.fit_upper=fu;self.fit_forearm=ff
        self.mode='guided'
        self.ref_upper=self.ref_forearm=None
        self.cal_epoch_upper,self.cal_epoch_forearm=self.guided_samples[0][2]
        self.twist_baseline=None
        message=(f'Preliminary fit (4/5): upper RMS {fu.rms_error_deg:.1f}°, '
                 f'forearm RMS {ff.rms_error_deg:.1f}°. '
                 'Capture pose 5 (elbow 90°) to CHECK and FINALIZE the five-pose fit.')
        self.status_var.set(message)
        self._guided_update_display(message)

    def _validate_guided(self):
        """Hold out pose 5 for independent validation, then refit using all 5 poses.

        The original version ended the fit at pose 4; the final pose was only
        a check. Here it contributes to the final alignment *after* the check.
        """
        if self.mode!='guided' or len(self.guided_samples)!=5:
            self._guided_update_display('No preliminary guided fit available. Restart calibration.')
            return
        if any(item[2]!=self.guided_samples[0][2] for item in self.guided_samples):
            self.guided_step=0; self.guided_samples=[]
            self._guided_update_display('Tracker rebooted during calibration. Start all poses again.')
            return
        q_upper,q_forearm,_ = self.guided_samples[-1]

        # This is a genuinely held-out validation: the estimates below use
        # ONLY the first four positions.
        holdout=validate_bent_pose(self.fit_upper,self.fit_forearm,q_upper,q_forearm)
        if (max(holdout['upper_error_deg'],holdout['forearm_error_deg'])>30.0
                or abs(holdout['elbow_angle_deg']-90.0)>30.0):
            # Pose 5 was not captured as instructed; keep the provisional
            # four-pose fit and allow a new fifth measurement.
            self.guided_samples.pop()
            self.guided_step=4
            self._guided_update_display(
                f'Pose 5 did not match the expected elbow posture '
                f'(held-out elbow {holdout["elbow_angle_deg"]:.1f}°, '
                f'upper error {holdout["upper_error_deg"]:.1f}°, '
                f'forearm error {holdout["forearm_error_deg"]:.1f}°). '
                'Hold upper arm DOWN, forearm FORWARD, elbow about 90°, and retry.')
            return

        all_upper=[sample[0] for sample in self.guided_samples]
        all_forearm=[sample[1] for sample in self.guided_samples]
        try:
            final_upper=fit_sensor(all_upper,[p.upper_direction for p in POSES])
            final_forearm=fit_sensor(all_forearm,[p.forearm_direction for p in POSES])
        except ValueError as exc:
            self.guided_samples.pop(); self.guided_step=4
            self._guided_update_display(f'Five-pose fit failed: {exc}. Retry pose 5.')
            return
        if max(final_upper.rms_error_deg, final_forearm.rms_error_deg)>15.0:
            self.guided_samples.pop(); self.guided_step=4
            self._guided_update_display(
                f'Five-pose fit inconsistent: upper RMS {final_upper.rms_error_deg:.1f}°, '
                f'forearm RMS {final_forearm.rms_error_deg:.1f}°. '
                'Recheck the fifth posture and capture again.')
            return

        # Only replace the live alignments after the final five-pose fit succeeds.
        self.fit_upper=final_upper
        self.fit_forearm=final_forearm
        self.validation_report=holdout
        self.twist_baseline=None
        result=(f'Five-pose calibration complete (5/5 USED). '
                f'Final RMS: upper {final_upper.rms_error_deg:.1f}°, '
                f'forearm {final_forearm.rms_error_deg:.1f}°. '
                f'Held-out pre-refit check: elbow {holdout["elbow_angle_deg"]:.1f}° '
                f'(target 90°). Start the palm-twist check next.')
        self._guided_update_display(result)
        self.status_var.set(result)

    def start_twist_test(self):
        if self.mode!='guided' or self.guided_step<5 or self.guided_win is None:
            return
        a,b=self.quats()
        if not self._fresh(a,b):
            self._guided_update_display('Cannot start twist test: IMU feeds are stale.')
            return
        self.twist_baseline=(self.fit_upper.direction(a.q),self.fit_forearm.direction(b.q))
        self.twist_peak_cm=0.0
        self.last_twist_feedback=0.0
        self.guide_status_var.set('TWIST TEST: hold both bones fixed, rotate palm. Watch wrist drift.')

    def update_twist(self,d1,d2):
        if self.twist_baseline is None or self.mode!='guided':
            return
        bu,bf=self.twist_baseline
        current=add(scale(d1,self.upper_length),scale(d2,self.forearm_length))
        initial=add(scale(bu,self.upper_length),scale(bf,self.forearm_length))
        cm=100*vecnorm(subtract(current,initial))
        angle=direction_error_deg(d2,bf)
        self.twist_peak_cm=max(self.twist_peak_cm,cm)
        if self.guided_win is not None and time.monotonic()-self.last_twist_feedback>.15:
            self.guide_status_var.set(
                f'Palm twist: forearm axis deviation {angle:.1f}°; wrist shift '
                f'{cm:.1f} cm (peak {self.twist_peak_cm:.1f} cm). '
                'Ideal: near zero if the bones stay still.')
            self.last_twist_feedback=time.monotonic()

    def project(self, p, w, h):
        # Z-up world -> rotatable orthographic 2D projection
        az, el = self.azimuth, self.elevation
        rel = (p[0], p[1], p[2]+.31)
        right = (-math.sin(az), math.cos(az), 0)
        up = (-math.sin(el)*math.cos(az), -math.sin(el)*math.sin(az), math.cos(el))
        s = min(w*.50, h*.90)*self.zoom
        return (w*.51 + s*dot(rel,right), h*.51 - s*dot(rel,up))

    def camera_direction(self):
        # World-space unit vector pointing from the model toward the camera.
        az, el = self.azimuth, self.elevation
        return (math.cos(el)*math.cos(az),
                math.cos(el)*math.sin(az), math.sin(el))

    def cylinder_faces(self, a, b, radius, rgb, sides=16):
        """Make camera-visible polygon faces for a capped 3D cylinder.

        Each entry is (depth, [vertices...], color). Render farther faces
        first (painter's algorithm). All geometry is in world coordinates.
        """
        direction = subtract(b, a)
        length = math.sqrt(dot(direction, direction))
        if length < 1e-8:
            return []
        axis = scale(direction, 1.0/length)
        # Pick a reference away from the axis so vertical arms remain stable.
        ref = (1.0, 0.0, 0.0) if abs(axis[2]) > .85 else (0.0, 0.0, 1.0)
        u = unit(cross(axis, ref))
        v = cross(axis, u)
        rings = [[], []]
        radial = []
        for i in range(sides):
            t = 2*math.pi*i/sides
            r = add(scale(u, math.cos(t)), scale(v, math.sin(t)))
            radial.append(r)
            rings[0].append(add(a, scale(r, radius)))
            rings[1].append(add(b, scale(r, radius)))

        eye = self.camera_direction()
        light = unit((-.35, -.55, 1.0))
        faces = []

        def add_face(vertices, normal):
            # Back-face culling: only draw surfaces facing the viewer.
            if dot(normal, eye) <= .00001:
                return
            brightness = .48 + .43*max(0.0, dot(normal, light)) + .10*max(0.0, dot(normal, eye))
            midpoint = tuple(sum(vertex[k] for vertex in vertices)/len(vertices) for k in range(3))
            faces.append((dot(midpoint, eye), vertices, shade_color(rgb, brightness)))

        for i in range(sides):
            j = (i+1) % sides
            normal = unit(add(radial[i], radial[j]))
            add_face([rings[0][i], rings[0][j], rings[1][j], rings[1][i]], normal)
        # End caps can become visible as the arm moves toward the camera.
        add_face(list(reversed(rings[0])), scale(axis, -1))
        add_face(rings[1], axis)
        return faces

    def draw_cylinders(self, segments):
        """Draw projected 3D meshes, retaining the existing Tkinter viewer."""
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        faces = []
        for a, b, radius, color in segments:
            faces.extend(self.cylinder_faces(a, b, radius, color))
        for _depth, vertices, color in sorted(faces, key=lambda f: f[0]):
            points = []
            for p in vertices:
                x, y = self.project(p, w, h)
                points.extend((x, y))
            self.canvas.create_polygon(*points, fill=color, outline=color)

    def draw_human_arm(self, shoulder, elbow, wrist, thumb_direction):
        """Render shaded articulated skin surfaces with the existing camera.

        Uses the two estimated bone vectors and a neutral forearm-attached
        left hand; this is a *procedural* limb, not a scanned/skinned GLB.
        """
        polygons=build_human_arm(shoulder,elbow,wrist,thumb_direction,
                                 self.upper_length,self.forearm_length)
        eye=self.camera_direction()
        light=unit((-.40,-.60,1.0))
        faces=[]
        for vertices,color in polygons:
            if len(vertices)<3:
                continue
            normal=cross(subtract(vertices[1],vertices[0]),
                         subtract(vertices[2],vertices[0]))
            nn=math.sqrt(dot(normal,normal))
            if nn<1e-10: continue
            normal=scale(normal,1.0/nn)
            facing=dot(normal,eye)
            if facing<-.02: continue
            # Warm diffuse shading; two soft lights keep the underarm visible.
            diffuse=max(0.,dot(normal,light))
            fill=shade_color(color,.56+.34*diffuse+.10*max(0.,facing))
            midpoint=tuple(sum(v[k] for v in vertices)/len(vertices) for k in range(3))
            faces.append((dot(midpoint,eye),vertices,fill))
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        for _depth,vertices,color in sorted(faces,key=lambda f:f[0]):
            xy=[]
            for p in vertices:
                x,y=self.project(p,w,h)
                xy.extend((x,y))
            self.canvas.create_polygon(*xy,fill=color,outline=color)

    def line(self, a, b, color, width=2, dash=None):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        x1,y1 = self.project(a,w,h)
        x2,y2 = self.project(b,w,h)
        self.canvas.create_line(x1,y1,x2,y2,fill=color,width=width,
                                capstyle='round', dash=dash)

    def joint(self, pos, color, radius=7):
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        x,y=self.project(pos,w,h)
        self.canvas.create_oval(x-radius,y-radius,x+radius,y+radius,
                                fill=color,outline='#e8f1ff',width=1.5)

    def label3d(self, pos, text, color='#e8f1ff'):
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        x,y=self.project(pos,w,h)
        self.canvas.create_text(x+10,y-10,text=text,anchor='w',fill=color,
                                font=('DejaVu Sans',11,'bold'))

    def render(self):
        self.update_camera_transition()
        c=self.canvas
        c.delete('all')
        w,h=c.winfo_width(),c.winfo_height()
        if w<20 or h<20:
            c.after(33,self.render)
            return
        # Ground plane: visual reference only; not a constraint on the wrist.
        for i in range(-4,5):
            x=i*.14
            self.line((x,-.56,-.85),(x,.56,-.85),'#263343',1)
            self.line((-.56,x,-.85),(.56,x,-.85),'#263343',1)
        self.line((0,0,0),(.5,0,0),'#eb6b6b',2)
        self.line((0,0,0),(0,.5,0),'#52d58f',2)
        self.line((0,0,0),(0,0,.5),'#67a9ff',2)
        for p,lab in [((.53,0,0),'X'),((0,.53,0),'Y'),((0,0,.53),'Z')]:
            self.label3d(p,lab,'#8fa7c2')

        a,b=self.quats()
        if (not self.demo and self.mode != 'none' and
            (a.epoch != self.cal_epoch_upper or b.epoch != self.cal_epoch_forearm)):
            self.ref_upper = self.ref_forearm = None
            self.fit_upper = self.fit_forearm = None
            self.mode = 'none'
            self.twist_baseline = None
            self.capture_buffer = None
            self.guided_step = 0
            self.guided_samples = []
            self.status_var.set('Tracker reboot detected. Run M (guided) or C (quick) again')
            self._guided_update_display('Tracker reboot detected: restart guided calibration.')
        if self.mode=='guided' and self.fit_upper and self.fit_forearm:
            d1=self.fit_upper.direction(a.q)
            d2=self.fit_forearm.direction(b.q)
        else:
            # Legacy quick down-zero, left unchanged for backward compatibility.
            q1 = multiply(a.q,conjugate(self.ref_upper)) if self.ref_upper else (1,0,0,0)
            q2 = multiply(b.q,conjugate(self.ref_forearm)) if self.ref_forearm else (1,0,0,0)
            d1 = rotate(q1,(0,0,-1))
            d2 = rotate(q2,(0,0,-1))
        shoulder=(0,0,0)
        elbow=scale(d1,self.upper_length)
        wrist=add(elbow,scale(d2,self.forearm_length))
        if self.twist_baseline is not None and self._fresh(a,b):
            self.update_twist(d1,d2)
        if self.visual_mode=='human':
            thumb=self.forearm_thumb_direction(b.q)
            self.draw_human_arm(shoulder,elbow,wrist,thumb)
            # Anatomical rendering keeps only a small shoulder marker.
            self.joint(shoulder,'#d9bcaa',4)
        else:
            self.draw_cylinders([
                (shoulder, elbow, .029, (76, 152, 245)),
                (elbow, wrist, .024, (53, 220, 175)),
            ])
            self.joint(shoulder,'#b9d6ff',8)
            self.joint(elbow,'#c9dae8',7)
            self.joint(wrist,'#87ffe4',6)
            for p,lab in [(shoulder,'SHOULDER'),(elbow,'ELBOW'),(wrist,'WRIST')]:
                self.label3d(p,lab)

        elbow_angle=math.degrees(math.acos(max(-1,min(1,dot(d1,d2)))))
        c.create_text(20,15,anchor='nw',fill='#f0f6ff',
                      text=('HUMAN LEFT ARM' if self.visual_mode=='human' else 'ENGINEERING ARM')+'  |  MADGWICK 6-AXIS',
                      font=('DejaVu Sans',15,'bold'))
        c.create_text(20,48,anchor='nw',fill='#b7c9df',
                      text=f"Elbow flexion (segment angle): {elbow_angle:5.1f}°",
                      font=('DejaVu Sans',12))
        if self.demo:
            status='DEMO MODE (simulated orientations)'
        else:
            now=time.monotonic()
            def status_for(s,port):
                if s.error:return f'{port}: ERROR {s.error[:52]}'
                if s.count==0:return f'{port}: connecting / gyro calibration...'
                age=now-s.timestamp
                return (f'{port}: {s.count} samples, lost {s.missed}, {age:.1f}s old'
                        + (' (STALE)' if age>.5 else ''))
            status=status_for(a,'UPPER')+'\n'+status_for(b,'FOREARM')
        c.create_text(20,80,anchor='nw',fill='#99aac1',text=status,
                      font=('DejaVu Sans',10),justify='left')
        if self.mode=='guided':
            c.create_text(20,117,anchor='nw',fill='#8ee6c2',
                          text=f'GUIDED FIT  |  upper RMS {self.fit_upper.rms_error_deg:.1f}° · forearm RMS {self.fit_forearm.rms_error_deg:.1f}°',
                          font=('DejaVu Sans',10))
        if self.mode=='none':
            c.create_text(w/2,h*.80,fill='#ffcc88',
                          text='Press M for 5-pose guided LEFT-arm calibration, or C for quick down-zero',
                          font=('DejaVu Sans',12,'bold'))
        c.create_text(18,h-14,anchor='sw',fill='#71869f',
                      text='Drag: orbit  |  Scroll: zoom  |  1–9: camera  |  H: human / engineering  |  M: guided  |  C: zero  |  Esc: quit',
                      font=('DejaVu Sans',10))
        c.after(33,self.render)


def main():
    ap=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--upper',help='Upper-arm USB serial port, e.g. /dev/ttyUSB0')
    ap.add_argument('--forearm',help='Forearm USB serial port, e.g. /dev/ttyUSB1')
    ap.add_argument('--udp',action='store_true',help='Receive wireless UDP IMU streams')
    ap.add_argument('--upper-udp-port',type=int,default=5001,help='UDP port for upper IMU (default: 5001)')
    ap.add_argument('--forearm-udp-port',type=int,default=5002,help='UDP port for forearm IMU (default: 5002)')
    ap.add_argument('--demo',action='store_true',help='Animate synthetic arm without hardware')
    ap.add_argument('--view-mode',choices=('human','engineering'),default='human',
                    help='Initial 3D rendering mode (default human)')
    ap.add_argument('--upper-length',type=float,default=.35,
                    help='Shoulder-to-elbow length in metres (default: 0.35)')
    ap.add_argument('--forearm-length',type=float,default=.29,
                    help='Elbow-to-wrist length in metres (default: 0.29)')
    args=ap.parse_args()
    if (not math.isfinite(args.upper_length) or not math.isfinite(args.forearm_length) or
        args.upper_length<=0 or args.forearm_length<=0):
        ap.error('Both arm lengths must be finite positive values in metres')
    if args.udp and args.demo:
        ap.error('--udp and --demo cannot be used together')
    if not args.demo and args.udp:
        if (not 1 <= args.upper_udp_port <= 65535 or
            not 1 <= args.forearm_udp_port <= 65535 or
            args.upper_udp_port == args.forearm_udp_port):
            ap.error('UDP ports must be distinct values between 1 and 65535')
    elif not args.demo:
        if not args.upper or not args.forearm or args.upper==args.forearm:
            ap.error('provide two DIFFERENT serial ports, or use --udp / --demo')
        if serial is None:
            ap.error('pyserial is missing: python -m pip install pyserial')
    if args.udp:
        upper = UdpSensorReader(args.upper_udp_port,'upper')
        forearm = UdpSensorReader(args.forearm_udp_port,'forearm')
    elif not args.demo:
        upper = SensorReader(args.upper,'upper')
        forearm = SensorReader(args.forearm,'forearm')
    else:
        upper = forearm = None
    if upper: upper.start()
    if forearm: forearm.start()
    root=tk.Tk()
    Viewer(root,upper,forearm,args.demo,
           upper_length=args.upper_length,forearm_length=args.forearm_length,
           view_mode=args.view_mode)
    root.mainloop()


if __name__=='__main__':
    main()
