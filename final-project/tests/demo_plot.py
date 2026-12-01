"""Position feedback display for the hardware demo."""
from collections import deque
import tkinter as tk


class DemoPlot:
    def __init__(self, root, events, start, cancel, duration, scrolling=False):
        self.root, self.events, self.cancel = root, events, cancel
        self.duration = duration
        self.scrolling = scrolling
        self.show_run = False
        self.rows = deque()
        self.status = tk.StringVar(value="Waiting for ball and fan telemetry…")
        root.title("Ball hover demo — live position")
        root.geometry("1050x700")
        root.minsize(650, 480)
        bar = tk.Frame(root)
        bar.pack(fill="x", padx=12, pady=8)
        self.start = tk.Button(bar, text="Start demo", state="disabled", command=start.set)
        self.start.pack(side="right")
        self.stop = tk.Button(bar, text="Stop fan", state="disabled", command=self.stop_fan)
        self.stop.pack(side="right")
        tk.Label(bar, textvariable=self.status, font=("Sans", 13), anchor="w").pack(side="left")
        self.note = tk.StringVar()
        tk.Label(root, textvariable=self.note, anchor="w").pack(fill="x", padx=12)
        self.canvas = tk.Canvas(root, bg="white", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _: self.draw())
        root.after(75, self.refresh)

    def stop_fan(self):
        self.cancel.set()
        self.stop.configure(state="disabled")

    def refresh(self):
        redraw = False
        while not self.events.empty():
            item = self.events.get()
            if len(item) == 2:
                mode, message = item
                if mode == "running":
                    self.rows.clear()
                    self.show_run = True
                    redraw = True
                self.note.set(message)
                if mode == "stage":
                    continue
                self.start.configure(state="normal" if mode == "idle" else "disabled")
                self.stop.configure(state="normal" if mode == "running" else "disabled")
            else:
                t, target, distance, raw, _, request, rpm, duty, _ = item[:9]
                ball = f"{distance:.1f} cm" if distance is not None else "out of range"
                status = f"Measured {ball}    ADC {raw}    Fan {rpm} RPM"
                if target is not None:
                    status = f"{t:.1f} s    Command {target:.1f} cm    {status}    PWM {duty / 10:.0f}%"
                    if len(item) == 10:
                        status += f"    Height gain {item[9]:.2f}×"
                self.status.set(status)
                if target is not None or not self.show_run:
                    self.rows.append(item)
                    redraw = True
        if redraw:
            self.draw()
        self.root.after(75, self.refresh)

    def draw(self):
        c = self.canvas
        left, right, top, bottom = 65, c.winfo_width() - 24, 36, c.winfo_height() - 43
        if right <= left or bottom <= top:
            return
        c.delete("all")
        c.create_text(left, 15, text="Distance below sensor face (cm)", anchor="w")
        c.create_text(right - 125, 15, text="— Measured ball", fill="#a6400b", anchor="e")
        c.create_text(right, 15, text="-- Position command", fill="#19568a", anchor="e")
        end = self.duration
        if (self.scrolling or not self.show_run) and self.rows:
            end = max(end, self.rows[-1][0])
        start = end - self.duration
        while self.rows and self.rows[0][0] < start:
            self.rows.popleft()

        distance_bottom = top + (bottom - top) * 0.57
        rpm_top = distance_bottom + 45
        def y(distance):
            return top + (distance - 12.5) / 62.5 * (distance_bottom - top)
        def rpm_y(rpm):
            return bottom - rpm / 6800 * (bottom - rpm_top)

        for distance in (17.5, 30, 40, 50, 60, 70):
            c.create_line(left, y(distance), right, y(distance), fill="#dbe1e6")
            c.create_text(left - 7, y(distance), text=str(distance), anchor="e")
        c.create_text(left, rpm_top - 20, text="Fan speed (RPM)", anchor="w")
        c.create_text(right - 125, rpm_top - 20, text="— Tachometer", fill="#a6400b", anchor="e")
        c.create_text(right, rpm_top - 20, text="-- Requested RPM", fill="#19568a", anchor="e")
        for speed in (0, 2000, 4000, 6000):
            c.create_line(left, rpm_y(speed), right, rpm_y(speed), fill="#dbe1e6")
            c.create_text(left - 7, rpm_y(speed), text=str(speed), anchor="e")
        for tick in range(0, int(self.duration) + 1, 5):
            x = left + (right - left) * tick / self.duration
            c.create_text(x, bottom + 12, text=f"{start + tick:.0f}")
        c.create_text((left + right) / 2, bottom + 32, text="Elapsed time (s)")
        target_points, measured = [], []
        rpm_request, tach = [], []
        for row in self.rows:
            t, target, distance = row[:3]
            x = left + (t - start) / self.duration * (right - left)
            rpm_request.append((x, rpm_y(row[5])))
            tach.append((x, rpm_y(row[6])))
            if target is not None:
                if target_points and target_points[-1][1] != y(target):
                    target_points.append((x, target_points[-1][1]))
                target_points.append((x, y(target)))
            if distance is not None:
                measured.append((x, y(distance)))
            elif measured:
                if len(measured) > 1:
                    c.create_line(measured, fill="#a6400b", width=2)
                measured = []
        if len(measured) > 1:
            c.create_line(measured, fill="#a6400b", width=2)
        if len(target_points) > 1:
            c.create_line(target_points, fill="#19568a", width=2, dash=(6, 4))
        if len(tach) > 1:
            c.create_line(tach, fill="#a6400b", width=2)
            c.create_line(rpm_request, fill="#19568a", width=2, dash=(6, 4))
