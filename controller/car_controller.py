# controller/car_controller.py — custom dashboard: controls the car over the shared WiFi, auto-detects its IP.
"""Human Following Robot - custom controller dashboard.

Clean user-facing layout (Ahmad, 24-25 Dec 2026): title, Connected,
camera, Follow me, Phone snapshots, 8-direction pad, Speed, Event log.
No sensor readings, no technical clutter. Auto-detects the car on the
same router/hotspot (car.local, then subnet scan), AP fallback.
Build the .exe on Windows:  py -m pip install pyinstaller requests pillow
                            py -m PyInstaller --onefile --windowed car_controller.py
"""
import concurrent.futures, io, socket, threading, tkinter as tk
import requests
try:
    from PIL import Image, ImageTk
except ImportError:
    Image = ImageTk = None

CAR = None

def _car_at(ip):
    try:
        r = requests.get(f"http://{ip}/status", timeout=0.6)
        return r.ok and '"fw"' in r.text
    except requests.RequestException:
        return False

def discover():
    if _car_at("192.168.4.1"): return "192.168.4.1"
    try:
        ip = socket.gethostbyname("car.local")
        if _car_at(ip): return ip
    except OSError: pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80)); local = s.getsockname()[0]; s.close()
    except OSError: return None
    base = ".".join(local.split(".")[:3])
    ips = [f"{base}.{i}" for i in range(1, 255)]
    with concurrent.futures.ThreadPoolExecutor(64) as ex:
        for ip, ok in zip(ips, ex.map(_car_at, ips)):
            if ok: return ip
    return None

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Human Following Robot")
        self.geometry("980x640"); self.configure(bg="#101418")
        self.speed = tk.IntVar(value=150)
        self.follow = tk.BooleanVar(); self.snaps = tk.BooleanVar()
        self.status = tk.Label(self, text="Searching for car...", fg="#e8eef4",
                               bg="#101418", font=("Segoe UI", 13, "bold"))
        self.status.pack(pady=8)
        self.cam = tk.Label(self, text="Camera", fg="#8fa3b5", bg="#1a2129",
                            width=72, height=18)
        self.cam.pack()
        row = tk.Frame(self, bg="#101418"); row.pack(pady=6)
        tk.Checkbutton(row, text="Follow me", variable=self.follow,
                       command=lambda: self.toggle("follow", self.follow),
                       bg="#101418", fg="#e8eef4", selectcolor="#1a2129").pack(side="left", padx=12)
        tk.Checkbutton(row, text="Phone snapshots", variable=self.snaps,
                       command=lambda: self.toggle("snapshots", self.snaps),
                       bg="#101418", fg="#e8eef4", selectcolor="#1a2129").pack(side="left", padx=12)
        pad = tk.Frame(self, bg="#101418"); pad.pack()
        for r, cmds in enumerate([[("G","↖"),("F","↑"),("H","↗")],
                                  [("L","←"),("S","■"),("R","→")],
                                  [("Q","↙"),("B","↓"),("E","↘")]]):
            for c, (cmd, label) in enumerate(cmds):
                b = tk.Button(pad, text=label, width=6, height=2,
                              font=("Segoe UI", 14), bg="#1a2129", fg="#e8eef4")
                b.grid(row=r, column=c, padx=3, pady=3)
                b.bind("<ButtonPress>", lambda e, d=cmd: self.drive(d))
                b.bind("<ButtonRelease>", lambda e: self.drive("S"))
        tk.Label(self, text="Speed", fg="#e8eef4", bg="#101418").pack()
        tk.Scale(self, from_=100, to=255, orient="horizontal", variable=self.speed,
                 bg="#101418", fg="#e8eef4", length=320).pack()
        self.log = tk.Listbox(self, height=5, bg="#1a2129", fg="#cfe3f5")
        self.log.pack(fill="x", padx=16, pady=8)
        threading.Thread(target=self.connect, daemon=True).start()
        self.after(1500, self.poll)

    def connect(self):
        global CAR
        ip = discover()
        if ip:
            CAR = f"http://{ip}"
            self.status.config(text=f"Connected — {ip}")
            self.add_log("Connected to car")
            threading.Thread(target=self.stream, daemon=True).start()
        else:
            self.status.config(text="Car not found — same WiFi par ho?")

    def stream(self):
        if Image is None: return
        try:
            r = requests.get(f"{CAR}:82/stream", stream=True, timeout=10)
            buf = b""
            for chunk in r.iter_content(4096):
                buf += chunk
                a, b = buf.find(b"\xff\xd8"), buf.find(b"\xff\xd9")
                if a != -1 and b != -1 and b > a:
                    jpg, buf = buf[a:b+2], buf[b+2:]
                    img = Image.open(io.BytesIO(jpg)).resize((640, 400))
                    photo = ImageTk.PhotoImage(img)
                    self.cam.config(image=photo, text=""); self.cam.image = photo
        except Exception:
            pass

    def drive(self, cmd):
        if CAR:
            threading.Thread(target=lambda: requests.get(
                f"{CAR}/cmd", params={"d": cmd, "s": self.speed.get(),
                "src": "ui"}, timeout=0.5), daemon=True).start()

    def toggle(self, name, var):
        if CAR:
            requests.get(f"{CAR}/{name}", params={"on": int(var.get())}, timeout=1)

    def add_log(self, msg):
        self.log.insert("end", msg); self.log.see("end")

    def poll(self):
        if CAR:
            try:
                st = requests.get(f"{CAR}/status", timeout=1).json()
                self.follow.set(st.get("follow", False))
                self.snaps.set(st.get("snapshots", False))
                self.log.delete(0, "end")
                for e in st.get("events", []): self.add_log(str(e))
            except Exception: pass
        self.after(1500, self.poll)

if __name__ == "__main__":
    App().mainloop()
