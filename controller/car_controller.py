# controller/car_controller.py — custom dashboard: controls the car over the shared WiFi, auto-detects its IP.
"""Human Following Robot - custom controller dashboard.

Clean user-facing layout: logo header, Connected status, camera,
Follow me, Phone snapshots, 8-direction pad, Speed, Event log.
Auto-detects the car (AP 192.168.4.1, car.local, subnet scan).
"""
import concurrent.futures, io, os, socket, sys, threading, tkinter as tk
import requests
from PIL import Image, ImageTk

CAR = None
BG, CARD, LINE, TXT, MUT, ACC, RED = "#0d1117", "#161c24", "#26313f", "#e8eef4", "#8fa3b5", "#40c4ff", "#e82127"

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

def asset(name):
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, name)

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Human Following Robot")
        self.geometry("1080x700"); self.minsize(900, 620)
        self.configure(bg=BG)
        try: self.iconbitmap(asset("logo.ico"))
        except Exception: pass
        self.speed = tk.IntVar(value=150)
        self.follow = tk.BooleanVar(); self.snaps = tk.BooleanVar()

        head = tk.Frame(self, bg=BG); head.pack(fill="x", padx=22, pady=(16, 8))
        try:
            logo = Image.open(asset("logo.png")).resize((44, 44))
            self._logo = ImageTk.PhotoImage(logo)
            tk.Label(head, image=self._logo, bg=BG).pack(side="left")
        except Exception: pass
        tk.Label(head, text="Human Following Robot", fg=TXT, bg=BG,
                 font=("Segoe UI", 19, "bold")).pack(side="left", padx=12)
        self.status = tk.Label(head, text="●  Not connected", fg=MUT, bg=BG,
                               font=("Segoe UI", 11, "bold"))
        self.status.pack(side="right", padx=(12, 0))
        tk.Button(head, text="Connect", command=self.connect_manual, relief="flat",
                  bg=RED, fg="white", activebackground="#c1171f",
                  font=("Segoe UI", 11, "bold"), cursor="hand2",
                  padx=16, pady=4).pack(side="right")
        self.ip = tk.Entry(head, width=16, bg=CARD, fg=TXT, insertbackground=TXT,
                           relief="flat", font=("Segoe UI", 11),
                           highlightbackground=LINE, highlightthickness=1)
        self.ip.insert(0, "192.168.4.1")
        self.ip.pack(side="right", padx=(0, 8), ipady=5)
        tk.Label(head, text="Car IP", fg=MUT, bg=BG,
                 font=("Segoe UI", 11, "bold")).pack(side="right", padx=(0, 6))

        body = tk.Frame(self, bg=BG); body.pack(fill="both", expand=True, padx=22, pady=8)
        left = tk.Frame(body, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        left.pack(side="left", fill="both", expand=True)
        self.cam = tk.Label(left, text="Camera feed will appear here", fg=MUT, bg="#0a0e13",
                            font=("Segoe UI", 12))
        self.cam.pack(fill="both", expand=True, padx=10, pady=10)
        row = tk.Frame(left, bg=CARD); row.pack(pady=(0, 12))
        for text, var, name in [("Follow me", self.follow, "follow"),
                                ("Phone snapshots", self.snaps, "snapshots")]:
            tk.Checkbutton(row, text=text, variable=var,
                           command=lambda n=name, v=var: self.toggle(n, v),
                           bg=CARD, fg=TXT, selectcolor=BG, activebackground=CARD,
                           activeforeground=TXT, font=("Segoe UI", 11)).pack(side="left", padx=16)

        right = tk.Frame(body, bg=BG, width=300); right.pack(side="right", fill="y", padx=(16, 0))
        right.pack_propagate(False)
        pad_card = tk.Frame(right, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        pad_card.pack(fill="x")
        tk.Label(pad_card, text="Drive", fg=TXT, bg=CARD,
                 font=("Segoe UI", 12, "bold")).pack(anchor="w", padx=14, pady=(10, 4))
        pad = tk.Frame(pad_card, bg=CARD); pad.pack(pady=(0, 12))
        rows = [[("G", "↖"), ("F", "↑"), ("H", "↗")],
                [("L", "←"), ("S", "■"), ("R", "→")],
                [("Q", "↙"), ("B", "↓"), ("E", "↘")]]
        for r, cmds in enumerate(rows):
            for c, (cmd, label) in enumerate(cmds):
                b = tk.Button(pad, text=label, width=5, height=2, relief="flat",
                              font=("Segoe UI", 15), bg="#1d2632", fg=TXT,
                              activebackground=ACC, activeforeground="#04121c",
                              cursor="hand2")
                b.grid(row=r, column=c, padx=4, pady=4)
                b.bind("<ButtonPress>", lambda e, d=cmd: self.drive(d))
                b.bind("<ButtonRelease>", lambda e: self.drive("S"))
        tk.Label(pad_card, text="Speed", fg=MUT, bg=CARD,
                 font=("Segoe UI", 10, "bold")).pack(anchor="w", padx=14)
        tk.Scale(pad_card, from_=100, to=255, orient="horizontal", variable=self.speed,
                 bg=CARD, fg=TXT, troughcolor="#1d2632", highlightthickness=0,
                 length=250).pack(padx=14, pady=(0, 12))

        log_card = tk.Frame(right, bg=CARD, highlightbackground=LINE, highlightthickness=1)
        log_card.pack(fill="both", expand=True, pady=(16, 0))
        tk.Label(log_card, text="Event log", fg=TXT, bg=CARD,
                 font=("Segoe UI", 12, "bold")).pack(anchor="w", padx=14, pady=(10, 4))
        self.log = tk.Listbox(log_card, bg="#0a0e13", fg="#cfe3f5", relief="flat",
                              font=("Segoe UI", 10), highlightthickness=0)
        self.log.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        self._keys = {"w": "F", "x": "B", "a": "L", "d": "R",
                      "q": "G", "e": "H", "z": "Q", "c": "E", "s": "S"}
        self._held = None
        self.bind("<KeyPress>", self._key_down)
        self.bind("<KeyRelease>", self._key_up)
        self.focus_set()
        self.after(1500, self.poll)

    def connect_manual(self):
        ip = self.ip.get().strip()
        if not ip:
            self.status.config(text="●  Enter the car IP first", fg=RED)
            return
        self.status.config(text=f"●  Connecting to {ip}…", fg=MUT)
        threading.Thread(target=self.connect, args=(ip,), daemon=True).start()

    def connect(self, ip):
        global CAR
        if _car_at(ip):
            CAR = f"http://{ip}"
            self.status.config(text=f"●  Connected — {ip}", fg="#3ddc84")
            threading.Thread(target=self.stream, daemon=True).start()
        else:
            self.status.config(text="●  Car not found — same WiFi?", fg=RED)

    def stream(self):
        try:
            r = requests.get(f"{CAR}:82/stream", stream=True, timeout=10)
            buf = b""
            for chunk in r.iter_content(8192):
                buf += chunk
                a, b = buf.find(b"\xff\xd8"), buf.find(b"\xff\xd9")
                if a != -1 and b > a:
                    jpg, buf = buf[a:b + 2], buf[b + 2:]
                    img = Image.open(io.BytesIO(jpg))
                    w = max(self.cam.winfo_width(), 320)
                    img = img.resize((w, int(w * img.height / img.width)))
                    photo = ImageTk.PhotoImage(img)
                    self.cam.config(image=photo, text=""); self.cam.image = photo
        except Exception:
            pass

    def _key_down(self, event):
        if self.focus_get() is self.ip:
            return
        cmd = self._keys.get(event.keysym.lower())
        if cmd and cmd != self._held:
            self._held = cmd
            self.drive(cmd)

    def _key_up(self, event):
        cmd = self._keys.get(event.keysym.lower())
        if cmd and cmd == self._held:
            self._held = None
            self.drive("S")

    def drive(self, cmd):
        if CAR:
            threading.Thread(target=lambda: requests.get(
                f"{CAR}/cmd", params={"d": cmd, "s": self.speed.get(), "src": "ui"},
                timeout=0.5), daemon=True).start()

    def toggle(self, name, var):
        if CAR:
            threading.Thread(target=lambda: requests.get(
                f"{CAR}/{name}", params={"on": int(var.get())}, timeout=1),
                daemon=True).start()

    def poll(self):
        if CAR:
            try:
                st = requests.get(f"{CAR}/status", timeout=1).json()
                self.follow.set(st.get("follow", False))
                self.snaps.set(st.get("snapshots", False))
                self.log.delete(0, "end")
                for e in st.get("events", []):
                    self.log.insert("end", str(e))
                self.log.see("end")
            except Exception:
                pass
        self.after(1500, self.poll)

if __name__ == "__main__":
    App().mainloop()
