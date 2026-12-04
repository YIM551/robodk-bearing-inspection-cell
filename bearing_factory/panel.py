"""Korean operator panel for the local bearing-factory simulation."""

from datetime import datetime
import ctypes
from ctypes import wintypes
from io import BytesIO
from math import isfinite
from pathlib import Path
from queue import Empty, Queue
import sys
from threading import Condition, Thread
import time
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageOps, ImageTk


class Cancelled(Exception):
    """An operator stopped the simulation at a checkpoint."""


class HeadlessControl:
    """Thread-safe cycle controls. Only named checkpoints consume manual steps."""

    def __init__(self, speed=1.0):
        self._condition = Condition()
        self.speed = speed
        self._manual = self._paused = self._stopped = False
        self._at_pause = self._at_step = self._at_retry = False
        self._step = self._approval = False
        self._stage = ""

    @property
    def speed(self):
        with self._condition:
            return self._speed

    @speed.setter
    def speed(self, value):
        value = float(value)
        if not isfinite(value) or value <= 0:
            raise ValueError("Simulation speed must be positive")
        with self._condition:
            self._speed = value

    def set_manual(self, value):
        with self._condition:
            self._manual = bool(value)
            self._condition.notify_all()

    def pause(self, value=True):
        with self._condition:
            self._paused = bool(value)
            self._condition.notify_all()

    def stop(self):
        with self._condition:
            self._stopped = True
            self._condition.notify_all()

    def step(self):
        with self._condition:
            if not self._at_step or self._paused or self._stopped:
                return False
            self._step = True
            self._condition.notify_all()
            return True

    def approve_retry(self):
        with self._condition:
            if not self._at_retry or self._paused or self._stopped:
                return False
            self._approval = True
            self._condition.notify_all()
            return True

    def state(self):
        with self._condition:
            return {"manual": self._manual, "paused": self._paused, "stopped": self._stopped,
                    "at_pause": self._at_pause, "at_step": self._at_step, "at_retry": self._at_retry,
                    "stage": self._stage}

    def _gate(self, *, stage=None, retry=False):
        with self._condition:
            self._stage = str(stage) if stage is not None else ""
            try:
                while True:
                    if self._stopped:
                        raise Cancelled("작업자가 시뮬레이션을 정지했습니다.")
                    self._at_pause = self._paused
                    self._at_step = stage is not None and self._manual and not self._step
                    self._at_retry = retry and self._manual and not self._approval
                    if not (self._at_pause or self._at_step or self._at_retry):
                        return
                    self._condition.wait()
            finally:
                self._at_pause = self._at_step = self._at_retry = False
                self._step = self._approval = False
                self._stage = ""

    def checkpoint(self, stage=None):
        self._gate(stage=stage)

    def wait_retry(self):
        """Allow the worker to issue its real local retry command after approval."""
        self._gate(retry=True)


BG, PAPER, INK, MUTED, LINE = "#eef2f5", "#ffffff", "#162d3a", "#506676", "#d3dde3"
NAVY, GREEN, AMBER, RED = "#173546", "#007762", "#926019", "#a2413d"
FONT = "Malgun Gothic"
RESULTS = {"OK": "양품", "SEAL_NG": "씰 누락", "VIB_NG": "진동 초과",
           "PENDING": "검사 중", "HOLD": "재검 대기"}
TITLES = (("arrived", "투입"), ("ok", "양품"), ("ng", "불량 격리"),
          ("hold", "재검 대기"), ("dispatched", "최종 출고"))

_panel_hwnd = None


def _tile_window(panel_handle, simulator_handle=None):
    """Position a window on the panel's monitor using its DPI and taskbar work area."""
    if sys.platform != "win32":
        return False
    user = ctypes.WinDLL("user32", use_last_error=True)

    class MonitorInfo(ctypes.Structure):
        _fields_ = [("size", wintypes.DWORD), ("monitor", wintypes.RECT),
                    ("work", wintypes.RECT), ("flags", wintypes.DWORD)]

    hwnd = wintypes.HWND
    user.GetAncestor.argtypes, user.GetAncestor.restype = [hwnd, wintypes.UINT], hwnd
    user.GetWindowDpiAwarenessContext.argtypes = [hwnd]
    user.GetWindowDpiAwarenessContext.restype = ctypes.c_void_p
    user.SetThreadDpiAwarenessContext.argtypes = [ctypes.c_void_p]
    user.SetThreadDpiAwarenessContext.restype = ctypes.c_void_p
    user.MonitorFromWindow.argtypes, user.MonitorFromWindow.restype = [hwnd, wintypes.DWORD], wintypes.HANDLE
    user.GetMonitorInfoW.argtypes = [wintypes.HANDLE, ctypes.POINTER(MonitorInfo)]
    user.GetDpiForWindow.argtypes, user.GetDpiForWindow.restype = [hwnd], wintypes.UINT
    user.IsWindow.argtypes = user.IsIconic.argtypes = user.IsZoomed.argtypes = [hwnd]
    user.ShowWindow.argtypes = [hwnd, ctypes.c_int]
    user.SetWindowPos.argtypes = [hwnd, hwnd, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                  ctypes.c_int, wintypes.UINT]
    panel = user.GetAncestor(panel_handle, 2)  # GA_ROOT
    target = simulator_handle or panel
    if not panel or not user.IsWindow(target):
        return False
    # Worker and Tk threads can have different DPI awareness. Match the caller's
    # coordinate space for both GetMonitorInfo and SetWindowPos, then restore it.
    previous = user.SetThreadDpiAwarenessContext(user.GetWindowDpiAwarenessContext(panel))
    try:
        info = MonitorInfo()
        info.size = ctypes.sizeof(info)
        monitor = user.MonitorFromWindow(panel, 2)  # MONITOR_DEFAULTTONEAREST
        if not monitor or not user.GetMonitorInfoW(monitor, ctypes.byref(info)):
            return False
        scale = (user.GetDpiForWindow(panel) or 96) / 96
        area = info.work
        width, height = area.right - area.left, area.bottom - area.top
        if width < 1750 * scale or height < 675 * scale:
            return False
        left_width = max(round(920 * scale), round(width * .475))
        gap = round(4 * scale)
        x, target_width = (area.left, left_width)
        if simulator_handle:
            x, target_width = area.left + left_width + gap, width - left_width - gap
        if user.IsZoomed(target) or user.IsIconic(target):
            user.ShowWindow(target, 9)  # SW_RESTORE
        return bool(user.SetWindowPos(target, None, x, area.top, target_width, height, 0x14))
    finally:
        if previous:
            user.SetThreadDpiAwarenessContext(previous)


def tile_simulator(r):
    """Place only this connected RoboDK window beside the active wide-screen HMI."""
    if _panel_hwnd is None:
        return False
    try:
        # A newly connected simulator can answer API calls before Qt exposes its window.
        for _ in range(8):
            response = str(r.Command("MainWindow_ID")).strip()
            if response.isdecimal():
                handle = int(response)
                return handle > 0 and _tile_window(_panel_hwnd, handle)
            time.sleep(.12)
    except (AttributeError, OSError, RuntimeError, TypeError, ValueError):
        return False
    return False


def label(parent, text, size=10, bold=False, *, bg=PAPER, fg=INK):
    return tk.Label(parent, text=text, bg=bg, fg=fg, anchor="w",
                    font=(FONT, size, "bold" if bold else "normal"), bd=0, highlightthickness=0)


class ImageBox:
    def __init__(self, parent, title, caption):
        frame = tk.Frame(parent, bg=PAPER, padx=12, pady=9)
        self.frame = frame
        frame.rowconfigure(1, weight=1)
        frame.columnconfigure(0, weight=1)
        self.title = label(frame, title, 11, True)
        self.title.grid(row=0, column=0, sticky="w", pady=(0, 7))
        self.view = tk.Canvas(frame, bg="#203744", bd=0, highlightthickness=0, height=145, width=120)
        self.view.grid(row=1, column=0, sticky="nsew")
        self.caption = label(frame, caption, 9, fg=MUTED)
        self.caption.grid(row=2, column=0, sticky="w", pady=(5, 0))
        self.image = self.photo = None
        self.view.bind("<Configure>", lambda event: self.draw())

    def set(self, source, caption):
        if source is None:
            self.image = None
        else:
            item = BytesIO(source) if isinstance(source, bytes) else source
            with Image.open(item) as raw:
                self.image = raw.convert("RGB")
        self.caption.configure(text=caption)
        self.draw()

    def draw(self):
        self.view.delete("all")
        width, height = self.view.winfo_width(), self.view.winfo_height()
        if width < 2 or height < 2:
            return
        if self.image is None:
            self.view.create_text(width / 2, height / 2, text="영상 대기", font=(FONT, 10),
                                  fill="#b8cbd5")
            return
        thumb = ImageOps.contain(self.image, (width, height), method=Image.Resampling.LANCZOS)
        self.photo = ImageTk.PhotoImage(thumb, master=self.view)
        self.view.create_image(width / 2, height / 2, image=self.photo)


class FactoryPanel:
    def __init__(self, root, worker, initial_overview=None):
        self.root, self.worker, self.overview = root, worker, initial_overview
        self.messages = Queue()
        self.control = self.thread = None
        self.closing = False
        self.product = ""
        self.last_note = None
        self.stage = "시작 대기"
        self.worker_status = "운전 중"
        root.title("베어링 공장 관제 · RoboDK 시뮬레이션")
        width = min(1170, root.winfo_screenwidth() - 40)
        height = min(805, root.winfo_screenheight() - 75)
        root.geometry(f"{width}x{height}")
        root.minsize(min(900, width), min(630, height))
        root.configure(bg=BG)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(2, weight=1)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self._style()
        self._header()
        body = tk.Frame(root, bg=BG)
        body.grid(row=2, column=0, sticky="nsew", padx=15, pady=(0, 13))
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)
        left = tk.Frame(body, bg=BG, width=315)
        left.grid(row=0, column=0, sticky="nsw", padx=(0, 10))
        left.grid_propagate(False)
        left.columnconfigure(0, weight=1)
        left.rowconfigure(1, weight=1)
        self._controls(left)
        self._products(left)
        right = tk.Frame(body, bg=BG)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=3)
        right.rowconfigure(2, weight=2)
        self._process(right)
        self._images(right)
        self._events(right)
        self._reset()
        self._poll()

    def _style(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure(".", font=(FONT, 10))
        style.configure("TNotebook", background=PAPER, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(15, 5), background=BG)
        style.map("TNotebook.Tab", background=[("selected", "#d8ece7")])
        style.configure("Treeview", rowheight=25, fieldbackground=PAPER, background=PAPER,
                        foreground=INK, borderwidth=0, font=(FONT, 9))
        style.configure("Treeview.Heading", background="#edf2f4", foreground=MUTED,
                        relief="flat", font=(FONT, 9, "bold"))
        style.configure("TProgressbar", troughcolor="#e3ecef", background=GREEN, borderwidth=0)
        style.configure("Start.TButton", foreground="white", background=GREEN, padding=(8, 7))
        style.map("Start.TButton", background=[("disabled", "#b8c8cb"), ("active", "#006854")])
        style.configure("TButton", padding=(5, 5))

    def _header(self):
        banner = tk.Frame(self.root, bg=NAVY, padx=20, pady=11)
        banner.grid(row=0, column=0, sticky="ew")
        label(banner, "베어링 공장 관제", 21, True, bg=NAVY, fg="white").pack(side="left")
        label(banner, "RoboDK 시뮬레이션", 11, bg=NAVY, fg="#b9cdd5").pack(side="left", padx=15)
        self.badge = label(banner, "대기", 11, True, bg=NAVY, fg="#9de1cf")
        self.badge.pack(side="right")
        totals = tk.Frame(self.root, bg=BG)
        totals.grid(row=1, column=0, sticky="ew", padx=15, pady=11)
        self.counts = {}
        for col, (key, name) in enumerate(TITLES):
            totals.columnconfigure(col, weight=1, uniform="kpi")
            card = tk.Frame(totals, bg=PAPER, padx=12, pady=7)
            card.grid(row=0, column=col, sticky="nsew", padx=(0, 7 if col < 4 else 0))
            label(card, name, 10, fg=MUTED).pack(anchor="w")
            counter = label(card, "0", 19, True, fg=GREEN if key == "dispatched" else INK)
            counter.pack(anchor="w")
            self.counts[key] = counter

    def _controls(self, parent):
        box = tk.Frame(parent, bg=PAPER, padx=12, pady=12)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 9))
        label(box, "운전 제어", 13, True).pack(anchor="w", pady=(0, 9))
        self.tabs = ttk.Notebook(box)
        self.tabs.pack(fill="x")
        auto, manual = (tk.Frame(self.tabs, bg=PAPER, padx=4, pady=6) for _ in range(2))
        self.tabs.add(auto, text="자동 운전")
        self.tabs.add(manual, text="수동 운전")
        label(auto, "공정과 재검을 순서대로 진행합니다.", 9, fg=MUTED).pack(anchor="w", pady=6)
        commands = tk.Frame(manual, bg=PAPER)
        commands.pack(fill="x")
        self.step = ttk.Button(commands, text="다음 단계 실행", command=lambda: self.control.step())
        self.retry = ttk.Button(commands, text="B003 재검 승인", command=lambda: self.control.approve_retry())
        self.step.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.retry.pack(side="left", fill="x", expand=True, padx=(3, 0))
        self.tabs.bind("<<NotebookTabChanged>>", self._mode_changed)
        opts = tk.Frame(box, bg=PAPER)
        opts.pack(fill="x", pady=8)
        label(opts, "시뮬레이션 속도", 10, fg=MUTED).pack(side="left")
        self.speed_value = tk.StringVar(value="1×")
        picker = ttk.Combobox(opts, values=("0.5×", "1×", "2×", "4×"), justify="center",
                              width=6, state="readonly", textvariable=self.speed_value)
        picker.pack(side="right")
        picker.bind("<<ComboboxSelected>>", self._change_speed)
        self.start = ttk.Button(box, text="배치 시작", style="Start.TButton", command=self.start_batch)
        self.start.pack(fill="x", pady=(0, 6))
        buttons = tk.Frame(box, bg=PAPER)
        buttons.pack(fill="x")
        self.pause = ttk.Button(buttons, text="일시정지", command=self._toggle_pause)
        self.stop = ttk.Button(buttons, text="정지", command=self._stop)
        self.pause.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.stop.pack(side="left", fill="x", expand=True, padx=(3, 0))

    def _products(self, parent):
        box = tk.Frame(parent, bg=PAPER, padx=12, pady=10)
        box.grid(row=1, column=0, sticky="nsew")
        label(box, "제품별 처리 결과", 12, True).pack(anchor="w", pady=(0, 7))
        self.rows = ttk.Treeview(box, show="headings", columns=("code", "result", "place"), height=3)
        for key, name, width in (("code", "제품", 52), ("result", "판정", 72), ("place", "위치", 119)):
            self.rows.heading(key, text=name)
            self.rows.column(key, width=width, minwidth=42, anchor="w", stretch=key == "place")
        self.rows.pack(fill="x")
        for tag, color in (("ok", GREEN), ("reject", RED), ("working", AMBER)):
            self.rows.tag_configure(tag, foreground=color)

    def _process(self, parent):
        box = tk.Frame(parent, bg=PAPER, padx=14, pady=10)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 9))
        self.active_product = label(box, "현재 공정", 9, True, fg=GREEN)
        self.active_product.pack(anchor="w")
        self.active_stage = label(box, "시작 대기", 14, True)
        self.active_stage.pack(anchor="w", pady=(2, 6))
        self.progress = ttk.Progressbar(box, maximum=100)
        self.progress.pack(fill="x")

    def _images(self, parent):
        strip = tk.Frame(parent, bg=BG)
        strip.grid(row=1, column=0, sticky="nsew", pady=(0, 9))
        strip.columnconfigure(0, weight=2, uniform="view")
        strip.columnconfigure(1, weight=3, uniform="view")
        strip.rowconfigure(0, weight=1)
        self.camera = ImageBox(strip, "씰 검사 영상", "검사 카메라 대기")
        self.scene = ImageBox(strip, "물류 현장", "현장 장면 대기")
        self.camera.frame.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        self.scene.frame.grid(row=0, column=1, sticky="nsew", padx=(3, 0))

    def _events(self, parent):
        box = tk.Frame(parent, bg=PAPER, padx=12, pady=9)
        box.grid(row=2, column=0, sticky="nsew")
        box.rowconfigure(1, weight=1)
        box.columnconfigure(0, weight=1)
        label(box, "이벤트 기록", 11, True).grid(row=0, column=0, sticky="w", pady=(0, 6))
        self.log = ttk.Treeview(box, show="headings", columns=("time", "id", "event"), height=4)
        for key, name, width in (("time", "시각", 73), ("id", "제품", 52), ("event", "내용", 180)):
            self.log.heading(key, text=name)
            self.log.column(key, width=width, minwidth=45, stretch=key == "event", anchor="w")
        scroll = ttk.Scrollbar(box, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        self.log.grid(row=1, column=0, sticky="nsew")
        scroll.grid(row=1, column=1, sticky="ns")

    def _reset(self):
        self.product = ""
        self.stage = "시작 대기"
        self.last_note = None
        self.worker_status = "운전 중"
        self.active_product.configure(text="현재 공정")
        self.active_stage.configure(text=self.stage)
        self.progress["value"] = 0
        for value in self.counts.values():
            value.configure(text="0")
        self.rows.delete(*self.rows.get_children())
        for code in ("B001", "B002", "B003"):
            self.rows.insert("", "end", iid=code, values=(code, "대기", "—"))
        self.log.delete(*self.log.get_children())
        self.camera.set(None, "검사 카메라 대기")
        self.scene.set(self.overview, "스테이션 전경 · 시작 전" if self.overview else "현장 장면 대기")

    def _mode_changed(self, event=None):
        if self.control is not None:
            self.control.set_manual(self.tabs.index("current") == 1)

    def _change_speed(self, event=None):
        if self.control is not None:
            self.control.speed = self.speed_value.get().rstrip("×")

    def _toggle_pause(self):
        self.control.pause(not self.control.state()["paused"])

    def _stop(self):
        self.control.stop()
        self._note("정지 요청")

    def _note(self, text, moment=None):
        if not text:
            return
        key = self.product, str(text)
        if key == self.last_note:
            return
        self.last_note = key
        row = self.log.insert("", "end", values=(moment or datetime.now().strftime("%H:%M:%S"),
                                                 self.product or "—", str(text)))
        if len(self.log.get_children()) > 350:
            self.log.delete(self.log.get_children()[0])
        self.log.see(row)

    def start_batch(self):
        if self.thread is not None:
            return
        self._reset()
        self.control = HeadlessControl(self.speed_value.get().rstrip("×"))
        self._mode_changed()
        self.badge.configure(text="운전 중")
        self.stage = "배치 준비 중"
        self.active_stage.configure(text=self.stage)
        self._note("배치 시작")
        self.thread = Thread(target=self._worker, name="bearing-factory-simulation", daemon=True)
        self.thread.start()
        self._buttons()

    def _worker(self):
        def publish(change):
            entry = dict(change)
            entry["time"] = datetime.now().strftime("%H:%M:%S")
            if "counters" in entry:
                entry["counters"] = dict(entry["counters"])
            for key in ("camera_path", "scene_path"):
                source = entry.get(key)
                if source and not isinstance(source, bytes):
                    # The runner may delete a temporary capture after it returns.
                    entry[key] = Path(source).read_bytes()
            self.messages.put(("event", entry))
        try:
            self.worker(self.control, publish)
        except Cancelled as exc:
            self.messages.put(("end", ("정지됨", str(exc))))
        except Exception as exc:
            self.messages.put(("end", ("오류", f"{type(exc).__name__} · {exc}")))
        else:
            self.messages.put(("end", ("완료", "배치 실행 완료")))

    def _update(self, event):
        self.product = event.get("product") or self.product
        if event.get("stage"):
            self.stage = str(event["stage"])
        if event.get("status"):
            self.worker_status = str(event["status"])
        self.active_stage.configure(text=self.stage)
        self.active_product.configure(text="현재 공정" + (f"  ·  {self.product}" if self.product else ""))
        for key, count in event.get("counters", {}).items():
            if key in self.counts:
                self.counts[key].configure(text=str(count))
        if event.get("progress") is not None:
            self.progress["value"] = max(0, min(100, float(event["progress"])))
        if self.product and self.rows.exists(self.product):
            code, result, place = self.rows.item(self.product, "values")
            inspection = event.get("result")
            result = RESULTS.get(inspection, inspection) or ("진행 중" if result == "대기" else result)
            place = event.get("destination") or place
            tag = "ok" if result == "양품" else "reject" if result in ("씰 누락", "진동 초과") else "working"
            self.rows.item(self.product, values=(code, result, place), tags=(tag,))
        caption = " · ".join(s for s in (self.product, event["time"]) if s)
        if event.get("camera_path"):
            self.camera.set(event["camera_path"], "최근 검사  " + caption)
        if event.get("scene_path"):
            scene_caption = caption if event.get("product") else event["time"]
            self.scene.set(event["scene_path"], "최근 촬영  " + scene_caption)
        self._note(event.get("history") or event.get("stage"), event["time"])

    def _buttons(self):
        running = self.thread is not None
        state = self.control.state() if running else {}
        ready = running and not state.get("stopped")
        self.start.configure(state="disabled" if running else "normal")
        self.pause.configure(text="계속" if state.get("paused") else "일시정지",
                             state="normal" if ready else "disabled")
        self.stop.configure(state="normal" if ready else "disabled")
        self.step.configure(state="normal" if ready and state.get("at_step") and not state["paused"] else "disabled")
        self.retry.configure(state="normal" if ready and state.get("at_retry") and not state["paused"] else "disabled")
        if running:
            if state["stopped"]:
                text = "정지 요청"
            elif state["paused"]:
                text = "일시정지" if state["at_pause"] else "일시정지 요청"
            elif state["at_retry"]:
                text = "재검 승인 대기"
            elif state["at_step"]:
                text = "다음 단계 대기"
            else:
                text = self.worker_status
            self.badge.configure(text=text)
            self.active_stage.configure(text=state["stage"] or self.stage)

    def _poll(self):
        try:
            while True:
                kind, data = self.messages.get_nowait()
                if kind == "event":
                    self._update(data)
                else:
                    self.thread = None
                    status, detail = data
                    self.product = ""
                    self.active_product.configure(text="운전 결과")
                    self.badge.configure(text=status)
                    self.active_stage.configure(text=detail if status != "오류" else "실행 오류 · 이벤트 기록 확인")
                    self._note(detail)
                    if status == "완료":
                        self.progress["value"] = 100
        except Empty:
            pass
        self._buttons()
        if self.closing and self.thread is None:
            self.root.destroy()
            return
        self.root.after(90, self._poll)

    def close(self):
        if self.thread is None:
            self.root.destroy()
        else:
            self.closing = True
            self.control.stop()


def run_panel(worker, initial_overview=None, *, auto_start=False, tile=True):
    """Run the desktop HMI. The worker runs on its own thread as worker(control, publish)."""
    root = tk.Tk()
    panel = FactoryPanel(root, worker, initial_overview)
    def place_panel():
        global _panel_hwnd
        try:
            handle = root.winfo_id()
            if _tile_window(handle):
                _panel_hwnd = handle
        except (AttributeError, OSError):
            pass

    if tile and sys.platform == "win32":
        root.after(50, place_panel)
    if auto_start:
        root.after(150, panel.start_batch)
    try:
        root.mainloop()
    finally:
        global _panel_hwnd
        _panel_hwnd = None
