# -*- coding: utf-8 -*-
"""
OpenMV N6 图传监视器（上位机）

实时显示 OpenMV 摄像头画面（MJPEG 流），带连接状态、分辨率和帧率。
只负责看画面，不加截图/录像/串口。

用法:
    python vision_monitor.py
    python vision_monitor.py http://192.168.4.1:8080/stream

地址规则:
    192.168.4.1:8080     -> http://192.168.4.1:8080/stream
    http://x.x.x.x:8080  -> http://x.x.x.x:8080/stream
    端口要自己带上（默认 8080），程序只补 http:// 和 /stream

连接方式:
    电脑连 OpenMV 热点 OpenMV-N6（密码 12345678），然后连接。
依赖: Pillow（tkinter 随官方 Python 自带）
"""
import io
import re
import sys
import threading
import time

try:
    import tkinter as tk
except ImportError:
    sys.stderr.write(
        "当前 Python 没有 tkinter。\n"
        "请用带 tkinter 的解释器运行，例如：\n"
        "  C:\\Python314\\python.exe vision_monitor.py\n"
    )
    raise SystemExit(1)

try:
    from PIL import Image, ImageTk
except ImportError:
    sys.stderr.write("缺少 Pillow：pip install pillow\n")
    raise SystemExit(1)

import urllib.request as urlreq

DEFAULT_URL = "http://192.168.4.1:8080/stream"
MAX_BUF = 4 * 1024 * 1024          # 缓冲区上限，防止粘包把内存吃满
RECONNECT_GAP = 1.0                # 断线重连间隔 秒
RESAMPLE = getattr(Image, "Resampling", Image).BILINEAR


def normalize_url(u):
    """补全协议、端口和 /stream，只填 IP 也能用"""
    u = (u or "").strip()
    if not u:
        return DEFAULT_URL
    if "://" not in u:
        u = "http://" + u
    scheme, rest = u.split("://", 1)
    host, _, path = rest.partition("/")
    if ":" not in host:                 # 没写端口就补 8080
        host += ":8080"
    if not path:
        path = "stream"
    return scheme + "://" + host + "/" + path


def take_frame(buf):
    """从缓冲区切出一帧 JPEG。返回 (jpeg 或 None, 剩余缓冲区)

    OpenMV 每帧格式：
        --frame\\r\\nContent-Type: image/jpeg\\r\\nContent-Length: N\\r\\n\\r\\n<JPEG>\\r\\n
    优先按 Content-Length 切；服务端不带长度时退回按 JPEG 首尾标记找。
    """
    i = buf.find(b"\r\n\r\n")
    if i < 0:
        return None, buf
    head = buf[:i]
    m = re.search(br"Content-Length:\s*(\d+)", head, re.I)
    if m:
        n = int(m.group(1))
        start = i + 4
        if len(buf) < start + n:
            return None, buf
        return buf[start:start + n], buf[start + n:]
    # 无 Content-Length：按 SOI/EOI 兜底
    s = buf.find(b"\xff\xd8")
    if s < 0:
        return None, buf[-2:] if len(buf) > 2 else buf
    e = buf.find(b"\xff\xd9", s + 2)
    if e < 0:
        return None, buf[s:]
    return buf[s:e + 2], buf[e + 2:]


class StreamReader(threading.Thread):
    """后台收流线程：只管把最新一帧 JPEG 放进 latest，旧帧直接丢弃"""

    def __init__(self, url):
        threading.Thread.__init__(self)
        self.daemon = True
        self.url = url
        self.lock = threading.Lock()
        self._stop = threading.Event()

        self.latest = None          # 最新一帧 JPEG 字节
        self.seq = 0                # 帧序号，GUI 靠它判断有没有新帧
        self.total = 0
        self.fps = 0.0
        self.connected = False
        self.status = "未连接"
        self.resp = None

    def stop(self):
        self._stop.set()
        r = self.resp
        if r is not None:
            try:
                r.close()
            except Exception:
                pass

    # ---------- 线程主体 ----------
    def run(self):
        while not self._stop.is_set():
            try:
                self._read_loop()
            except Exception as e:
                self.connected = False
                msg = str(e) or e.__class__.__name__
                self.status = "断开：%s" % msg[:44]
            finally:
                r, self.resp = self.resp, None
                if r is not None:
                    try:
                        r.close()
                    except Exception:
                        pass
                self.connected = False
                self.fps = 0.0
            # 等待 1 秒再重连，切成小片便于关窗时立刻退出
            t_end = time.time() + RECONNECT_GAP
            while time.time() < t_end and not self._stop.is_set():
                time.sleep(0.05)

    def _read_loop(self):
        self.status = "连接中…"
        resp = urlreq.urlopen(self.url, timeout=5)
        self.resp = resp
        self.connected = True
        self.status = "已连接"

        buf = b""
        t_last = time.time()
        n_since = 0

        while not self._stop.is_set():
            chunk = resp.read(8192)
            if not chunk:
                raise IOError("服务端关闭连接")
            buf += chunk

            while True:
                jpg, buf = take_frame(buf)
                if jpg is None:
                    break
                with self.lock:
                    self.latest = jpg
                    self.seq += 1
                    self.total += 1
                n_since += 1

            now = time.time()
            dt = now - t_last
            if dt >= 0.5:
                self.fps = n_since / dt
                n_since = 0
                t_last = now

            if len(buf) > MAX_BUF:      # 数据对不上就丢掉重来，别把内存吃光
                buf = b""


class App(object):
    def __init__(self, root, url):
        self.root = root
        self.reader = None
        self._last_seq = -1
        self.size = (0, 0)
        self._pil = None                # 最近一帧解码后的 PIL 图，供窗口缩放时重绘
        self._view_size = (0, 0)

        root.title("OpenMV 图传监视器")
        root.geometry("760x620")
        root.minsize(420, 340)
        root.configure(bg="#101418")

        # ---- 顶部地址栏 ----
        bar = tk.Frame(root, bg="#1b2027")
        bar.pack(side="top", fill="x")

        tk.Label(bar, text="地址", bg="#1b2027", fg="#8b98a8",
                 font=("Microsoft YaHei", 9)).pack(side="left", padx=(10, 6), pady=9)

        self.url_var = tk.StringVar(value=url)
        entry = tk.Entry(bar, textvariable=self.url_var, bg="#0d1116", fg="#e6edf3",
                         insertbackground="#e6edf3", relief="flat",
                         font=("Consolas", 10))
        entry.pack(side="left", fill="x", expand=True, ipady=4)
        entry.bind("<Return>", lambda e: self.connect())

        self.btn = tk.Button(bar, text="连接", width=8, command=self.toggle,
                             bg="#2d7ff9", fg="white", relief="flat",
                             activebackground="#1f6fe0", activeforeground="white",
                             font=("Microsoft YaHei", 9), cursor="hand2")
        self.btn.pack(side="left", padx=8, pady=6)

        # ---- 画面区 ----
        self.view = tk.Label(root, bg="#000000", text="未连接", fg="#5b6672",
                             font=("Microsoft YaHei", 11))
        self.view.pack(side="top", fill="both", expand=True, padx=8, pady=8)
        self.view.image = None
        self.view.bind("<Configure>", self._on_resize)

        # ---- 底部状态栏 ----
        self.status = tk.Label(root, text="就绪 · 点“连接”开始", anchor="w",
                               bg="#1b2027", fg="#8b98a8", font=("Consolas", 9))
        self.status.pack(side="bottom", fill="x", ipady=4)

    # ---------- 连接控制 ----------
    def toggle(self):
        if self.reader is not None:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if self.reader is not None:
            self.disconnect()
        url = normalize_url(self.url_var.get())
        self.url_var.set(url)
        self.reader = StreamReader(url)
        self.reader.start()
        self._last_seq = -1
        self.btn.config(text="断开", bg="#c0392b", activebackground="#a93226")
        self.view.config(text="连接中…")
        self.tick()

    def disconnect(self):
        r, self.reader = self.reader, None
        if r is not None:
            r.stop()
        self.btn.config(text="连接", bg="#2d7ff9", activebackground="#1f6fe0")
        self._pil = None
        self.view.config(image="", text="已断开")
        self.view.image = None
        self.status.config(text="已断开")

    # ---------- 刷新循环 ----------
    def tick(self):
        r = self.reader
        if r is None:
            return

        if r.seq != self._last_seq:
            self._last_seq = r.seq
            with r.lock:
                jpg = r.latest
            if jpg:
                self.show(jpg)

        if r.connected:
            self.status.config(
                text="● 已连接   %d×%d   %.1f fps   累计 %d 帧   %s"
                     % (self.size[0], self.size[1], r.fps, r.total, r.url))
        else:
            self.status.config(text="○ " + r.status)

        self.root.after(20, self.tick)

    def show(self, jpg):
        try:
            im = Image.open(io.BytesIO(jpg))
            im.load()
        except Exception:
            return
        self.size = im.size
        self._pil = im.convert("RGB")   # 只解码一次，缩放在 _render 里做
        self._render()

    def _on_resize(self, ev):
        """窗口尺寸变了就按新尺寸重画，不用等下一帧"""
        if (ev.width, ev.height) == self._view_size:
            return
        self._view_size = (ev.width, ev.height)
        self._render()

    def _render(self):
        im = self._pil
        if im is None:
            return

        w = self.view.winfo_width()
        h = self.view.winfo_height()
        if w < 60 or h < 60:            # 窗口还没完成布局，先按默认尺寸
            w, h = 720, 540

        iw, ih = im.size
        scale = min(w / float(iw), h / float(ih))   # 双向缩放：大窗口放大，小窗口缩小
        nw = max(1, int(iw * scale))
        nh = max(1, int(ih * scale))
        if (nw, nh) != (iw, ih):
            im = im.resize((nw, nh), RESAMPLE)      # 等比，不拉伸变形

        photo = ImageTk.PhotoImage(im)
        self.view.config(image=photo, text="")
        self.view.image = photo         # 必须留引用，否则被回收后画面变白

    def on_close(self):
        r, self.reader = self.reader, None
        if r is not None:
            r.stop()
        self.root.destroy()


def main():
    try:                                # 高分屏不糊
        from ctypes import windll
        windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    url = normalize_url(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_URL
    root = tk.Tk()
    app = App(root, url)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
