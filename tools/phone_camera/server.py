"""Use a phone as the overhead camera, without an app: the phone opens a page in its browser and
sends its camera picture to this PC.

    python3 tools/phone_camera/server.py            # shows a QR code to scan with the phone
    ros2 launch rrr_vision camera.launch.py device:=http://127.0.0.1:8090/video

Phone -> PC: https://<pc-ip>:8443/?k=<key>   one JPEG per POST /frame, the next only after the
             previous one arrived, so a slow network lowers the frame rate and adds no delay.
PC only:     http://127.0.0.1:8090/video     the same JPEGs as an MJPEG stream (camera_node)
             http://127.0.0.1:8090/          preview and QR code

Browsers only open the camera on https pages, so the server makes its own certificate (in
~/.ros/rrr_vision/phone_camera). The phone warns about it once: nobody else vouches for it. The
key in the address, kept in the same folder, stops others on the Wi-Fi from sending pictures.
"""
from __future__ import annotations

import argparse
import asyncio
import hmac
import secrets
import signal
import socket
import ssl
import subprocess
import time
from pathlib import Path

import cv2
from aiohttp import web

WEB = Path(__file__).parent / "web"
STATE = Path.home() / ".ros" / "rrr_vision" / "phone_camera"
MAX_JPEG = 4 * 1024 * 1024
STALE_S = 2.0               # no picture for this long: end /video, so camera_node reconnects


def lan_ip() -> str:
    """Address of the interface that leads out (no packet is sent); on a network without a way
    out, like the arm's own Wi-Fi, this PC's first address."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            own = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
            return next((a for a in own if a.startswith(("192.168.", "10.", "172."))), "127.0.0.1")


def private(path: Path) -> Path:
    path.touch(mode=0o600, exist_ok=True)
    path.chmod(0o600)
    return path


def load_key(folder: Path) -> str:
    f = private(folder / "key")
    if not f.read_text().strip():
        f.write_text(secrets.token_urlsafe(9))
    return f.read_text().strip()


def certificate(folder: Path, ip: str) -> tuple[Path, Path]:
    """Self-signed certificate for this address, made once per address."""
    cert, key = folder / f"{ip}.crt", folder / f"{ip}.key"
    valid = cert.exists() and key.exists() and subprocess.run(
        ["openssl", "x509", "-checkend", "86400", "-noout", "-in", cert], capture_output=True).returncode == 0
    if not valid:
        private(key)
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "365",
                        "-subj", "/CN=RRR arm phone camera", "-addext", f"subjectAltName=IP:{ip}",
                        "-addext", "extendedKeyUsage=serverAuth", "-keyout", key, "-out", cert],
                       check=True, capture_output=True)
    return cert, key


class PhoneCamera:
    def __init__(self, key: str, url: str):
        self.key, self.url = key, url
        self.jpeg, self.seq, self.at = None, 0, 0.0
        self.size, self.times = None, []
        self.new = asyncio.Condition()

    # ---- phone side (https, whole network)
    def phone_app(self) -> web.Application:
        app = web.Application(client_max_size=MAX_JPEG)
        app.add_routes([web.get("/", self.phone_page), web.post("/frame", self.frame)])
        return app

    def _check_key(self, request):
        if not hmac.compare_digest(request.query.get("k", "").encode(), self.key.encode()):
            raise web.HTTPForbidden(text="Wrong or missing key: scan the QR code on the PC again.")

    async def phone_page(self, request):
        self._check_key(request)
        return web.FileResponse(WEB / "phone.html", headers={"Cache-Control": "no-store"})

    async def frame(self, request):
        self._check_key(request)
        data = await request.read()
        if not (data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")):
            raise web.HTTPBadRequest(text="not a JPEG")
        now = time.monotonic()
        async with self.new:
            self.jpeg, self.seq, self.at = data, self.seq + 1, now
            self.times = [t for t in self.times if now - t < 2.0] + [now]
            self.new.notify_all()
        return web.Response(status=204)

    # ---- PC side (http, 127.0.0.1 only)
    def pc_app(self) -> web.Application:
        app = web.Application()
        app.add_routes([web.get("/", self.pc_page), web.get("/state", self.state),
                        web.get("/qr.png", self.qr), web.get("/video", self.video)])
        return app

    def live(self) -> bool:
        return self.jpeg is not None and time.monotonic() - self.at < STALE_S

    @staticmethod
    def _local(request):
        # stops a website open on this PC from reaching these pages through a foreign host name
        if request.host.split(":")[0] not in ("127.0.0.1", "localhost"):
            raise web.HTTPForbidden()

    async def pc_page(self, request):
        self._local(request)
        return web.FileResponse(WEB / "pc.html", headers={"Cache-Control": "no-store"})

    async def state(self, request):
        self._local(request)
        now = time.monotonic()
        return web.json_response({"live": self.live(), "url": self.url,
                                  "fps": len([t for t in self.times if now - t < 2.0]) / 2,
                                  "kb": len(self.jpeg) // 1024 if self.jpeg else 0})

    async def qr(self, request):
        self._local(request)
        img = cv2.QRCodeEncoder_create().encode(self.url)
        img = cv2.copyMakeBorder(img, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        img = cv2.resize(img, None, fx=7, fy=7, interpolation=cv2.INTER_NEAREST)
        return web.Response(body=cv2.imencode(".png", img)[1].tobytes(), content_type="image/png")

    async def video(self, request):
        self._local(request)
        if not self.live():
            raise web.HTTPServiceUnavailable(text="the phone is not sending")
        out = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame",
                                          "Cache-Control": "no-store"})
        await out.prepare(request)
        seen = self.seq - 1
        try:
            while True:
                async with self.new:
                    await asyncio.wait_for(self.new.wait_for(lambda: self.seq != seen), STALE_S)
                    jpeg, seen = self.jpeg, self.seq       # always the newest, never a queue
                await out.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                % len(jpeg) + jpeg + b"\r\n")
        except (asyncio.TimeoutError, ConnectionError):
            pass                                           # phone stopped, or the reader left
        return out


async def serve(args):
    folder = Path(args.state_dir).expanduser()
    folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    ip = args.ip or lan_ip()
    key = load_key(folder)
    cam = PhoneCamera(key, f"https://{ip}:{args.port}/?k={key}&fps={args.fps:g}")
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(*certificate(folder, ip))
    runners = []
    for app, host, port, ctx in ((cam.phone_app(), ip, args.port, tls),
                                 (cam.pc_app(), "127.0.0.1", args.pc_port, None)):
        r = web.AppRunner(app, access_log=None, shutdown_timeout=1.0)
        await r.setup()
        await web.TCPSite(r, host, port, ssl_context=ctx).start()
        runners.append(r)
    print(f"On this PC, open  http://127.0.0.1:{args.pc_port}/  and scan the QR code with the phone\n"
          f"  (or type on the phone: {cam.url})\n"
          f"Then: ros2 launch rrr_vision camera.launch.py device:=http://127.0.0.1:{args.pc_port}/video",
          flush=True)
    stop = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sig, stop.set)
    try:
        await stop.wait()
    finally:
        for r in runners:
            await r.cleanup()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", help="this PC's address on the phone's network (default: found)")
    ap.add_argument("--port", type=int, default=8443, help="https port for the phone")
    ap.add_argument("--pc-port", type=int, default=8090, help="local port for the stream")
    ap.add_argument("--fps", type=float, default=20, help="most pictures per second to ask the phone for")
    ap.add_argument("--state-dir", default=str(STATE), help="certificate and key")
    asyncio.run(serve(ap.parse_args()))


if __name__ == "__main__":
    main()
