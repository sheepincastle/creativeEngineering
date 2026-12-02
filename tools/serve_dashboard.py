"""Local HTTP server for the Sixth Finger dashboard (USB Web Serial launcher)."""

from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
import shutil
import subprocess
import sys
import threading
import webbrowser

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(ROOT_DIR, "firmware", "arm_receiver", "data")


class NoCacheHandler(SimpleHTTPRequestHandler):
    """Serve static dashboard files with Cache-Control disabled."""

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        super().end_headers()


class ReusableHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


def open_browser(url: str) -> None:
    """Prefer Chromium-based browser on Windows so Web Serial API is supported."""
    candidates = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    ]
    for exe in candidates:
        if os.path.isfile(exe):
            try:
                subprocess.Popen([exe, url])
                return
            except OSError:
                pass
    for name in ("chrome", "msedge"):
        found = shutil.which(name)
        if found:
            try:
                subprocess.Popen([found, url])
                return
            except OSError:
                pass
    webbrowser.open(url)


def bind_server(handler_cls) -> tuple[ReusableHTTPServer, int]:
    for port in range(8080, 8090):
        try:
            server = ReusableHTTPServer(("127.0.0.1", port), handler_cls)
            return server, port
        except OSError:
            continue
    raise RuntimeError("No available port in 8080-8089")


def main() -> int:
    orig_output_cp = None
    if os.name == "nt":
        try:
            import ctypes
            kernel32 = ctypes.windll.kernel32
            orig_output_cp = kernel32.GetConsoleOutputCP()
            kernel32.SetConsoleOutputCP(65001)
        except Exception:
            orig_output_cp = None
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    if hasattr(sys.stderr, "reconfigure"):
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")

    try:
        if not os.path.isfile(os.path.join(DATA_DIR, "index.html")):
            print(f"[오류] 대시보드 파일을 찾을 수 없습니다: {DATA_DIR}", file=sys.stderr)
            return 1

        handler = partial(NoCacheHandler, directory=DATA_DIR)
        server, port = bind_server(handler)
        url = f"http://localhost:{port}"

        print("============================================================")
        print("  여섯 번째 손가락 - USB 유선 웹 대시보드 서버 실행 중")
        print(f"  주소: {url}")
        print("  1. 브라우저 상단 [🔌 USB 유선 연결] 버튼을 눌러 보드를 선택하세요.")
        print("  2. VS Code 시리얼 모니터가 열려 있다면 먼저 닫아야 포트가 열립니다.")
        print("  3. 종료하려면 이 창을 닫거나 Ctrl+C를 누르세요.")
        print("============================================================")
        sys.stdout.flush()

        if os.environ.get("NO_OPEN_BROWSER") != "1":
            threading.Timer(0.5, open_browser, args=(url,)).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.server_close()
        return 0
    finally:
        if orig_output_cp:
            try:
                import ctypes
                ctypes.windll.kernel32.SetConsoleOutputCP(orig_output_cp)
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
