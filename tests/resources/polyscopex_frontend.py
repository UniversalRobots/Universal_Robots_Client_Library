#!/usr/bin/env python3
"""Keep the PolyScope X web frontend open in a headless browser while the tests run.

Some Robot API features, e.g. popups and dialogs, only work while a frontend is connected to the
robot. This script opens the frontend in Playwright's Chromium and keeps it open until it is
stopped. The browser listens for the Chrome DevTools Protocol on 127.0.0.1:<cdp_port>, so that
polyscopex_screenshot.py can take screenshots of exactly this frontend session.

The browser renders the 3D robot view with WebGL. Headless Chromium has no GPU, so the browser
uses the SwiftShader software renderer. Without WebGL, the frontend opens an error dialog, which
makes the popup tests fail.

Usage: polyscopex_frontend.py <url> <output_dir> [cdp_port]

<output_dir> receives:
  startup.png   A screenshot of the frontend after it loaded
  console.log   The console messages of the frontend
"""
import os
import signal
import sys
import time

from playwright.sync_api import Error as PlaywrightError
from playwright.sync_api import sync_playwright

STARTUP_DELAY_MS = 20000
DEFAULT_CDP_PORT = 9222
# Without a boot wait (e.g. URSim 10.7.0 in CI), the web server can refuse connections at first.
OPEN_DEADLINE_S = 120
OPEN_RETRY_INTERVAL_MS = 2000

WEBGL_CHECK = """() => {
  const canvas = document.createElement("canvas");
  return !!(canvas.getContext("webgl2") || canvas.getContext("webgl"));
}"""


def open_url(page, url):
    """Opens url, and tries again until OPEN_DEADLINE_S if the server is not ready yet."""
    deadline = time.monotonic() + OPEN_DEADLINE_S
    while True:
        try:
            page.goto(url, wait_until="load")
            return
        except PlaywrightError as error:
            if time.monotonic() >= deadline:
                raise
            print(f"Could not open {url} yet, trying again: {error}", flush=True)
            page.wait_for_timeout(OPEN_RETRY_INTERVAL_MS)


def main():
    if len(sys.argv) not in (3, 4):
        print(f"Usage: {sys.argv[0]} <url> <output_dir> [cdp_port]")
        sys.exit(1)

    url, output_dir = sys.argv[1], sys.argv[2]
    cdp_port = int(sys.argv[3]) if len(sys.argv) == 4 else DEFAULT_CDP_PORT
    os.makedirs(output_dir, exist_ok=True)

    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    with open(os.path.join(output_dir, "console.log"), "w", buffering=1) as console_log:
        with sync_playwright() as p:
            browser = p.chromium.launch(
                args=[
                    "--no-sandbox",
                    "--disable-setuid-sandbox",
                    f"--remote-debugging-port={cdp_port}",
                    "--enable-unsafe-swiftshader",
                ]
            )
            page = browser.new_page(viewport={"width": 1920, "height": 1080})
            page.on("console", lambda msg: console_log.write(f"{msg.type}: {msg.text}\n"))
            page.on("pageerror", lambda error: console_log.write(f"pageerror: {error}\n"))

            open_url(page, url)
            page.wait_for_timeout(STARTUP_DELAY_MS)
            webgl = page.evaluate(WEBGL_CHECK)
            page.screenshot(path=os.path.join(output_dir, "startup.png"))
            print(f"PolyScope X frontend is open at {url}. WebGL available: {webgl}", flush=True)
            if not webgl:
                print("WARNING: WebGL is not available. The frontend will show an error dialog.", flush=True)

            # Playwright only handles events, e.g. console messages, while it waits.
            while not stop_requested:
                page.wait_for_timeout(1000)
            browser.close()


if __name__ == "__main__":
    main()
