#!/usr/bin/env python3
"""Take a screenshot of the PolyScope X UI.

If polyscopex_frontend.py runs, the screenshot shows its frontend session, i.e. exactly what the
robot's frontend showed while the tests ran. The script finds that session through the Chrome
DevTools Protocol endpoint in POLYSCOPE_X_CDP_ENDPOINT (default: http://127.0.0.1:9222).

If no browser listens on that endpoint, the script opens the UI in a new browser and waits
<delay_ms> so that the single page application can render.

Usage: polyscopex_screenshot.py <url> <output_file> <delay_ms>
"""
import os
import sys

from playwright.sync_api import Error as PlaywrightError
from playwright.sync_api import sync_playwright

DEFAULT_CDP_ENDPOINT = "http://127.0.0.1:9222"


def screenshot_open_frontend(p, url, output_file):
    """Takes a screenshot of the frontend that polyscopex_frontend.py keeps open.

    Returns False if no such frontend is available.
    """
    endpoint = os.environ.get("POLYSCOPE_X_CDP_ENDPOINT", DEFAULT_CDP_ENDPOINT)
    try:
        browser = p.chromium.connect_over_cdp(endpoint, timeout=5000)
    except PlaywrightError:
        return False

    pages = [page for context in browser.contexts for page in context.pages]
    frontend_pages = [page for page in pages if page.url.startswith(url)]
    if not frontend_pages:
        return False
    # Do not close the browser: it belongs to polyscopex_frontend.py. Leaving the
    # sync_playwright() block only disconnects from it.
    frontend_pages[0].screenshot(path=output_file)
    return True


def screenshot_new_browser(p, url, output_file, delay_ms):
    browser = p.chromium.launch(args=["--no-sandbox", "--disable-setuid-sandbox", "--enable-unsafe-swiftshader"])
    page = browser.new_page(viewport={"width": 1920, "height": 1080})
    page.goto(url, wait_until="load")
    page.wait_for_timeout(delay_ms)
    page.screenshot(path=output_file)
    browser.close()


def main():
    if len(sys.argv) != 4:
        print(f"Usage: {sys.argv[0]} <url> <output_file> <delay_ms>")
        sys.exit(1)

    url, output_file, delay_ms = sys.argv[1], sys.argv[2], int(sys.argv[3])

    # CI checks the first message to make sure that screenshots show the open frontend session.
    with sync_playwright() as p:
        if screenshot_open_frontend(p, url, output_file):
            print(f"Took the screenshot of the open frontend session: {output_file}")
        else:
            screenshot_new_browser(p, url, output_file, delay_ms)
            print(f"No open frontend session found. Took the screenshot in a new browser: {output_file}")


if __name__ == "__main__":
    main()
