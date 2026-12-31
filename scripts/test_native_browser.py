#!/usr/bin/env python3
"""Check the offline workbench in Chromium against the actual local V binary."""
from pathlib import Path
import socket
import subprocess
import time
import tempfile
import urllib.request
from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]
outside = tempfile.TemporaryDirectory(prefix="rhumb-browser-")
with socket.socket() as listener:
    listener.bind(("127.0.0.1", 0))
    port = listener.getsockname()[1]
base = f"http://127.0.0.1:{port}"
p = subprocess.Popen([str(ROOT / "bin/rhumb"), "serve", "--host", "127.0.0.1", "--port", str(port)], cwd=outside.name,
                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
try:
    for _ in range(60):
        if p.poll() is not None:
            raise AssertionError("local engine exited: " + p.stdout.read()[-2000:])
        try:
            with urllib.request.urlopen(base + "/api/v1/health", timeout=1) as response:
                assert response.status == 200
            break
        except OSError:
            time.sleep(.1)
    else:
        raise AssertionError("local engine never became ready")
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        for size in [{"width": 1280, "height": 800}, {"width": 390, "height": 844}]:
            context = browser.new_context(viewport=size)
            external = []
            errors = []
            page = context.new_page()
            page.on("pageerror", lambda error: errors.append(str(error)))
            def route(request):
                if request.request.url.startswith(base + "/"):
                    request.continue_()
                else:
                    external.append(request.request.url)
                    request.abort()
            page.route("**/*", route)
            page.goto(base + "/")
            assert not external and not errors, (external, errors)
            expect(page.locator("#health")).to_have_text("25 nodes · 80 directed arcs")
            expect(page.locator("#roads path")).to_have_count(80)
            expect(page.locator("#nodes circle")).to_have_count(25)
            results = set()
            for algorithm in ("dijkstra", "astar", "bi_dijkstra", "bi_astar"):
                page.locator("#algo").select_option(algorithm)
                page.locator("#route-btn").click()
                expect(page.locator("#status")).to_have_text("Route · Native result")
                expect(page.locator("#result .path")).to_have_count(1)
                results.add((page.locator("#distance").inner_text(), page.locator("#duration").inner_text()))
            assert len(results) == 1, results
            page.locator("#swap-btn").click()
            page.locator("#route-btn").click()
            expect(page.locator("#status")).to_have_text("Route · Native result")
            original_destination = page.locator("#dest").input_value()
            page.locator("#dest").fill(page.locator("#origin").input_value())
            page.locator("#route-btn").click()
            expect(page.locator("#status")).to_have_text("Route · Native result")
            expect(page.locator("#distance")).to_have_text("0.00 km")
            expect(page.locator("#duration")).to_have_text("0.0 s")
            expect(page.locator("#points")).to_have_text("1")
            page.locator("#dest").fill(original_destination)
            page.locator("#origin").fill("invalid")
            page.locator("#route-btn").click()
            expect(page.locator("#status")).to_contain_text("invalid")
            expect(page.locator("#result .path")).to_have_count(0)
            expect(page.locator("#distance")).to_have_text("—")
            page.locator("#match-btn").click()
            expect(page.locator("#status")).to_have_text("GPX match · Native result · 1 segment")
            expect(page.locator("#points")).to_have_text("3/3")
            expect(page.locator("#duration")).to_have_text("Not measured")
            page.locator("#trace").fill("<gpx><trk><trkseg><trkpt lat=\"37.7850\" lon=\"-122.4140\"><time>1970-01-01T00:00:00Z</time></trkpt><trkpt lat=\"37.7850\" lon=\"-122.4130\"><time>1970-01-01T00:00:10Z</time></trkpt></trkseg><trkseg><trkpt lat=\"37.7850\" lon=\"-122.4120\"><time>1970-01-01T00:00:20Z</time></trkpt><trkpt lat=\"37.7850\" lon=\"-122.4130\"><time>1970-01-01T00:02:31Z</time></trkpt><trkpt lat=\"0\" lon=\"0\"/><trkpt lat=\"37.7850\" lon=\"-122.4140\"/></trkseg></trk></gpx>")
            page.locator("#match-btn").click()
            expect(page.locator("#status")).to_have_text("GPX match · Native result · 4 segments")
            expect(page.locator("#points")).to_have_text("5/6")
            expect(page.locator("#result .path")).to_have_count(4)
            expect(page.locator("#duration")).to_have_text("Not measured")
            page.locator("#trace").fill("<gpx></gpx>")
            page.locator("#match-btn").click()
            expect(page.locator("#status")).to_have_class("error")
            expect(page.locator("#result .path")).to_have_count(0)
            expect(page.locator("#distance")).to_have_text("—")
            page.locator("#origin").fill("37.7850,-122.4150")
            page.locator("#route-btn").click()
            expect(page.locator("#status")).to_have_text("Route · Native result")
            expect(page.locator("#result .path")).to_have_count(1)
            expect(page.locator("#duration")).not_to_have_text("Not measured")
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
            assert not external and not errors, (external, errors)
            context.close()
        browser.close()
    print("Offline Chromium: desktop/mobile, 80 directed edges/25 nodes, four equal cost routes, swap, same-origin, malformed input, GPX and no external requests.")
finally:
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    outside.cleanup()
