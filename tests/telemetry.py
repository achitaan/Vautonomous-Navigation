"""Browser smoke tests for ./sim telemetry. Requires Python Playwright and Chromium."""

import gzip
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import shutil
import os
import subprocess
from threading import Thread
from playwright.sync_api import sync_playwright, expect

root = Path(__file__).resolve().parents[1]
build = root / "build/telemetry"
server = ThreadingHTTPServer(
    ("127.0.0.1", 0), partial(SimpleHTTPRequestHandler, directory=str(build))
)
Thread(target=server.serve_forever, daemon=True).start()
with sync_playwright() as p:
    browser = p.chromium.launch(executable_path=shutil.which("chromium"), headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 950})
    errors = []
    urls = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("request", lambda r: urls.append(r.url))
    page.goto("http://127.0.0.1:%s/Vautonomous-Telemetry.html" % server.server_port)

    def button(name):
        return page.get_by_role("button", name=name, exact=True)

    button("Play").click()
    button("Pause").click()
    button("Next frame").click()
    page.get_by_label("Plot Speed", exact=True).select_option("visible")
    button("World model").click()
    expect(page.locator(".map")).to_have_count(2)
    button("Chase camera").click()
    page.locator("nav button").filter(has_text="Run library").click()
    expect(page.locator("tbody tr")).to_have_count(92)
    page.get_by_label("Search runs").fill("Valley Fuel")
    page.get_by_label("Outcome").select_option("Timed out")
    page.locator("tbody tr").filter(has_text="Signal trial").click()
    expect(page.locator("h1")).to_have_text("Valley Fuel")
    button("Results").click()
    button("Compare steering").click()
    expect(page.locator(".compareBar")).to_contain_text("Decision trace")
    expect(page.get_by_label("Plot Cross-track error")).to_be_visible()
    button("Visual SLAM").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Raw / corrected error")
    button("Pathfinding").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Modeled rack angle")
    button("Results").click()
    page.screenshot(path=str(build / "handling.png"))
    button("Compare turns").click()
    expect(page.locator(".compareBar")).to_contain_text("Before turn update")
    button("Pathfinding").click()
    expect(page.locator(".choices .best")).to_have_count(1)
    page.screenshot(path=str(build / "turns.png"), full_page=True)
    button("Results").click()
    button("RL steering").click()
    expect(page.locator(".rlHistory > div")).to_have_count(16)
    expect(page.locator(".report").first).to_contain_text("51 / 54")
    page.screenshot(path=str(build / "rl-results.png"), full_page=True)
    with page.expect_download() as download:
        button("Export trials").click()
    assert len(download.value.path().read_text().splitlines()) == 167
    button("Inspect RL steering").click()
    expect(page.locator(".compareBar")).to_contain_text("Turn update")
    button("Pathfinding").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Steering contributions")
    page.screenshot(path=str(build / "rl-turn.png"), full_page=True)
    button("Results").click()
    button("Compare junctions").click()
    expect(page.locator(".compareBar")).to_contain_text("Before junction update")
    button("Results").click()
    button("Inspect Gazebo drive").click()
    expect(page.locator("h1")).to_have_text("Alder Village")
    expect(page.locator(".compareBar")).to_contain_text("Before travel correction")
    expect(page.locator(".timestamp")).to_contain_text("00:24.0")
    expect(page.locator(".inspectionGrid")).to_contain_text("19.1 km/h")
    page.locator(".camera img").evaluate("el=>el.decode()")
    page.screenshot(path=str(build / "village.png"), full_page=True)
    button("Pathfinding").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Cross-track error")
    button("Visual SLAM").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Travel correction")
    button("Results").click()
    button("Inspect braking").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Override")
    expect(page.locator(".timestamp")).to_contain_text("00:10.3")
    button("Pathfinding").click()
    expect(page.locator(".choices .best")).to_have_count(1)
    button("Results").click()
    button("Watch signal test").click()
    expect(page.locator(".timestamp")).to_contain_text("00:22.0")
    page.locator(".camera img").evaluate("el=>el.decode()")
    page.screenshot(path=str(build / "signal.png"))
    button("Results").click()
    button("Compare drives").click()
    expect(page.locator(".compareBar")).to_contain_text("Range gate")
    button("Remove").click()
    button("Results").click()
    button("Stereo vision").click()
    button("Compare tracks").click()
    expect(page.locator(".compareBar")).to_contain_text("Oncoming traffic")
    button("Results").click()
    button("Stereo vision").click()
    button("Inspect dropout").click()
    expect(page.locator(".sectionHeading")).to_contain_text("SLAM lost")
    button("Next frame").click()
    expect(page.locator(".sectionHeading")).to_contain_text("SLAM tracking")
    button("Results").click()
    button("Policy trials").click()
    with page.expect_download() as exported:
        button("120 trials").click()
    assert len(exported.value.path().read_text().splitlines()) == 121
    page.get_by_label("Scenario").select_option(index=1)
    expect(button("12 trials")).to_be_visible()
    button("Short drives").click()
    expect(page.locator("tbody tr")).to_have_count(6)
    uploader = page.locator("input[type=file]")
    uploader.set_input_files(
        {"name": "bad.jsonl", "mimeType": "text/plain", "buffer": b"{}"}
    )
    expect(page.get_by_role("alert")).to_be_visible()
    data = gzip.decompress(
        (root / "results/gazebo/highlands_drive/snapshots.jsonl.gz").read_bytes()
    )
    uploader.set_input_files(
        [
            {"name": "drive.jsonl", "mimeType": "text/plain", "buffer": data},
            {
                "name": "drive.jsonl.world",
                "mimeType": "application/json",
                "buffer": subprocess.check_output(
                    [root / "build/vd_world"],
                    cwd=root,
                    env={**os.environ, "VD_MAP": "highlands"},
                ),
            },
        ]
    )
    expect(page.locator("h1")).to_have_text("Foxglove Farm")
    expect(page.locator(".sub").first).to_contain_text("Imported")
    with page.expect_download() as exported:
        button("Export CSV").click()
    exported_rows = exported.value.path().read_text().splitlines()
    assert len(exported_rows) == 116
    assert "cross_track_m" in exported_rows[0]
    page.set_viewport_size({"width": 390, "height": 844})
    page.screenshot(path=str(build / "mobile.png"), full_page=True)
    assert page.evaluate("document.body.scrollWidth") <= 390
    assert not errors, errors
    assert len(urls) == 1, [u[:50] for u in urls]
    browser.close()
server.shutdown()
print("Telemetry checks passed")
