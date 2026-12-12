"""Exercise an idle ./sim lab through its live controls on the default Highlands map."""

from pathlib import Path
import os
import shutil

from playwright.sync_api import sync_playwright, expect

root = Path(__file__).resolve().parents[1]
with sync_playwright() as p:
    browser = p.chromium.launch(executable_path=shutil.which("chromium"), headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 1150})
    errors = []
    page.on(
        "response",
        lambda r: errors.append(r.url)
        if r.status >= 400 and "/chase/" in r.url
        else None,
    )
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto("http://127.0.0.1:" + os.environ.get("PORT", "3000") + "/lab")

    def button(name):
        return page.get_by_role("button", name=name, exact=True)

    def frame():
        return page.locator(".online .mono")

    def loaded():
        # A new live exposure can replace the src while decode() is pending.
        page.wait_for_function("""() => {
            const img = document.querySelector('.camera img')
            return img && img.complete && img.naturalWidth > 0
        }""")

    def chase_matches(sample):
        # A completed image can still be the previous exposure while Gazebo
        # catches up. Check both the decoded source and the on-screen label.
        page.wait_for_function(
            """stamp => {
                const img = document.querySelector('.camera img')
                return img && img.complete && img.naturalWidth > 0 &&
                    img.currentSrc.endsWith('/chase/' + stamp + '.jpg')
            }""", arg=sample["camera_ns"], timeout=15000
        )
        expect(page.get_by_label("Displayed camera frame")).to_have_text(
            f'Camera · {sample["frame"]}'
        )

    expect(frame()).to_contain_text("Frame 1", timeout=30000)
    loaded()
    for view in ["Left camera", "Right camera", "Depth preview", "Chase camera"]:
        page.get_by_label("Camera", exact=True).select_option(label=view)
        loaded()
    button("World model").click()
    expect(page.locator(".map")).to_have_count(2)
    button("Chase camera").click()
    goal = page.get_by_label("Destination", exact=True)
    goal.select_option("1")
    expect(page.locator("h1")).to_have_text("Valley Fuel")
    goal.select_option("0")
    expect(page.locator("h1")).to_have_text("Foxglove Farm")
    button("Step").click()
    expect(frame()).to_contain_text("Frame 2", timeout=20000)
    sample = page.request.get(page.url.replace("/lab", "/state")).json()
    chase_matches(sample)
    audit = sample["decision"]
    assert sum(audit["votes"].values()) == 13 and len(audit["inputs"]) == 18
    assert audit["length"] > 64 and sample["slam"]["depth"] > 0
    expect(page.locator(".ballot")).to_contain_text("/13")
    page.locator(".trace summary").click()
    expect(page.locator(".tracelist > div")).to_have_count(18)
    page.locator(".trace summary").click()
    button("Visual SLAM").click()
    expect(page.locator(".inspectionGrid")).to_contain_text(
        str(sample["slam"]["inliers"])
    )
    expect(page.locator(".inspectionGrid")).to_contain_text("Lane correction")
    loaded()
    button("Pathfinding").click()
    expect(page.get_by_label("Plot Cross-track error")).to_be_visible()
    expect(page.locator(".choices > div")).to_have_count(6)
    expect(page.locator(".choices .best")).to_have_count(1)
    button("Perception").click()
    expect(page.locator(".inspectionGrid")).to_contain_text("Occupied samples")
    button("Decisions").click()
    button("Start drive").click()
    expect(button("Pause")).to_be_visible(timeout=12000)
    expect(frame()).to_contain_text("00:06.", timeout=160000)
    loaded()
    page.screenshot(path=str(root / "build/highlands-live.png"))
    button("Pathfinding").click()
    page.screenshot(path=str(root / "build/highlands-plan.png"))
    button("Perception").click()
    page.screenshot(path=str(root / "build/highlands-perception.png"))
    button("Visual SLAM").click()
    loaded()
    page.screenshot(path=str(root / "build/highlands-slam.png"))
    button("Decisions").click()
    expect(page.locator(".pill")).to_have_text("Arrived", timeout=180000)
    expect(button("Start drive")).to_be_visible(timeout=12000)
    chase_matches(page.request.get(page.url.replace("/lab", "/state")).json())
    print(page.locator(".summary").inner_text(), frame().inner_text(), flush=True)
    page.screenshot(path=str(root / "build/highlands-finish.png"), full_page=True)
    button("Save replay").click()
    expect(page.get_by_label("Replay timeline")).to_be_visible()
    with page.expect_download() as pending:
        button("Export CSV").click()
    print(pending.value.suggested_filename, flush=True)
    button("Test drive").click()
    assert not errors, errors
    browser.close()
