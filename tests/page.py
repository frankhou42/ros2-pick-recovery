"""Opens the live page in a real browser while the cell runs, breaks things, and looks.

    make page     # starts the cell in a container called pick-cell first
"""

import subprocess
import sys

from playwright.sync_api import expect, sync_playwright


def ros(*args: str) -> str:
    r = subprocess.run(["docker", "exec", "pick-cell", "/run.sh", "ros2", *args],
                       capture_output=True, text=True, timeout=120)  # fmt: skip
    return r.stdout + r.stderr


def fault(kind: str, seconds: int) -> None:
    # -w 3: the device, the cup and the page all listen. Without it, some could miss the message.
    ros("topic", "pub", "--once", "-w", "3", "/fault", "cell_interfaces/msg/Fault",
        f"{{kind: {kind}, seconds: {seconds}}}")  # fmt: skip


with sync_playwright() as p:
    page = p.chromium.launch().new_page(viewport={"width": 1000, "height": 900})
    wrong = []
    page.on("pageerror", lambda e: wrong.append(str(e)))
    for _ in range(90):  # Gazebo needs a while
        try:
            page.goto("http://127.0.0.1:8090")
            break
        except Exception:
            page.wait_for_timeout(1000)
    expect(page.locator("#heartbeat")).to_have_text("✓ operational", timeout=120_000)
    expect(page.locator("#link")).to_have_text("✓ live")
    expect(page.locator("#sensor")).to_have_text("✓ sees the block")
    expect(page.locator("#joints tr")).to_have_count(6)
    before = page.locator("#joints").inner_text()

    task = subprocess.Popen(["docker", "exec", "pick-cell", "/run.sh", "ros2", "action", "send_goal",
                             "/pick_place", "cell_interfaces/action/PickPlace", "{}"],
                            stdout=subprocess.PIPE, text=True)  # fmt: skip
    expect(page.locator("#step")).to_have_text("carry", timeout=60_000)
    expect(page.locator("#holding")).to_have_text("the cup holds the block")
    fault("heartbeat", 6)
    expect(page.locator("#heartbeat")).to_have_text("✗ lost", timeout=20_000)
    expect(page.locator("#old")).to_have_text(" (last known values)")
    page.screenshot(path=sys.argv[1] if len(sys.argv) > 1 else "page.png")
    expect(page.locator("#heartbeat")).to_have_text("✓ operational", timeout=20_000)
    expect(page.locator("#step")).to_have_text("placed", timeout=60_000)
    assert "placed" in task.communicate(timeout=30)[0]
    assert page.locator("#joints").inner_text() != before
    fault("sensor", 4)
    expect(page.locator("#sensor")).to_have_text("✗ silent", timeout=20_000)
    expect(page.locator("#events")).to_contain_text("sensor is back", timeout=20_000)

    # Without the health node, the last values must not look alive.
    subprocess.run(["docker", "exec", "pick-cell", "pkill", "-STOP", "-f", "lib/cell/health"])
    expect(page.locator("#link")).to_have_text("✗ no health data", timeout=10_000)
    expect(page.locator("#heartbeat")).to_have_text("✗ lost")
    subprocess.run(["docker", "exec", "pick-cell", "pkill", "-CONT", "-f", "lib/cell/health"])
    expect(page.locator("#link")).to_have_text("✓ live", timeout=10_000)
    subprocess.run(["docker", "stop", "-t", "3", "pick-cell"], stdout=subprocess.DEVNULL)
    expect(page.locator("#link")).to_have_text("✗ connection lost", timeout=20_000)
    assert not wrong, wrong
print("the page shows everything")
