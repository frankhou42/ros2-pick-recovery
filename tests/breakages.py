"""Breaks the code on purpose, one place at a time, to see whether the tests notice.

    python3 tests/breakages.py            # the names
    python3 tests/breakages.py NAME       # apply one; the workflow "breakages" then runs the tests
"""

import sys
from pathlib import Path

SRC = Path(__file__).parents[1] / "src/cell"
TASK, MONITOR = "src/task.cpp", "include/cell/monitor.hpp"
BREAKAGES = {
    "heartbeat-noticed-late": (MONITOR, "double heartbeat = 0.35;", "double heartbeat = 3.0;"),
    "repeated-heartbeat-counts": (MONITOR, "heartbeat_ >= 0 && d[1] == counter_", "false"),
    "joint-value-without-sign": (MONITOR, "auto v = static_cast<int16_t>(", "auto v = static_cast<uint16_t>("),
    "heartbeat-ignored": (TASK, "|| !last_health_.heartbeat_ok) return", ") return"),
    "health-node-silence-ignored": (TASK, "Clock::now() - health_seen_ > 700ms ||", ""),
    "sensor-ignored": (TASK, "need_sensor && (!last_health_.sensor_ok || !last_block_)", "false"),
    "old-measurement-reused": (TASK, "if (p == Problem::sensor) return false;", ""),
    "arm-not-stopped": (TASK, "      auto noticed = now();\n      stop_arm();\n", "      auto noticed = now();\n"),
    "arm-not-stopped-at-the-end": (TASK, "} catch (const Stop& s) {\n      stop_arm();", "} catch (const Stop& s) {"),
    "empty-cup-not-noticed": (TASK, "if (!recovery_ || holds_) break;", "break;"),
    "lost-block-not-noticed": (TASK, "if (recovery_ && !holds_) throw", "if (false) throw"),
    "second-task-accepted": (TASK, "busy_.exchange(true) ? rclcpp_action::GoalResponse::REJECT",
                             "false ? rclcpp_action::GoalResponse::REJECT"),
    "server-silence-ignored": (TASK, "if (quiet > (recovery_ ? 1s : 15s)) return Problem::server;", "(void)quiet;"),
    "arm-ignores-cancel": ("src/arm_server.cpp", "        controller_->async_cancel_goal(handle);\n        done.wait_for(1s);\n", ""),
    "server-ready-too-early": ("src/arm_server.cpp", " || now().nanoseconds() == 0", ""),
    "server-ready-without-controller": ("src/arm_server.cpp",
                                        "    if (!controller_->action_server_is_ready()) return;\n", ""),
    "cup-holds-from-anywhere": ("scripts/cell_io.py", "if side > 0.018 or abs(gap) > 0.012:", "if False:"),
    "dashboard-shows-old-values-as-live": ("scripts/dashboard.py", "time.monotonic() - self.health_at < 1", "True"),
}  # fmt: skip


def main() -> None:
    if len(sys.argv) < 2:
        print("\n".join(BREAKAGES))
        return
    file, old, new = BREAKAGES[sys.argv[1]]
    path = SRC / file
    text = path.read_text()
    if text.count(old) != 1:
        sys.exit(f"{sys.argv[1]}: {text.count(old)} places instead of one")
    path.write_text(text.replace(old, new))


if __name__ == "__main__":
    main()
