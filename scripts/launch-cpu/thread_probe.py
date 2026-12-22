"""Build the sidecar command or summarize its stdout. No network access."""
import json
from pathlib import Path
import re
import shlex
import sys


def script(js, binary):
    """js includes id and runs. Preserve launch.js's new-instance guard and timing."""
    marker = "    const returned = elapsed()"
    guard = "if (!pid || existing.includes(pid))"
    if js.count(marker) != 1 or guard not in js.partition(marker)[0]:
        raise ValueError("launch.js changed: review the fresh PID guard")
    # Do not wait for the final launch record. Use the launcher's original
    # monotonic start, so process creation and pipe latency remain visible.
    body = js.replace(marker, marker + """
    console.log('main_begin',epoch,pid,Math.round(start*1000000))""")
    return ("osascript -l JavaScript <<'PROGRAM' 2>&1 | " +
            shlex.quote(str(binary)) + "\n" + body + "\nPROGRAM\n")


def summarize(launch, rows):
    epoch, pid, returned, _, launched, visible, _ = launch
    if not 0 <= returned <= launched < visible:
        raise ValueError("incomplete or unordered launch")
    if len({r[0] for r in rows}) != 1:
        raise ValueError("missing or changing launch thread")
    for a, b in zip(rows, rows[1:]):
        if b[1] <= a[1] or b[2] < a[2] or b[3] < a[3]:
            raise ValueError("non-monotonic sample or CPU counters")
    # Never interpolate over first-window or launch-complete boundaries.
    rows = [r for r in rows if launched * 1000 <= r[1] <= visible * 1000]
    if len(rows) < 2:
        raise ValueError("no coverage of launch-complete to first window")
    first, last = rows[0], rows[-1]
    span = last[1] - first[1]
    user = (last[2] - first[2]) / 1e6
    system = (last[3] - first[3]) / 1e6
    gaps = [b[1] - a[1] for a, b in zip(rows, rows[1:])]
    # TH_RUN includes both on-CPU and runnable. A flat CPU counter over
    # consecutive TH_RUN samples is a clue only. Never count sleep as queueing
    # or call wall minus CPU "scheduler wait". Recount may update in bursts.
    flat = [gap for a, b, gap in zip(rows, rows[1:], gaps)
            if gap <= 15000 and a[4] == b[4] == 1 and a[2:4] == b[2:4]]
    return dict(epoch_ms=epoch, pid=pid, first_tid=first[0], samples=len(rows),
                launched_ms=launched, visible_ms=visible,
                sampled_from_ms=first[1]/1000, sampled_to_ms=last[1]/1000,
                covered_ms=span/1000, max_gap_ms=max(gaps)/1000,
                max_read_us=max(r[6] for r in rows),
                user_ms=round(user, 3), system_ms=round(system, 3),
                cpu_ms=round(user + system, 3),
                run_or_running_samples=sum(r[4] == 1 for r in rows),
                waiting_samples=sum(r[4] in (3, 4) for r in rows),
                flat_run_pairs=len(flat), scheduler_wait_ms=None,
                partial=max(first[1]-launched*1000, visible*1000-last[1], *gaps) > 20000)


def report(log):
    result, pending = [], {}
    for line in log.splitlines():
        if not re.match(r"^(main_begin|maincpu|maincpu_error|launch) ", line):
            continue
        token, *fields = line.split()
        data = tuple(map(int, fields))
        key = data[:2]
        if token == "main_begin":
            if key in pending:
                raise ValueError("duplicate launch marker")
            pending[key] = []
        elif token == "maincpu_error":
            raise ValueError(f"libproc or uptime error for {key}: {data[2]}")
        elif key not in pending:
            raise ValueError("missing matching launch marker")
        elif token == "maincpu":
            if len(data) != 9:
                raise ValueError("truncated sample")
            pending[key].append(data[2:])
        else:
            result.append(summarize(data, pending.pop(key)))
    if pending or not result:
        raise ValueError("missing completed trial")
    return result


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "script":
        js = "const id = 'com.apple.systempreferences'\nconst runs = 1\n"
        print(script(js + Path(sys.argv[2]).read_text(encoding="utf8"), sys.argv[3]), end="")
    elif len(sys.argv) == 2:
        print(json.dumps(report(Path(sys.argv[1]).read_text(encoding="utf8")), indent=2))
    else:
        raise SystemExit("thread_probe.py LOG | script LAUNCH_JS DEVICE_BINARY")
