#!/usr/bin/env python3
"""Capture and compare GP107 CUDA control requests on an already bound GPU."""

import argparse
import json
import os
from pathlib import Path
import re
import shlex
import signal
from statistics import median
import subprocess
import tempfile


CONTROLS = {
    "clock": (0x2080200A, 8, 2),
    "debugger": (0x83DE0309, 4, 1),
    "preemption": (0x20801210, 32, 1),
}

TRACE = r"""
tracepoint:sched:sched_process_fork
/args->parent_pid == cpid || @workload[args->parent_pid]/
{
    @workload[args->child_pid] = 1;
}

tracepoint:sched:sched_process_exit
/@workload[tid]/
{
    delete(@workload[tid]);
}

tracepoint:syscalls:sys_enter_ioctl
/(tid == cpid || @workload[tid]) && comm == COMM &&
 (args->cmd == 0xc030462b || args->cmd == 0xc020462b || args->cmd == 0xc0104629)/
{
    $top = args->arg;
    if (args->cmd == 0xc0104629 || *(uint32 *)uptr($top + 12) == 0xa06c) {
        @group_ioctl[tid] = $top;
        @group_command[tid] = args->cmd;
    }
}

tracepoint:syscalls:sys_exit_ioctl
/@group_ioctl[tid]/
{
    $top = @group_ioctl[tid];
    $command = @group_command[tid];
    $client = *(uint32 *)uptr($top);
    $handle = *(uint32 *)uptr($top + 8);
    $offset = $command == 0xc030462b ? 40 : $command == 0xc020462b ? 28 : 12;
    if (args->ret == 0 && *(uint32 *)uptr($top + $offset) == 0) {
        if ($command == 0xc0104629) {
            delete(@groups[pid, $client, $handle]);
        } else {
            @groups[pid, $client, $handle] = 1;
        }
    }
    delete(@group_ioctl[tid]);
    delete(@group_command[tid]);
}

tracepoint:syscalls:sys_enter_ioctl
/(tid == cpid || @workload[tid]) && comm == COMM && args->cmd == 0xc020462a/
{
    $top = args->arg;
    $method = *(uint32 *)uptr($top + 8);
    $size = *(uint32 *)uptr($top + 24);
    if (($method == 0x2080200a && $size == 8) ||
        ($method == 0x83de0309 && $size == 4) ||
        ($method == 0x20801210 && $size == 32)) {
        @requests[tid] = $top;
        $params = *(uint64 *)uptr($top + 16);
        $group = 0;
        if ($method == 0x20801210) {
            $client = *(uint32 *)uptr($top);
            $handle = *(uint32 *)uptr($params + 4);
            $group = @groups[pid, $client, $handle];
        }
        printf("gp107-control request %u 0x%x group=%u %rx\n",
               tid, $method, $group, buf(uptr($params), $size));
    }
}

tracepoint:syscalls:sys_exit_ioctl
/@requests[tid]/
{
    $top = @requests[tid];
    $method = *(uint32 *)uptr($top + 8);
    $size = *(uint32 *)uptr($top + 24);
    $params = *(uint64 *)uptr($top + 16);
    printf("gp107-control reply %u 0x%x %d 0x%x %rx\n", tid, $method, args->ret,
           *(uint32 *)uptr($top + 28), buf(uptr($params), $size));
    delete(@requests[tid]);
}

tracepoint:syscalls:sys_enter_ioctl
/(tid == cpid || @workload[tid]) && comm == COMM && args->cmd == 0xc030462b && *(uint32 *)uptr(args->arg + 12) == 0x83de/
{
    $top = args->arg;
    $params = *(uint64 *)uptr($top + 16);
    printf("gp107 debugger allocation client=0x%x parent=0x%x handle=0x%x params=%rx\n",
           *(uint32 *)uptr($top), *(uint32 *)uptr($top + 4),
           *(uint32 *)uptr($top + 8), buf(uptr($params), 12));
}

END
{
    clear(@groups);
    clear(@workload);
}
"""


def parse_capture(output):
    pending = {}
    records = {}
    for line in output.splitlines():
        if not line.startswith("gp107-control "):
            continue
        _, direction, thread, method, payload = line.split(maxsplit=4)
        method = int(method, 16)
        if direction == "request":
            if thread in pending:
                raise ValueError(f"overlapping calls on thread {thread}")
            group = None
            if payload.startswith("group="):
                tag, payload = payload.split(maxsplit=1)
                group = tag == "group=1"
            pending[thread] = (method, decode(payload), group)
        else:
            result, status, reply = payload.split(maxsplit=2)
            call = pending.pop(thread, None)
            if call is None or call[0] != method:
                raise ValueError(f"mismatched reply for ioctl {method:#x}")
            row = {
                "request": call[1],
                "reply": decode(reply),
                "result": int(result),
                "status": int(status, 16),
            }
            if method == CONTROLS["preemption"][0] and call[2] is not None:
                row["target_is_group"] = call[2]
            records.setdefault(f"{method:#x}", []).append(row)
    if pending:
        raise ValueError("capture stopped with pending requests")
    return records


def decode(payload):
    # bpftrace's %rx formats each byte with a backslash-x prefix.
    return bytes.fromhex(payload.replace(r"\x", "").replace(" ", "")).hex()


def capture(args):
    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if not command:
        raise ValueError("a CUDA workload is required after --")
    args.output.unlink(missing_ok=True)
    args.log.write_text("")
    with tempfile.TemporaryDirectory(prefix="nv-gp107-") as temp:
        program = Path(temp) / "trace.bt"
        program.write_text(TRACE.replace("COMM", json.dumps(args.comm)))
        wrapper = Path(temp) / "workload"
        workload_status = Path(temp) / "workload-status"
        # bpftrace can exit successfully even when its workload fails.
        wrapper.write_text(
            "#!/bin/sh\n(exec "
            + shlex.join(command)
            + ")\nresult=$?\n"
            + f"printf '%s\\n' \"$result\" > {shlex.quote(str(workload_status))}\n"
            + 'exit "$result"\n'
        )
        wrapper.chmod(0o700)
        with args.log.open("w") as trace:
            run = subprocess.Popen(
                ["bpftrace", "-c", f"/bin/sh {wrapper}", str(program)],
                stdout=trace,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                run.wait(timeout=45)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
                try:
                    os.killpg(run.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    run.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    pass
                # A blocked workload can retain stdout after the tracer exits.
                # A file keeps the partial trace without waiting for pipe EOF.
                if isinstance(error, KeyboardInterrupt):
                    raise
                raise ValueError(f"CUDA trace timed out, see {args.log}") from error
        output = args.log.read_text()
        if (
            run.returncode
            or not workload_status.is_file()
            or workload_status.read_text().strip() != "0"
            or args.success not in output.splitlines()
        ):
            raise ValueError(f"CUDA trace failed, see {args.log}")
    args.output.write_text(json.dumps(parse_capture(output), indent=2) + "\n")


def comparable_preemption(expected, actual):
    if not any("target_is_group" in row for row in expected + actual):
        return expected, actual

    def remove_handle(row):
        request, reply = row["request"], row["reply"]
        handle = request[8:16]
        if not row.get("target_is_group") or handle == "00000000" or handle != reply[8:16]:
            raise ValueError("preemption target was not verified as a live channel group")
        return {
            **row,
            "request": request[:8] + "00000000" + request[16:],
            "reply": reply[:8] + "00000000" + reply[16:],
        }

    return [remove_handle(row) for row in expected], [remove_handle(row) for row in actual]


def compare(args):
    nvidia = json.loads(args.nvidia.read_text())
    candidate = json.loads(args.candidate.read_text())
    for name in args.control or CONTROLS:
        method, size, count = CONTROLS[name]
        expected = nvidia.get(f"{method:#x}", [])
        actual = candidate.get(f"{method:#x}", [])
        if len(expected) != count or any(row["result"] or row["status"] for row in expected):
            raise ValueError(f"NVIDIA's driver failed the {name} baseline")
        for row in expected + actual:
            if len(row["request"]) != size * 2 or len(row["reply"]) != size * 2:
                raise ValueError(f"incomplete bytes for {name}")
        left, right = comparable_preemption(expected, actual) if name == "preemption" else (expected, actual)
        if left != right:
            raise ValueError(f"{name} differs from NVIDIA's driver: expected {expected!r}, got {actual!r}")
        print(f"PASS {name} ({count} calls)")


def measured_clock(path):
    output = path.read_text()
    samples = re.findall(
        r"^GPU clock sample (\d+) cycles=(\d+) ns=(\d+) MHz=\d+\.\d+$",
        output,
        re.MULTILINE,
    )
    if (
        "GPU returned 42 (expected 42)" not in output.splitlines()
        or [int(index) for index, _, _ in samples] != list(range(1, 6))
    ):
        raise ValueError(f"incomplete CUDA clock benchmark in {path}")
    rates = []
    for _, cycles, nanoseconds in samples:
        if int(cycles) == 0 or int(nanoseconds) < 4_000_000:
            raise ValueError(f"invalid clock sample in {path}")
        rates.append(int(cycles) * 1000 / int(nanoseconds))
    return median(rates)


def compare_clocks(args):
    nvidia = measured_clock(args.nvidia)
    candidate = measured_clock(args.candidate)
    difference = abs(candidate - nvidia) / nvidia
    results = f"nvidia={nvidia:.3f} MHz candidate={candidate:.3f} MHz"
    if difference > 0.05:
        raise ValueError(f"SM clock differs by {difference:.1%} ({results})")
    print(f"PASS measured SM clock ({results})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    trace = commands.add_parser("capture")
    trace.add_argument("--comm", default="cuda-smoke")
    trace.add_argument("--success", default="GPU returned 42 (expected 42)")
    trace.add_argument("--log", type=Path, required=True)
    trace.add_argument("output", type=Path)
    trace.add_argument("command", nargs=argparse.REMAINDER)
    trace.set_defaults(run=capture)
    diff = commands.add_parser("compare")
    diff.add_argument("nvidia", type=Path)
    diff.add_argument("candidate", type=Path)
    diff.add_argument("--control", choices=CONTROLS, action="append")
    diff.set_defaults(run=compare)
    clocks = commands.add_parser("compare-clocks")
    clocks.add_argument("nvidia", type=Path)
    clocks.add_argument("candidate", type=Path)
    clocks.set_defaults(run=compare_clocks)
    args = parser.parse_args()
    try:
        args.run(args)
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
