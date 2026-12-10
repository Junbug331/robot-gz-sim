"""Standalone stdlib process teardown helpers for sim/robot-gz-sim scripts.

Provides deterministic SIGTERM -> wait -> stack-dump -> SIGKILL + reap handling
for spawned subprocesses (stop_process) and pidfd-guarded cmdline-verified
termination for stray processes (stop_stray), with zero external dependencies.
"""

from dataclasses import dataclass
import os
import select
import signal
import subprocess
import time
from typing import Optional

STOP_WAIT_S = 15.0
STACK_DUMP_TIMEOUT_S = 60.0


@dataclass(frozen=True)
class ProcessExit:
    pid: int
    status: int
    elapsed_s: float
    timed_out: bool
    failure: Optional[str]


def signal_name(number: int) -> str:
    try:
        return signal.Signals(number).name
    except ValueError:
        return f"signal {number}"


def describe_status(status: int) -> str:
    return f"died of {signal_name(-status)}" if status < 0 else f"exited with status {status}"


def process_cwd(pid: int) -> Optional[str]:
    try:
        return os.readlink(f"/proc/{pid}/cwd")
    except OSError:
        return None


def thread_table(pid: int) -> list[str]:
    """One line per thread of a live process: tid, name, state, and wchan."""
    lines: list[str] = []
    try:
        tids = sorted(os.listdir(f"/proc/{pid}/task"), key=int)
    except OSError as error:
        return [f"/proc/{pid}/task unreadable: {error}"]
    for tid in tids:
        fields: dict[str, str] = {}
        for key in ("comm", "wchan", "stat"):
            try:
                with open(f"/proc/{pid}/task/{tid}/{key}", encoding="utf-8", errors="replace") as fh:
                    fields[key] = fh.read().strip()
            except OSError:
                fields[key] = "?"
        state = fields["stat"].rsplit(")", 1)[-1].split()[0] if ")" in fields["stat"] else "?"
        lines.append(f"tid {tid} {fields['comm']!r} state {state} wchan {fields['wchan']}")
    return lines


def write_stack_dump(pid: int, name: str) -> str:
    """Write thread state (and gdb backtraces if available) to hang_<pid>.txt in the child's cwd."""
    directory = process_cwd(pid)
    if directory is None:
        return f"no stack dump: /proc/{pid}/cwd unreadable"
    path = os.path.join(directory, f"hang_{pid}.txt")
    with open(path, "w", encoding="utf-8") as out:
        out.write(f"{name} pid {pid}: threads after {STOP_WAIT_S:.0f} s without exiting\n")
        out.write("\n".join(thread_table(pid)) + "\n\n")
        try:
            gdb = subprocess.run(
                ["gdb", "-p", str(pid), "-batch", "-nx", "-ex", "thread apply all bt"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=STACK_DUMP_TIMEOUT_S,
                check=False,
            )
            out.write(gdb.stdout)
        except (OSError, subprocess.TimeoutExpired) as error:
            out.write(f"gdb gave no stacks: {error}\n")
    return path


def stop_process(
    process: subprocess.Popen,
    name: Optional[str] = None,
    expect_status: int = 0,
    stop_signal: int = signal.SIGTERM,
) -> ProcessExit:
    """Signal a spawned subprocess, wait STOP_WAIT_S, dump threads + SIGKILL on hang, and always reap."""
    if not name:
        raw_arg = process.args[0] if isinstance(process.args, (list, tuple)) else process.args
        name = os.path.basename(str(raw_arg))
    stop_name = signal_name(stop_signal)
    elapsed_s, timed_out, dump = 0.0, False, None
    if process.poll() is None:
        signalled = time.monotonic()
        process.send_signal(stop_signal)
        try:
            process.wait(timeout=STOP_WAIT_S)
        except subprocess.TimeoutExpired:
            timed_out = True
            dump = write_stack_dump(process.pid, name)
            process.kill()
            process.wait()
        elapsed_s = time.monotonic() - signalled
        when = f"{elapsed_s:.2f} s after {stop_name}"
    else:
        when = "on its own, before the teardown"
    status = process.returncode
    print(
        f"[process_guard] {name} pid {process.pid} {describe_status(status)} {when} "
        f"(declared: {describe_status(expect_status)})",
        flush=True,
    )
    if timed_out:
        failure = (
            f"{name} pid {process.pid} was still running {STOP_WAIT_S:.0f} s after {stop_name}, "
            f"and was killed; its threads: {dump}"
        )
    elif status != expect_status:
        failure = (
            f"{name} pid {process.pid} {describe_status(status)} {when}; "
            f"expected '{describe_status(expect_status)}'"
        )
    else:
        failure = None
    return ProcessExit(process.pid, status, elapsed_s, timed_out, failure)


def runs_command(pid: int, command: list[str]) -> bool:
    """True when process `pid`'s /proc/<pid>/cmdline ends with `command`."""
    if not command:
        return False
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as fh:
            arguments = fh.read().decode(errors="replace").split("\0")[:-1]
    except OSError:
        return False
    return arguments[-len(command) :] == command


def exits_within(pidfd: int, timeout_s: float) -> bool:
    """True when the process referenced by `pidfd` exits within `timeout_s`."""
    poller = select.poll()
    poller.register(pidfd, select.POLLIN)
    return bool(poller.poll(timeout_s * 1000))


def stop_stray(pid: int, command: list[str], name: str, wait_s: Optional[float] = None) -> Optional[str]:
    """Terminate an unowned process matching `command` via pidfd: SIGTERM, then SIGKILL after `wait_s`."""
    wait_s = STOP_WAIT_S if wait_s is None else wait_s
    try:
        pidfd = os.pidfd_open(pid)
    except ProcessLookupError:
        print(f"[process_guard] {name} pid {pid} had already ended", flush=True)
        return None
    try:
        if not runs_command(pid, command):
            print(f"[process_guard] {name} pid {pid} no longer runs {command[0]}: not signalled", flush=True)
            return None
        try:
            signal.pidfd_send_signal(pidfd, signal.SIGTERM)
        except ProcessLookupError:
            print(f"[process_guard] {name} pid {pid} ended before SIGTERM", flush=True)
            return None
        if exits_within(pidfd, wait_s):
            print(f"[process_guard] {name} pid {pid} ended on SIGTERM", flush=True)
            return None
        signal.pidfd_send_signal(pidfd, signal.SIGKILL)
        outcome = "SIGKILL ended it" if exits_within(pidfd, wait_s) else "it outlived SIGKILL too"
        failure = f"{name} pid {pid} was still running {wait_s:g} s after SIGTERM; {outcome}"
        print(f"[process_guard] {failure}", flush=True)
        return failure
    finally:
        os.close(pidfd)
