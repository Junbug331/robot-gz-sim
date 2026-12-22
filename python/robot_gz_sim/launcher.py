"""Subprocess launcher wrapping scripts/run_gazebo_sim.sh with deterministic cleanup."""

from __future__ import annotations

import os
import signal
import subprocess
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator, Sequence

from .client import RobotSimClient
from .endpoints import canonical_robot_name, find_repo_root


class SimProcess:
    """Context manager that runs ``scripts/run_gazebo_sim.sh`` and cleans up on exit."""

    def __init__(
        self,
        robot: str = "trolley_cart",
        world: str = "basic/calibration_room.sdf",
        *,
        slot: int = 0,
        realism: str = "standard",
        seed: int = 42,
        headless: bool = True,
        gpu: str | None = None,
        enable_cameras: bool = False,
        enable_depth: bool = False,
        enable_sim_clock: bool = False,
        enable_arm: bool = False,
        enable_gripper: bool = False,
        wrist_camera: str | None = None,
        expose_ground_truth: bool = False,
        cpuset_cpus: str | None = None,
        image: str | None = None,
        extra_args: Sequence[str] = (),
        repo_root: str | Path | None = None,
        log_path: str | Path | None = None,
    ) -> None:
        self.robot = canonical_robot_name(robot)
        self.world = world
        self.slot = int(slot)
        self.realism = realism
        self.seed = int(seed)
        self.headless = headless
        self.gpu = gpu
        self.enable_cameras = enable_cameras
        self.enable_depth = enable_depth
        self.enable_sim_clock = enable_sim_clock
        self.enable_arm = enable_arm
        self.enable_gripper = enable_gripper
        self.wrist_camera = wrist_camera
        self.expose_ground_truth = expose_ground_truth
        self.cpuset_cpus = cpuset_cpus
        self.image = image
        self.extra_args = tuple(extra_args)
        self.log_path = Path(log_path) if log_path is not None else None

        root = Path(repo_root) if repo_root is not None else find_repo_root()
        if root is None or not (root / "scripts" / "run_gazebo_sim.sh").is_file():
            raise FileNotFoundError(
                "could not locate scripts/run_gazebo_sim.sh; pass repo_root=<robot-gz-sim path>"
            )
        self.repo_root = root
        self.proc: subprocess.Popen[bytes] | None = None
        self._log_file = None

    def build_command(self, *, dry_run: bool = False) -> list[str]:
        """Build the exact ``run_gazebo_sim.sh`` command list."""
        cmd = [
            str(self.repo_root / "scripts" / "run_gazebo_sim.sh"),
            "--headless" if self.headless else "--gui",
            "--robot",
            self.robot,
            "--world",
            self.world,
            "--slot",
            str(self.slot),
            "--realism",
            self.realism,
            "--seed",
            str(self.seed),
        ]
        if self.gpu:
            cmd.extend(["--gpu", self.gpu])
        if self.enable_cameras:
            cmd.append("--enable-cameras")
        if self.enable_depth:
            cmd.append("--enable-depth")
        if self.enable_sim_clock:
            cmd.append("--enable-sim-clock")
        if self.enable_arm:
            cmd.append("--enable-arm")
        if self.enable_gripper:
            cmd.append("--enable-gripper")
        if self.wrist_camera:
            cmd.extend(["--wrist-camera", self.wrist_camera])
        if self.expose_ground_truth:
            cmd.append("--expose-ground-truth")
        if self.cpuset_cpus:
            cmd.extend(["--cpuset-cpus", self.cpuset_cpus])
        if dry_run:
            cmd.append("--dry-run")
        cmd.extend(self.extra_args)
        return cmd

    def start(self) -> "SimProcess":
        if self.proc is not None:
            raise RuntimeError("SimProcess already started")
        env = os.environ.copy()
        if self.image:
            env["GAZEBO_SIM_IMAGE"] = self.image
        stdout_target = subprocess.DEVNULL
        stderr_target = subprocess.STDOUT
        if self.log_path is not None:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self._log_file = open(self.log_path, "wb")
            stdout_target = self._log_file
        self.proc = subprocess.Popen(
            self.build_command(),
            cwd=str(self.repo_root),
            env=env,
            stdout=stdout_target,
            stderr=stderr_target,
            start_new_session=True,
        )
        return self

    def is_running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def stop(self, timeout_s: float = 10.0) -> int | None:
        if self.proc is None:
            return None
        rc = self.proc.poll()
        if rc is None:
            try:
                self.proc.send_signal(signal.SIGTERM)
                rc = self.proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                rc = self.proc.wait(timeout=5.0)
        self.proc = None
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None
        return rc

    def __enter__(self) -> "SimProcess":
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()


@contextmanager
def launch_sim(
    robot: str = "trolley_cart",
    world: str = "basic/calibration_room.sdf",
    *,
    slot: int = 0,
    realism: str = "standard",
    seed: int = 42,
    headless: bool = True,
    gpu: str | None = None,
    enable_cameras: bool = False,
    enable_depth: bool = False,
    enable_sim_clock: bool = False,
    enable_arm: bool = False,
    enable_gripper: bool = False,
    wrist_camera: str | None = None,
    expose_ground_truth: bool = True,
    cpuset_cpus: str | None = None,
    image: str | None = None,
    extra_args: Sequence[str] = (),
    repo_root: str | Path | None = None,
    log_path: str | Path | None = None,
    ready_timeout_s: float = 45.0,
) -> Iterator[tuple[SimProcess, RobotSimClient]]:
    """Launch ``robot-gz-sim``, connect a ``RobotSimClient``, wait until ready, and clean up."""
    proc = SimProcess(
        robot=robot,
        world=world,
        slot=slot,
        realism=realism,
        seed=seed,
        headless=headless,
        gpu=gpu,
        enable_cameras=enable_cameras,
        enable_depth=enable_depth,
        enable_sim_clock=enable_sim_clock,
        enable_arm=enable_arm,
        enable_gripper=enable_gripper,
        wrist_camera=wrist_camera,
        expose_ground_truth=expose_ground_truth,
        cpuset_cpus=cpuset_cpus,
        image=image,
        extra_args=extra_args,
        repo_root=repo_root,
        log_path=log_path,
    )
    with proc:
        with RobotSimClient(
            robot=robot,
            slot=slot,
            subscribe_lidar_1=(canonical_robot_name(robot) in ("lifter_amr", "dual_lidar_amr", "arm_amr")),
            enable_cameras=enable_cameras,
            enable_depth=enable_depth,
            enable_sim_clock=enable_sim_clock,
            enable_arm=enable_arm,
            enable_gripper=enable_gripper,
            expose_ground_truth=expose_ground_truth,
        ) as client:
            client.wait_ready(
                timeout_s=ready_timeout_s,
                require_arm=enable_arm,
                require_gripper=enable_gripper,
                require_ground_truth=expose_ground_truth,
                require_sim_ready_flag=expose_ground_truth,
            )
            yield proc, client
