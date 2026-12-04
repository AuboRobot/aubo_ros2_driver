#!/usr/bin/env python3
"""AUBO A3_L 一键启动驱动并执行 a3_preset_cycle 真机/mock 测试脚本。

默认参数对应 2026-12-03 本机 A3_L (ARCS 5.0.0-alpha.31) 实测最优无队列满配置：
  servo_mode:=5, update_rate:=175, servo_period:=auto,
  tcp_speed_limit_enabled:=true, tcp_tool_offset_max_m:=0.0
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import select
import shlex
import signal
import subprocess
import sys
import threading
import time


IGNORED_SHUTDOWN_PATTERNS = (
    "WebSocket is not connected, reconnecting...",
    "controller_manager.pal_statistics",
    "user interrupted with ctrl-c",
    "RTDE client recv package failed: Operation aborted.",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="一键启动 aubo_control.launch.py 并运行 a3_preset_cycle，结束自动优雅停机并输出验收摘要。"
    )
    parser.add_argument("--aubo-type", default="aubo_A3_L", help="机械臂型号（默认: aubo_A3_L）")
    parser.add_argument("--robot-ip", default="127.0.0.1", help="控制柜 IP（默认: 127.0.0.1）")
    parser.add_argument("--robot-name", default="rob1", help="机器人名称（默认: rob1）")
    parser.add_argument("--update-rate", type=int, default=175, help="控制频率 Hz（默认: 175；保守余量可用 150 或 170）")
    parser.add_argument("--servo-period", default="auto", help="servoJoint 周期 t（默认: auto）")
    parser.add_argument("--servo-mode", type=int, default=5, choices=range(1, 8), help="伺服模式 1..7（默认: 5）")
    parser.add_argument("--cycles", type=int, default=2, help="循环圈数，0 表示持续循环（默认: 2）")
    parser.add_argument(
        "--tcp-speed-limit-enabled",
        choices=("true", "false"),
        default="true",
        help="是否启用 A3 TCP 限速保护（默认: true）",
    )
    parser.add_argument(
        "--tcp-tool-offset-max-m",
        type=float,
        default=0.0,
        help="最大工具偏置 m（默认: 0.0）",
    )
    parser.add_argument(
        "--use-fake-hardware",
        choices=("true", "false"),
        default="false",
        help="是否使用 mock 硬件（默认: false，即真机）",
    )
    parser.add_argument(
        "--workspace",
        default="",
        help="ROS 2 工作区根目录（含 install/setup.bash）；留空时自动检测 ~/ws_jazzy",
    )
    parser.add_argument(
        "--ros-setup",
        default="/opt/ros/jazzy/setup.bash",
        help="ROS 2 发行版 setup.bash 路径（默认: /opt/ros/jazzy/setup.bash）",
    )
    parser.add_argument(
        "--log-file",
        default="",
        help="驱动日志保存路径（默认: /tmp/a3_preset_cycle_m<mode>_<rate>hz.log）",
    )
    parser.add_argument("--ready-timeout", type=float, default=20.0, help="等待驱动就绪超时秒数（默认: 20）")
    parser.add_argument(
        "--cycle-timeout",
        type=float,
        default=0.0,
        help="轨迹循环超时秒数；0 表示按圈数自动计算（cycles=0 时不限超时）",
    )
    return parser.parse_args()


def resolve_workspace_setup(workspace_arg: str) -> Path:
    candidates: list[Path] = []
    if workspace_arg:
        ws = Path(workspace_arg).expanduser()
        candidates.append(ws if ws.name == "setup.bash" else ws / "install" / "setup.bash")
    else:
        candidates.append(Path.home() / "ws_jazzy" / "install" / "setup.bash")
        here = Path(__file__).resolve()
        for parent in here.parents:
            candidates.append(parent / "install" / "setup.bash")

    for path in candidates:
        if path.is_file():
            return path
    checked = ", ".join(str(p) for p in candidates)
    raise FileNotFoundError(f"未找到工作区 install/setup.bash（已检查: {checked}），请通过 --workspace 指定。")


def check_no_existing_driver() -> None:
    proc = subprocess.run(
        ["pgrep", "-af", "aubo_ros2_control_node"],
        capture_output=True,
        text=True,
        check=False,
    )
    lines = [l.strip() for l in proc.stdout.splitlines() if l.strip()]
    if lines:
        raise RuntimeError(
            "检测到已有 aubo_ros2_control_node 正在运行，已中止以避免双驱动冲突：\n  "
            + "\n  ".join(lines)
        )


def stop_process_gracefully(proc: subprocess.Popen[str] | None, name: str, timeout: float = 15.0) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        print(f"[WARN] {name} 未在 {timeout:.0f}s 内退出，发送 SIGTERM...", flush=True)
        try:
            proc.terminate()
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            print(f"[WARN] {name} 仍未退出，强制 SIGKILL。", flush=True)
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    except ProcessLookupError:
        pass


def main() -> int:
    args = parse_args()
    if args.cycles < 0:
        print("[ERROR] --cycles 必须 >= 0", file=sys.stderr)
        return 2
    if not (25 <= args.update_rate <= 500):
        print("[ERROR] --update-rate 必须在 25..500 之间", file=sys.stderr)
        return 2

    try:
        ws_setup = resolve_workspace_setup(args.workspace)
        check_no_existing_driver()
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 2

    log_path = Path(
        args.log_file or f"/tmp/a3_preset_cycle_m{args.servo_mode}_{args.update_rate}hz.log"
    ).expanduser()

    setup_cmd = f"source {shlex.quote(args.ros_setup)} && source {shlex.quote(str(ws_setup))}"
    launch_cmd = (
        f"{setup_cmd} && exec ros2 launch aubo_ros2_driver aubo_control.launch.py "
        f"aubo_type:={shlex.quote(args.aubo_type)} "
        f"robot_ip:={shlex.quote(args.robot_ip)} "
        f"robot_name:={shlex.quote(args.robot_name)} "
        f"use_fake_hardware:={args.use_fake_hardware} "
        f"launch_rviz:=false "
        f"update_rate:={args.update_rate} "
        f"servo_period:={shlex.quote(args.servo_period)} "
        f"servo_mode:={args.servo_mode} "
        f"tcp_speed_limit_enabled:={args.tcp_speed_limit_enabled} "
        f"tcp_tool_offset_max_m:={args.tcp_tool_offset_max_m}"
    )
    cycle_cmd = (
        f"{setup_cmd} && exec ros2 run aubo_ros2_driver a3_preset_cycle "
        f"--ros-args -p cycles:={args.cycles}"
    )

    is_real = args.use_fake_hardware == "false"
    ready_marker = (
        f"Servo mode select {args.servo_mode} enabled."
        if is_real
        else "Configured and activated joint_trajectory_controller"
    )

    print(
        f"[INFO] 启动驱动: mode={args.servo_mode}, update_rate={args.update_rate} Hz, "
        f"servo_period={args.servo_period}, fake={args.use_fake_hardware}, cycles={args.cycles}",
        flush=True,
    )
    print(f"[INFO] 驱动日志: {log_path}", flush=True)

    launch_proc: subprocess.Popen[str] | None = None
    cycle_proc: subprocess.Popen[str] | None = None
    interrupted = False

    def handle_signal(signum: int, _frame: object) -> None:
        nonlocal interrupted
        interrupted = True
        print(f"\n[WARN] 收到信号 {signum}，正在取消轨迹并关闭驱动...", flush=True)
        if cycle_proc is not None and cycle_proc.poll() is None:
            try:
                cycle_proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    cycle_rc = -1
    elapsed = 0.0
    drain_thread: threading.Thread | None = None

    with log_path.open("w", encoding="utf-8", buffering=1) as logf:
        try:
            launch_proc = subprocess.Popen(
                ["bash", "-lc", launch_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            assert launch_proc.stdout is not None

            ready = False
            deadline = time.monotonic() + args.ready_timeout
            while time.monotonic() < deadline and not interrupted:
                remaining = max(0.0, deadline - time.monotonic())
                rlist, _, _ = select.select([launch_proc.stdout], [], [], min(0.2, remaining))
                if not rlist:
                    if launch_proc.poll() is not None:
                        break
                    continue
                line = launch_proc.stdout.readline()
                if not line:
                    break
                logf.write(line)
                if "Cyclic timing:" in line or "A3 TCP" in line:
                    print(f"[DRIVER] {line.strip()}", flush=True)
                if ready_marker in line:
                    print(f"[DRIVER] {line.strip()}", flush=True)
                    ready = True
                    break

            if not ready:
                print(
                    f"[ERROR] 未在 {args.ready_timeout:.1f}s 内等到驱动就绪标记: {ready_marker!r}，请查看 {log_path}",
                    file=sys.stderr,
                    flush=True,
                )
                return 1

            def drain_launch_log() -> None:
                assert launch_proc is not None and launch_proc.stdout is not None
                for line in launch_proc.stdout:
                    logf.write(line)

            drain_thread = threading.Thread(target=drain_launch_log, daemon=True)
            drain_thread.start()

            print(f"[INFO] 驱动就绪，开始运行 a3_preset_cycle (cycles={args.cycles})...", flush=True)
            t0 = time.monotonic()
            cycle_proc = subprocess.Popen(
                ["bash", "-lc", cycle_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            assert cycle_proc.stdout is not None

            timeout_s: float | None
            if args.cycle_timeout > 0:
                timeout_s = args.cycle_timeout
            elif args.cycles == 0:
                timeout_s = None
            else:
                timeout_s = max(45.0, args.cycles * 15.0 + 15.0)

            def stream_cycle_output() -> None:
                assert cycle_proc is not None and cycle_proc.stdout is not None
                for line in cycle_proc.stdout:
                    print(line, end="", flush=True)

            cycle_stream = threading.Thread(target=stream_cycle_output, daemon=True)
            cycle_stream.start()

            try:
                cycle_rc = cycle_proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                print(f"[ERROR] a3_preset_cycle 超时（>{timeout_s:.1f}s），正在取消...", file=sys.stderr, flush=True)
                stop_process_gracefully(cycle_proc, "a3_preset_cycle", timeout=5.0)
                cycle_rc = 124
            finally:
                cycle_stream.join(timeout=2.0)
                elapsed = time.monotonic() - t0
        finally:
            stop_process_gracefully(cycle_proc, "a3_preset_cycle", timeout=5.0)
            stop_process_gracefully(launch_proc, "aubo_control.launch.py", timeout=15.0)
            if drain_thread is not None:
                drain_thread.join(timeout=3.0)

    log_text = log_path.read_text(encoding="utf-8", errors="replace")
    lines = log_text.splitlines()
    timings = [l.strip() for l in lines if "Cyclic timing:" in l]
    goals = [l.strip() for l in lines if "Goal reached, success!" in l]
    servo_disabled = any("Servo mode disabled." in l for l in lines)
    warns = [
        l.strip()
        for l in lines
        if ("[WARN]" in l or "[ERROR]" in l)
        and not any(pat in l for pat in IGNORED_SHUTDOWN_PATTERNS)
    ]
    queue_full = [l for l in warns if "servoJoint result=2" in l or "servoJoint result=3" in l]

    print("\n========== 测试验收摘要 ==========")
    print(f"模式 / 频率 : servo_mode={args.servo_mode}, update_rate={args.update_rate} Hz, servo_period={args.servo_period}")
    if timings:
        print(f"控制周期    : {timings[-1]}")
    print(f"Cycle 状态  : exit={cycle_rc}, elapsed={elapsed:.2f}s, Goal reached={len(goals)}")
    if is_real:
        print(f"伺服退出    : {'已确认 Servo mode disabled.' if servo_disabled else '未检测到 Servo mode disabled.，请检查日志！'}")
    print(f"队列满告警  : {len(queue_full)}")
    print(f"异常日志数  : {len(warns)}")
    for item in warns[:20]:
        print(f"  {item}")
    strict_pass = (cycle_rc == 0) and (len(warns) == 0) and (not is_real or servo_disabled)
    print(f"验收结论    : {'PASS (strict)' if strict_pass else 'FAIL / CHECK LOG'}")
    print(f"完整日志    : {log_path}")
    print("==================================")

    return 0 if strict_pass else (130 if interrupted else (cycle_rc or 1))


if __name__ == "__main__":
    raise SystemExit(main())
