"""在独立本机 ROS master 上录制无回波实验并自动审计，使用 xvfb-run 或已有显示。"""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from beam_audit import TOPICS, LAST

RATE_HZ = 10
STARTUP_MARGIN_S = 8
SHUTDOWN_LIMIT_S = 15


@contextmanager
def process(folder, name, command):
    """@brief 为本次运行的子进程分配日志，退出时按启动的逆序停止，等待刷盘。
    @param folder 本次独占的实验目录。
    @param name 日志文件名。
    @param command 不经 shell 的命令参数。
    @return 子进程句柄，仅在上下文内有效，意外退出时拒绝审计。
    """
    with (folder / name).open("w") as log:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield child
            if child.poll() is not None:
                raise RuntimeError("early exit, see " + str(folder / name))
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            child.wait(timeout=SHUTDOWN_LIMIT_S)


def record(folder):
    """@brief 在临时端口启动独立仿真，先录包再启动发布器，结束后释放数据库。
    @param folder 新建实验目录，需有足够磁盘空间存储全量原始方向。
    """
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        _, port = reserve.getsockname()
    os.environ["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    os.environ["ROS_HOME"] = str(folder / "ros")
    recorder = ["rosbag", "record", "-O", str(folder / "scans"), *TOPICS.values()]
    launch = ["roslaunch", "boundary_mapping", "beam_demo.launch", "rviz:=false",
              "database:=" + str(folder / "map.sqlite")]

    # 等待本次 master 可用。录制文件创建后才开始，漏帧会在离线阶段被拒绝。
    with process(folder, "master.log", ["roscore", "-p", str(port)]):
        deadline = time.monotonic() + STARTUP_MARGIN_S
        while subprocess.run(["rosparam", "get", "/rosversion"], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL).returncode:
            if time.monotonic() > deadline:
                raise TimeoutError("master startup")
            time.sleep(0.1)
        with process(folder, "record.log", recorder):
            deadline = time.monotonic() + STARTUP_MARGIN_S
            while not (folder / "scans.bag.active").exists():
                if time.monotonic() > deadline:
                    raise TimeoutError("recorder startup")
                time.sleep(0.1)
            with process(folder, "simulation.log", launch):
                time.sleep(STARTUP_MARGIN_S + LAST / RATE_HZ)


def main():
    """@brief 创建新目录，在当前 Noetic 工作区录制并核对相同输入的无旁路回放。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    folder = parser.parse_args().output.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    record(folder)
    audit = Path(__file__).with_name("beam_audit.py")
    subprocess.run([sys.executable, "-B", str(audit), str(folder), str(folder / "report")],
                   check=True)


if __name__ == "__main__":
    main()
