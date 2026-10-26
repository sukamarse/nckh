#!/usr/bin/env python3
"""
Deploy Script for AGV Robot
- Nén package `agv_robot` thành `agv_robot.tar.gz`
- Đẩy file lên Raspberry Pi qua SFTP (Paramiko)
- Giải nén vào `~/agv_ws/src/`
- Build colcon trên Pi
- Khởi động lại `agv_robot.service`
- Kiểm tra logs hệ thống
"""

import os
import sys
import tarfile
import time
import paramiko

# Fix utf-8 output on Windows
if sys.platform == 'win32':
    sys.stdout.reconfigure(encoding='utf-8')

# Cấu hình kết nối
HOST = sys.argv[1] if len(sys.argv) > 1 else '192.168.111.58'
PORT = 22
USER = 'nckh'
PASS = '111111'

WORKSPACE_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_DIR = os.path.join(WORKSPACE_DIR, 'agv_robot')
TAR_FILE = os.path.join(WORKSPACE_DIR, 'agv_robot.tar.gz')


def filter_tar(tarinfo):
    """Bỏ qua __pycache__, file .pyc và file rác khi nén."""
    name = tarinfo.name
    if '__pycache__' in name or name.endswith('.pyc') or name.endswith('.pyo'):
        return None
    return tarinfo


def make_tar():
    print(f"📦 [1/5] Đang nén package '{PACKAGE_DIR}'...")
    if not os.path.exists(PACKAGE_DIR):
        print(f"❌ Không tìm thấy thư mục package: {PACKAGE_DIR}")
        sys.exit(1)

    with tarfile.open(TAR_FILE, "w:gz") as tar:
        tar.add(PACKAGE_DIR, arcname='agv_robot', filter=filter_tar)
    size_kb = os.path.getsize(TAR_FILE) / 1024
    print(f"✅ Nén xong: {TAR_FILE} ({size_kb:.1f} KB)")


def deploy():
    make_tar()

    print(f"\n🔌 [2/5] Đang kết nối SSH tới {USER}@{HOST}:{PORT}...")
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())

    try:
        ssh.connect(HOST, port=PORT, username=USER, password=PASS, timeout=10)
    except Exception as e:
        print(f"❌ Kết nối SSH thất bại: {e}")
        sys.exit(1)
    print("✅ Đã kết nối SSH thành công!")

    # SFTP upload
    print(f"\n📤 [3/5] Đang upload {TAR_FILE} lên /home/{USER}/agv_robot.tar.gz...")
    sftp = ssh.open_sftp()
    remote_tar = f"/home/{USER}/agv_robot.tar.gz"
    sftp.put(TAR_FILE, remote_tar)
    sftp.close()
    print("✅ Upload hoàn tất!")

    # Build & Restart Service
    print("\n🔨 [4/5] Đang giải nén & build colcon trên Raspberry Pi...")
    commands = [
        "mkdir -p /home/nckh/agv_ws/src",
        "chmod -R 777 /home/nckh/agv_ws/src/agv_robot 2>/dev/null || true",
        "rm -rf /home/nckh/agv_ws/src/agv_robot",
        "tar -xzf /home/nckh/agv_robot.tar.gz -C /home/nckh/agv_ws/src/",
        "chmod -R 777 /home/nckh/agv_ws/src/agv_robot",
        "bash -c 'source /opt/ros/humble/setup.bash && cd /home/nckh/agv_ws && colcon build --packages-select agv_robot'",
    ]

    full_build_cmd = " && ".join(commands)
    stdin, stdout, stderr = ssh.exec_command(full_build_cmd)
    
    out = stdout.read().decode('utf-8', errors='replace')
    err = stderr.read().decode('utf-8', errors='replace')
    print(out)
    if err and "warning" not in err.lower() and "stderr" not in err.lower():
        print("Build Stderr:", err)

    if "Failed" in out or "error" in out.lower():
        print("❌ Build có thể bị lỗi, kiểm tra output phía trên!")
    else:
        print("✅ Build colcon thành công!")

    # Restart service
    print("\n🔄 [5/5] Đang khởi động lại dịch vụ agv_robot.service...")
    restart_cmd = f"echo {PASS} | sudo -S systemctl restart agv_robot.service"
    stdin, stdout, stderr = ssh.exec_command(restart_cmd)
    stdout.read()

    print("⏳ Chờ 3 giây để các ROS 2 nodes khởi động...")
    time.sleep(3)

    # Check status and recent logs
    print("\n📋 === KIỂM TRA TRẠNG THÁI DỊCH VỤ ===")
    status_cmd = "systemctl is-active agv_robot.service"
    stdin, stdout, stderr = ssh.exec_command(status_cmd)
    svc_state = stdout.read().decode('utf-8', errors='replace').strip()
    print(f"Trạng thái agv_robot.service: {svc_state}")

    print("\n📜 === LOGS MỚI NHẤT (JOURNALCTL) ===")
    log_cmd = "journalctl -u agv_robot.service -n 35 --no-pager -o cat"
    stdin, stdout, stderr = ssh.exec_command(log_cmd)
    log_out = stdout.read().decode('utf-8', errors='replace')
    print(log_out)

    ssh.close()
    print("\n🎉 HOÀN TẤT DEPLOY LÊN ROBOT AGV!")


if __name__ == '__main__':
    deploy()
