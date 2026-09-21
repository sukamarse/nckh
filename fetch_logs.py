import paramiko
import sys

# Change console encoding for Windows
sys.stdout.reconfigure(encoding='utf-8')

ssh = paramiko.SSHClient()
ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
try:
    ssh.connect('192.168.111.58', username='nckh', password='111111', timeout=5)
    
    print("--- RECENT LOGS (Last 50 lines) ---")
    # Lấy 50 dòng log cuối cùng, format ngắn gọn để dễ đọc
    stdin, stdout, stderr = ssh.exec_command("journalctl -u agv_robot.service -n 50 -o cat --no-pager")
    print(stdout.read().decode('utf-8', errors='replace'))
    
    ssh.close()
except Exception as e:
    print(f"Connection failed: {e}")
