import paramiko, sys
sys.stdout.reconfigure(encoding='utf-8')
HOST = sys.argv[1] if len(sys.argv) > 1 else '192.168.111.58'
ssh = paramiko.SSHClient()
ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
ssh.connect(HOST, username='nckh', password='111111', timeout=5)

print("=== LAST 60 LINES ===")
stdin, stdout, stderr = ssh.exec_command("journalctl -u agv_robot.service -n 60 -o cat --no-pager")
print(stdout.read().decode('utf-8', errors='replace'))

print("=== LOGIC_CORE ONLY (last 30) ===")
stdin, stdout, stderr = ssh.exec_command("journalctl -u agv_robot.service --no-pager -o cat | grep logic_core | tail -30")
print(stdout.read().decode('utf-8', errors='replace'))

ssh.close()
