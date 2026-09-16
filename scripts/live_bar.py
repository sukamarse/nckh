#!/usr/bin/env python3
"""
HIỂN THỊ TRỰC QUAN 5 MẮT CẢM BIẾN THEO THỜI GIAN THỰC
Chạy trong 15 giây, in ra giao diện thanh cảm biến trực quan:
[■] = CÓ VẬT PHẢN XẠ (Nền trắng / Sàn) -> ACTIVE = 1
[ ] = KHÔNG PHẢN XẠ (Vạch đen / Nhấc xe) -> INACTIVE = 0
"""
import gpiod
import time
import sys

pins = [17, 27, 22, 23, 24]
labels = ["S1(Trái ngoài)", "S2(Trái)", "S3(Giữa)", "S4(Phải)", "S5(Phải ngoài)"]

with gpiod.request_lines(
    "/dev/gpiochip0",
    consumer="live_bar",
    config={tuple(pins): gpiod.LineSettings(direction=gpiod.line.Direction.INPUT)}
) as req:
    print("=" * 60)
    print("  TRÌNH HIỂN THỊ CẢM BIẾN REAL-TIME (15 GIÂY)")
    print("  Quy ước:")
    print("    [■] Sáng đèn = Nền trắng (phản xạ hồng ngoại)")
    print("    [ ] Tắt đèn  = Vạch đen hoặc Nhấc xe lên không trung")
    print("=" * 60)
    print()
    
    start = time.time()
    last_display = ""
    
    while time.time() - start < 15:
        vals = req.get_values()
        raw = [v.value for v in vals]
        
        # Tạo thanh hiển thị ASCII
        bar = " | ".join(["[■]" if r == 1 else "[ ]" for r in raw])
        status = f"  [{time.time()-start:4.1f}s]  {bar}  (raw: {raw})"
        
        if status != last_display:
            print(status)
            last_display = status
            sys.stdout.flush()
            
        time.sleep(0.1)

print()
print("=" * 60)
print("  KẾT THÚC ĐO.")
print("=" * 60)
