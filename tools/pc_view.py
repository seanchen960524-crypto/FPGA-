#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pc_view.py — 接收 ZedBoard UART 傳來的 OLED 畫面並在 PC 上顯示

封包格式 (每幀顯示完成後送一次):
    A5 5A | flags | fb[1024] | cksum
      flags bit0 = has_pose (1 = 已建構完成的手)
      flags bit1 = body_mode (1 = 17 點身體骨架)
      fb       = OLED framebuffer, 8 pages x 128 cols, bit0 = 該 page 最上列
      cksum    = sum(fb[0..1023]) & 0xFF

用法:
    pip install pyserial pillow
    python pc_view.py COM3 921600

接線: ZedBoard Pmod JD1_P (V7) --> USB-UART 的 RXD, GND 共地 (3.3V 位準)
"""
import sys
import time

import serial

try:
    import tkinter as tk
    from PIL import Image, ImageTk
    HAVE_GUI = True
except Exception:
    HAVE_GUI = False

W, H = 128, 64
SCALE = 5


def fb_to_image(fb):
    img = Image.new("RGB", (W, H), (0, 0, 0))
    px = img.load()
    for y in range(H):
        base = (y // 8) * W
        bit = 1 << (y % 8)
        for x in range(W):
            if fb[base + x] & bit:
                px[x, y] = (0, 200, 255)
    return img.resize((W * SCALE, H * SCALE), Image.NEAREST)


def fb_to_ppm(fb, path):
    data = bytearray()
    for y in range(H):
        base = (y // 8) * W
        bit = 1 << (y % 8)
        for x in range(W):
            on = fb[base + x] & bit
            data += bytes((0, 200, 255) if on else (0, 0, 0))
    with open(path, "wb") as f:
        f.write(b"P6\n%d %d\n255\n" % (W, H))
        f.write(data)


def pick_port():
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    usb = [p for p in ports
           if not any(k in (p.description or "") for k in ("Bluetooth", "藍牙"))]
    if usb:
        return usb[0].device
    print("目前沒有偵測到 USB 序列埠，可用埠：", ", ".join(p.device for p in ports) or "(無)")
    try:
        return input("請輸入 COM 埠 (例如 COM3): ").strip() or "COM3"
    except Exception:
        return "COM3"


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else pick_port()
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 921600

    ser = serial.Serial(port, baud, timeout=0.05)
    buf = bytearray()
    frames = 0
    last_status = None

    root = label_img = label_txt = None
    if HAVE_GUI:
        root = tk.Tk()
        root.title("ZedBoard OLED view (UART %s)" % port)
        label_img = tk.Label(root)
        label_img.pack()
        label_txt = tk.Label(root, text="waiting...", font=("Consolas", 12))
        label_txt.pack(fill="x")
        tk_img = [None]

    try:
        while True:
            buf += ser.read(4096)

            while True:
                i = buf.find(b"\xA5\x5A")
                if i < 0:
                    if len(buf) > 1:
                        del buf[:-1]
                    break
                if i > 0:
                    del buf[:i]
                if len(buf) < 1028:
                    break
                flags = buf[2]
                fb = bytes(buf[3:1027])
                cks = buf[1027]
                if (sum(fb) & 0xFF) != cks:
                    del buf[0]
                    continue
                del buf[:1028]

                frames += 1
                has_pose = bool(flags & 1)
                body = bool(flags & 2)
                pixels = sum(bin(b).count("1") for b in fb)
                status = ("COMPLETE hand" if (has_pose and not body) else
                          "COMPLETE body(17pt)" if has_pose else
                          "NO/INCOMPLETE hand")
                print("[%5d] %s  flags=0x%02X  pixels=%d" % (frames, status, flags, pixels))
                if status != last_status:
                    last_status = status
                    fb_to_ppm(fb, "last_frame.ppm")

                if HAVE_GUI and root is not None:
                    img = fb_to_image(fb)
                    tk_img[0] = ImageTk.PhotoImage(img)
                    label_img.configure(image=tk_img[0])
                    label_txt.configure(
                        text="%s   frame=%d   flags=0x%02X   pixels=%d"
                        % (status, frames, flags, pixels))
                    root.update()

            if HAVE_GUI and root is not None:
                root.update()
    except KeyboardInterrupt:
        print("bye, frames=%d" % frames)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
