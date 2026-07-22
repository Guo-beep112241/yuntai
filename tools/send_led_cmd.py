#!/usr/bin/env python3
"""
PC → ESP32 → F407 LED 控制脚本

通信链路:
  PC (USB) ──► ESP32 Receiver ──ESP-NOW──► ESP32 Sender ──UART──► F407 USART1
  F407 USART1 ──UART──► ESP32 Sender ──ESP-NOW──► ESP32 Receiver ──USB──► PC

使用方法:
  python3 send_led_cmd.py on          # 点亮 LED
  python3 send_led_cmd.py off         # 熄灭 LED
  python3 send_led_cmd.py toggle      # 翻转 LED
  python3 send_led_cmd.py ping        # 测试通信链路
  python3 send_led_cmd.py stop        # 紧急停止

前提条件:
  1. ESP32 Receiver 已连接 PC USB（通常是 /dev/cu.usbmodem*）
  2. ESP32 Sender 已更新固件（支持 ESP-NOW receive）
  3. F407 已更新固件（uart_rc.c 支持 LED 命令）
  4. 硬件连线: ESP32 Sender GPIO17 (TX2) → F407 PB7 (USART1 RX)
  5. LED 连接: F407 PE0 → 220Ω电阻 → LED阳极，LED阴极 → GND
"""

import serial
import sys
import time
import glob
import os


# ── 配置 ──────────────────────────────────────
BAUD_RATE = 921600          # 与 ESP32 Receiver USB Serial 波特率一致
TIMEOUT = 2.0               # 读取响应的超时时间（秒）

# ESP32 识别特征（按优先级）
#   ESP32-S2/S3 原生 USB CDC: VID=0x303A (Espressif)
#   常见 USB-UART 芯片: CP210x (VID=0x10C4), CH340 (VID=0x1A86)
ESP32_VIDS = {0x303A, 0x10C4, 0x1A86}


def find_esp32_port():
    """自动查找 ESP32 USB 串口设备（按 VID/PID + 产品名匹配）"""
    import serial.tools.list_ports
    ports_list = serial.tools.list_ports.comports()

    # 第一优先：Espressif VID (ESP32 原生 USB)
    for p in ports_list:
        if p.vid == 0x303A:
            return p.device

    # 第二优先：USB-UART 桥接芯片（CP210x, CH340 等）
    for p in ports_list:
        if p.vid in ESP32_VIDS:
            return p.device

    # 第三优先：产品名包含 "ESP"
    for p in ports_list:
        if p.product and "ESP" in p.product.upper():
            return p.device

    # 最后回退：glob 匹配
    ports = glob.glob("/dev/cu.usbmodem*")
    if ports:
        return ports[0]

    return None


def send_command(ser, cmd):
    """发送命令并读取响应"""
    # 发送命令（追加换行符）
    full_cmd = cmd + "\n"
    ser.write(full_cmd.encode("utf-8"))
    ser.flush()
    print(f"  [TX] {cmd!r}")

    # 读取响应（可能有多行）
    time.sleep(0.3)  # 等待设备处理和回复
    response_lines = []
    while ser.in_waiting > 0:
        try:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                response_lines.append(line)
                print(f"  [RX] {line}")
        except Exception as e:
            print(f"  [RX ERROR] {e}")
            break

    return response_lines


def main():
    cmd = "toggle"  # 默认命令
    if len(sys.argv) > 1:
        cmd = sys.argv[1].lower()

    # 命令别名
    cmd_map = {
        "on":     "LED ON",
        "off":    "LED OFF",
        "toggle": "LED",
        "led":    "LED",
        "ping":   "PING",
        "stop":   "STOP",
    }

    full_cmd = cmd_map.get(cmd, cmd)  # 如果用户直接输入完整命令则原样发送

    # 查找端口
    port = None
    if len(sys.argv) > 2:
        port = sys.argv[2]
    else:
        port = find_esp32_port()

    if not port:
        print("❌ 未找到 ESP32 USB 串口设备！")
        print(f"   macOS: {DEFAULT_PORT_GLOB}")
        print("   或手动指定: python3 send_led_cmd.py on /dev/cu.xxx")
        sys.exit(1)

    print(f"🔌 连接 ESP32 @ {port} (baud={BAUD_RATE})")
    print(f"📤 发送命令: {full_cmd!r}")
    print("-" * 50)

    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=TIMEOUT)
        # ESP32 启动时会打印一些信息，清空缓冲区
        time.sleep(1.0)
        ser.reset_input_buffer()
    except serial.SerialException as e:
        print(f"❌ 无法打开串口 {port}: {e}")
        print(f"   提示: 请关闭其他占用此端口的程序（如 Chrome 串口监视器、Arduino IDE 等）")
        sys.exit(1)

    try:
        responses = send_command(ser, full_cmd)

        print("-" * 50)
        if responses:
            last = responses[-1]
            if "OK" in last:
                if "LED ON" in last:
                    print("✅ LED 已点亮！")
                elif "LED OFF" in last:
                    print("✅ LED 已熄灭！")
                elif "LED TOGGLE" in last:
                    print("✅ LED 已翻转！")
                elif "PONG" in last:
                    print("✅ 通信链路正常 (PONG)!")
                elif "STOP" in last:
                    print("✅ 紧急停止已执行！")
                else:
                    print(f"✅ 响应: {last}")
            elif "ERR" in last:
                print(f"⚠️  设备返回错误: {last}")
            else:
                print(f"📨 最后响应: {last}")
        else:
            print("⚠️  未收到响应 — 请检查:")
            print("   1. ESP32 Sender 是否已更新固件（支持 ESP-NOW receive）")
            print("   2. ESP32 Sender GPIO17 ↔ F407 PB7 是否已连线")
            print("   3. F407 是否已上电并更新固件")

    except KeyboardInterrupt:
        print("\n⏹️  用户中断")
    except Exception as e:
        print(f"❌ 通信错误: {e}")
    finally:
        ser.close()
        print("🔌 串口已关闭")


if __name__ == "__main__":
    main()
