#!/usr/bin/env python3
"""
六足蜘蛛机器人遥控台 · WebSocket <-> 串口 桥接
让不支持 Web Serial 的浏览器(Firefox/Safari)也能用遥控台 UI。

用法:
    python remote_bridge.py COM3 115200        # LoRa 控制通道
    python remote_bridge.py COM4 9600          # 调试屏数据回传通道
    python remote_bridge.py /dev/ttyUSB0 115200

然后在遥控台 UI 中选择「WebSocket」模式，地址填 ws://localhost:8080
依赖: pip install pyserial websockets
"""
import asyncio, sys, serial, serial_asyncio, websockets

SERIAL_PORT = sys.argv[1] if len(sys.argv) > 1 else "COM3"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
WS_PORT = 8080

clients = set()


async def serial_to_ws(reader):
    """串口数据 -> 所有 WS 客户端"""
    while True:
        data = await reader.read(1024)
        if not data:
            continue
        text = data.decode(errors="replace")
        if clients:
            await asyncio.gather(*[c.send(text) for c in list(clients)], return_exceptions=True)


async def handle_ws(ws):
    """WS 客户端 -> 串口 (单个串口 writer 共享)"""
    clients.add(ws)
    try:
        async for msg in ws:
            if 'writer' in globals() and writer:
                await writer.write(msg.encode())
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        clients.discard(ws)


async def main():
    ser = serial_asyncio.open_serial_connection(url=SERIAL_PORT, baudrate=BAUD)
    reader, writer_g = await ser
    global writer
    writer = writer_g
    print(f"[bridge] 串口 {SERIAL_PORT} @ {BAUD} 已打开, WebSocket 监听 :{WS_PORT}")
    async with websockets.serve(handle_ws, "0.0.0.0", WS_PORT):
        await serial_to_ws(reader)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[bridge] 已退出")
