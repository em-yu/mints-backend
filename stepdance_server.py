import random
#import threading
import time
# import threading
# import requests
import json
# import serial
import argparse
import asyncio
from websockets.asyncio.server import serve, broadcast
import websockets
import serial_asyncio


parser = argparse.ArgumentParser()
parser.add_argument(
    "--arduino-port", default="COM4", help="Arduino port"
)

args = parser.parse_args()



websocket_connections = set()

# System state objects
# must be a 1-byte signed int: [-128, 127]
next_frame_offsets = {
    'X': 0,
    'Y': 0,
    'Z': 0,
}

system_state = {
    'X': 0,
    'Y': 0,
    'Z': 0
}

async def stepdance_receive_next_line(r : asyncio.StreamReader):
    # while True:
        # by = await r.read(1)
        # print(by)
    # first_byte = await r.read(1)
    # print("first byte", first_byte)
    msg = await r.readuntil(b'\n')
    print(f'received: {msg.rstrip().decode()}')

    return msg

async def stepdance_listener(r : asyncio.StreamReader):
    while True:
        # print("stepdance loop")
        next_line = await stepdance_receive_next_line(r)
        # do something with that input?
        print(f'received: {next_line.rstrip().decode()}')
        # ws_send(next_line)

async def stepdance_send(w : asyncio.StreamWriter, msg : bytes):
    w.write(msg)
    await w.drain()
    # print(f"sent {msg}")

def ws_send(msg):
    broadcast(websocket_connections, msg)
    

async def ws_handler(websocket):
    print("run ws_handler")
    websocket_connections.add(websocket)
    while True:
        # print("ws loop")
        message = await websocket.recv()
        # print("ws rcv:", message)

        m_data = json.loads(message)

        try:
            for per_channel_data in m_data:
                channel = per_channel_data["channel"]
                delta = per_channel_data["delta"]

                if channel in next_frame_offsets:
                    next_frame_offsets[channel] += delta # cumulative on a single frame

        except Exception as e:
            print(f"Unexpected message format: {e}")

            continue
        

async def wait_fixed_time(prev_exec_time, wait_time):
    while time.perf_counter() < prev_exec_time + wait_time:
        pass

async def main_loop_fixed_time(stepdance_writer, period_s):
    prev_exec_time = time.perf_counter()
    while True:
        await asyncio.create_task(wait_fixed_time(prev_exec_time, period_s))

        # Execute below code every time period_s has elapsed
        # print("running fixed time loop, time:", time.perf_counter())

        # Read latest machine state


        # Send latest motion target
        # Send to stepdance through serial
        # delta_string = f"{next_frame_offsets['X']:.6f} {next_frame_offsets['Y']:.6f} {next_frame_offsets['Z']:.6f}"
        # print(delta_string)
        # print(len(delta_string))
        # await stepdance_send(stepdance_writer, f"{next_frame_offsets['X']:.6f} {next_frame_offsets['Y']:.6f} {next_frame_offsets['Z']:.6f}".encode())
        bytes_offsets = next_frame_offsets['X'].to_bytes(1, byteorder='big', signed=True) + next_frame_offsets['Y'].to_bytes(1, byteorder='big', signed=True) #+ next_frame_offsets['Z'].to_bytes(1, byteorder='big', signed=True)
        await stepdance_send(stepdance_writer, bytes_offsets)
        # Re-set offsets
        for channel in next_frame_offsets:
            next_frame_offsets[channel] = 0

        prev_exec_time = time.perf_counter()



async def main():
    reader, writer = await serial_asyncio.open_serial_connection(url=args.arduino_port, baudrate=115200)
    # i = 0

    # start_server = websockets.serve(ws_handler, "localhost", 8001)
    # # loop.run_until_complete(start_server)
    # ws_task = asyncio.create_task(start_server)
    # print("Starting backend server. Waiting for websocket messages... (Press Ctrl + C to quit)")
    # await ws_task

    # print("Starting backend server. Waiting for websocket messages... (Press Ctrl + C to quit)")
    # async with serve(ws_handler, "localhost", 8001) as server:
    #     await server.serve_forever()

    ws_server = await serve(ws_handler, "localhost", 8001)
    # print(ws_server)

    # await ws_server.serve_forever()

    await asyncio.gather(
        asyncio.create_task(ws_server.serve_forever()),
        asyncio.create_task(stepdance_listener(reader)),
        # asyncio.create_task(main_loop_fixed_time(writer, 0.005))
        asyncio.create_task(main_loop_fixed_time(writer, 0.1))
    )


    # print("next")
    # while i < 400:

    #     # print("now setting up writer")

    #     # for i in range(5):
    #     await stepdance_send(writer, f"{i}".encode())
    #     i += 1

    #     # Read input data from stepdance
    #     receive_coroutine = receive_next_line(reader)
    #     await asyncio.create_task(receive_coroutine)





  # writer.write(f"{1}".encode())

  # await asyncio.wait([rcv_task])

async def open_connection(port):
    reader, writer = await serial_asyncio.open_serial_connection(url=port, baudrate=115200)
    return reader, writer
   

async def monitor_serial(reader : asyncio.StreamReader):
    # Read input data from stepdance
    receive_coroutine = stepdance_receive_next_line(reader)
    rcv_task = asyncio.create_task(receive_coroutine)

    await rcv_task

loop = asyncio.get_event_loop()
loop.run_until_complete(main())

# asyncio.create_task(main)



# loop.close()
# reader, writer = loop.run_until_complete(open_connection(args.arduino_port))

# asyncio.run(monitor_serial(reader), debug=True)

# loop.close()

# ser = serial.Serial(args.arduino_port, 115200, timeout=1)

# serial_lock = threading.Lock()

# print(ser.is_open)


# pui_thread = threading.Thread(target=receive_pui, daemon=True)
# pui_thread.start()

# receive_pui()