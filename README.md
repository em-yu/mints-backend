# Machine In The Stack Server
Handles computations and communication between the UI and the stepdance board. 

## Requirements

- Python 3.8
- [Stepdance Board](!https://stepdance.org/)
- [Machine In The Stack UI](!https://github.com/em-yu/motion-programming-ui)

## Dependencies

Third-party packages used by the code:

| Package | Imported as | Purpose |
| ------- | ----------- | ------- |
| `numpy` | `numpy` | Vector math, kinematics, byte encoding |
| `websockets` (>= 13.0) | `websockets.asyncio.server` | WebSocket server for the UI client |
| `pyserial-asyncio` (>= 0.6) | `serial_asyncio` | Async serial connection to the Arduino (pulls in `pyserial`) |

All other imports (`asyncio`, `json`, `os`, `time`, `argparse`, `math`, `enum`, `random`, `traceback`) are part of the Python standard library.

## Installation

```bash
# Clone the repository
git clone https://github.com/em-yu/stepdance-backend.git #Probably will change
cd /stepdance-backend #Probably will change

# Create and activate a virtual environment
python3 -m venv venv
source venv/bin/activate        # On Windows: venv\Scripts\activate

# Install dependencies
pip install -r requirements.txt
```

## Starting Up The Server

The entry point is `main.py`.

```bash
# Run WITHOUT a connected machine (development / no serial hardware)
python main.py --no-machine

# Run WITH a connected machine, using the default serial port
python main.py

# Run with a specific serial port
python main.py --arduino-port ## ADD REAL EXAMPLE
```

### Command-line arguments

| Argument | Default | Effect |
| -------- | ------- | ------ |
| `--no-machine` | (off) | When passed, runs without opening a serial connection. When omitted, the server attempts to connect to the Arduino. |
| `--arduino-port` | `/dev/cu.usbmodem161560201` | Serial device path of the Arduino. Change this to match your system (e.g. `/dev/ttyACM0` on Linux, `COM3` on Windows). |

Once started, the WebSocket server listens on `ws://localhost:8001`.


## WebSocket Interface

The server expects JSON messages containing an `"event"` field. These JSON messages are sent by the [frontend](!https://github.com/em-yu/motion-programming-ui).

| Event | Additional fields | Behavior |
| ----- | ----------------- | -------- |
| `EXECUTE_PROGRAM` | `program_key`, `action_ID`, optional `init_data` | Activates a program by key, deactivates the others, and starts it. |
| `SET` | `input_data` | Forwards input to the active program. |
| `PAUSE_PROGRAM` | — | Pauses the active program. |
| `SAVE_APP_DATA` | `data`, `fileName` | Writes `data` to `application_data/<fileName>.json`. |
| `GET_APP_DATA` | `fileName` | Reads `application_data/<fileName>.json` and broadcasts it as an `INIT_APP_DATA` message. |

## Configuration

### ??? What should this be called ???
These values are defined directly in `main.py` and are edited in source:

| Name | Value in source | Meaning |
| ---- | --------------- | ------- |
| `LOOP_PERIOD_S` | `0.0009` | Control-loop period in seconds. |
| `MAX_STEPS_PER_PERIOD` | `25` | Maximum steps emitted per loop period |
| `velocity_mm_per_s_xyz` | `50` | Target XYZ velocity in mm/s. |
| `velocity_mm_per_s_e` | `2` | Target extruder velocity in mm/s. |

### Motor Configuration
| Class | Value in source | Meaning |
| ---- | --------------- | ------- |
| `Machine` | `` | Maps the inputs and outputs |
| `CoreXYandZ` | `Machine` | Defines how the software translates software motion to motor motion  |
| `XYZE` | `Machine`| Defines how the software translates software motion to motor motion |


What is?
Machine Precision
End_Effector_pos
Channels


### Kinematics
| Class | Value in source | Meaning |
| ---- | --------------- | ------- |
| `ControllerStatus` | `Enum` | The status of the queue |
| `MotionMode` | `Enum` | ??? |
| `Controller` | ` `| Defines how the motors of the machine are controlled |
| `GoToTarget` | `Controller` | Computes machine movement  |
| `GoToTargetAndExtrude` | `Controller` | Computes machine movement and extrusion |
| `Jog` | `Controller` | Semi-real time input and computation of machine movement |

## Project Structure

```text
.
├── main.py             # WebSocket server and serial I/O
├── machine.py          # Machine base class and kinematics (CoreXYandZ, XYZE)
├── controllers.py      # Controller base class and motion programs (Jog, GoToTarget, GoToTargetAndExtrude)
├── requirements.txt    # Python dependencies
└── application_data/   # Saved/loaded UI application data 
```

## License

Add your license here.
