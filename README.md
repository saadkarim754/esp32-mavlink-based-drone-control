# ESP32 MAVLink Heartbeat Reader

This project reads MAVLink heartbeat messages from a Pixhawk 2.4.8 flight controller connected to ESP32's UART2.

## Hardware Connections

**Pixhawk TELEM2 Port → ESP32**
- Pixhawk TX → ESP32 GPIO16 (RX2)
- Pixhawk RX → ESP32 GPIO17 (TX2)
- GND → GND

## Setup Instructions

### 1. Install MAVLink Headers

Download MAVLink C headers into the components directory:

```bash
cd components/mavlink
git clone https://github.com/mavlink/c_library_v2.git mavlink
```

Or manually download from: https://github.com/mavlink/c_library_v2/archive/refs/heads/master.zip and extract to `components/mavlink/mavlink/`

### 2. Build and Flash

```bash
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with your ESP32's serial port.

## Configuration

- **Baud Rate**: 57600 (TELEM2 default)
- **UART**: UART2
- **TX Pin**: GPIO17
- **RX Pin**: GPIO16

## Expected Output

The ESP32 will display heartbeat information every second including:
- System ID
- Component ID
- Vehicle type
- Autopilot type
- Base mode and custom mode
- System status
- MAVLink version

## Notes

- Pixhawk sends heartbeat at 1Hz by default
- Make sure TELEM2 port is enabled in Pixhawk parameters (SR2_* parameters)
- TELEM2 voltage is 3.3V compatible with ESP32
- No level shifters needed
