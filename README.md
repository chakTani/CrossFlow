# CrossFlow
### An FPGA-Based Adaptive Traffic Intersection Management System

## Overview

CrossFlow is an adaptive traffic intersection management system that combines computer vision with FPGA-based digital control logic.

It detects vehicles approaching a four-way intersection, estimates traffic density in each direction, and sends the traffic information to an FPGA-oriented Verilog control system through a UART communication protocol.

The controller uses traffic demand, emergency requests, and pedestrian requests to determine signal transitions while maintaining safe traffic-light sequencing.



## System Architecture

CrossFlow consists of two major layers connected through UART communication.

```mermaid
flowchart TD
    A[Camera / Input Image] --> B[YOLOv8n Vehicle Detection]
    B --> C[OpenCV ROI Assignment]
    C --> D[Traffic Density Estimation]
    D --> E[Traffic Packet Generation]
    E --> F[UART Transmitter]
    F --> G[UART Receiver - Verilog]
    G --> H[Traffic Packet Parser]
    H --> I[Phase Demand Calculator]
    I --> J[Phase Priority Selector]
    J --> K[Adaptive Green-Time Calculator]
    K --> L[Traffic FSM]
    M[Emergency Requests] --> L
    N[Pedestrian Requests] --> L
    L --> O[Traffic Light Signal Outputs]
```

### Software Layer
- Vehicle detection using YOLOv8n.
- Region-of-interest assignment using OpenCV.
- Traffic density classification for four approaches.
- Packet generation and UART transmission.

### FPGA-Oriented Hardware Layer
- UART reception and packet parsing.
- Phase demand calculation and priority selection.
- Emergency and pedestrian request management.
- Adaptive timer and green-time control.
- Finite-state-machine-based traffic signal sequencing.


## Project Status

<badge color="success">Software testing and RTL simulation completed</badge>

- [x] Python vehicle detection and density estimation
- [x] UART packet generation and parsing
- [x] Verilog traffic-control architecture
- [x] Emergency and pedestrian request handling
- [x] Python regression testing (79/79 passed)
- [x] Verilog integration simulation
- [x] Vivado RTL synthesis
- [ ] Physical FPGA hardware validation


## Traffic Control Logic

- Four approaches: North, South, East, and West.
- Two vehicle phases: North–South and East–West.
- Density levels: Low, Medium, High, and Very High.
- Adaptive green duration: `G = 10 + 3P` seconds, where `P` is the selected phase demand.
- Emergency and pedestrian request handling.
- Yellow and all-red safety transitions.

## Communication Protocol

CrossFlow uses a four-byte UART packet:

| Byte | Description |
|---|---|
| Byte 1 | Header: `0xA5` |
| Byte 2 | Four 2-bit traffic density values |
| Byte 3 | Emergency request information |
| Byte 4 | XOR checksum of Byte 2 and Byte 3 |

UART configuration: 9600 baud, 8 data bits, no parity, 1 stop bit (8N1).

## Technologies Used

- Verilog HDL
- Xilinx Vivado 2018.2
- Python
- OpenCV
- YOLOv8n
- PySerial
- UART communication
- Git and GitHub



## Verification and Testing

CrossFlow was verified through Python unit testing, Verilog simulation, and RTL synthesis.

| Verification | Result |
|---|---|
| Python test suite | 79/79 tests passed |
| Traffic parser testbench | Passed |
| Top-level integration testbench | Passed |
| RTL synthesis (Vivado 2018.2) | Successful |
| Python-to-Verilog packet cross-verification | Passed |

### Synthesis Resource Utilization

| Resource | Utilization |
|---|---:|
| Slice LUTs | 115 |
| Slice Registers | 124 |
| Bonded IOB | 10 |
| BUFGCTRL | 1 |

*Resource figures are from the Vivado synthesis report for the current design.*

### Verification Scope

- Valid and invalid UART packet handling.
- Traffic-density decoding and phase-demand calculation.
- Emergency and pedestrian request handling.
- Traffic-light state transitions and safety sequencing.
- Adaptive green-time calculation.
- Python-generated packet decoding in the Verilog parser.


## Current Limitations

- The FPGA design has been simulated and synthesized but has not yet been tested on a physical FPGA board.
- Physical UART communication with an FPGA has not yet been demonstrated.
- Vehicle detection and traffic-density estimation require further validation using real-world traffic footage.

ther hardware validation and real-world testing remain future work.
