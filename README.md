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

- 79 Python test cases passed.
- Verilog traffic parser testbench passed.
- Verilog top-level integration testbench passed.
- RTL synthesis completed successfully in Xilinx Vivado 2018.2.
- Python-generated traffic packets were cross-verified with the Verilog parser.

## Current Limitations

- The FPGA design has been simulated and synthesized but has not yet been tested on a physical FPGA board.
- Physical UART communication with an FPGA has not yet been demonstrated.
- Vehicle detection and traffic-density estimation require further validation using real-world traffic footage.

## Project Status

**RTL simulation, Python testing, and synthesis completed.**

Further hardware validation and real-world testing remain future work.
