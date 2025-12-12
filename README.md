# Pathfinding Robot

## Introduction

This repository contains project files for running a two-wheeled robot capable of autonomously following a 15mm path on the floor, navigating through a maze using shortest-path planning. The system combines custom light-sensing hardware, signal-conditioning electronics, motor control firmware and pathfinding software to reliably follow a projector-generated maze and travel between arbitrary start and end points. This project was completed in a group of four as part of a 300 level universiy paper on Hardware-Software Systems Design. It demonstrates end-to-end system design from sensor selection and circuit and PCB design to PWM control and pathfinding algorithms in C for an embedded platform (PSoC).

## Key Features

- **Robust Line Tracking:** using an array of phototransistors and active filtering tuned to projector flickering (120Hz).
- **Signal Conditioning:** using a second-order active highpass (Sallen-Key) and passive lowpass filter to reject ambient light and smooth the projector signal.
- **Custom PCB Design:** with decoupling and layout choices to preserve signal integrity.
- **Motor Control:** Using encoder feedback and a PID controller for stable speed and turning.
- **Pathfinding:** implemented using Dijkstra's algorithm to compute shortest paths between arbitrary points in the maze.
- **Instruction Generation:** converts computed paths into a sequence of actions (turns, go straight) for the robot to execute.

## High-Level Operation

- **Sensing:** Photostransistors detect projector light; signal conditioning amplifies the projector flicker.
- **Digitise:** ADC samples the conditioned light, thresholding converts the reading to binary (line/no line).
- **Line Following:** Sensor array and turning logic keep the robot centered on the projected path; adjustment sensors provide fine steering.
- **Path Planning:** Given a map encoded in the firmware, Dijkstra's computes the shortest path between start and goal.
- **Execution:** The path is translated into discrete movement instructions, motor encoders and PID control execute moves and turns precisely.

## Repo Guide

- `LTSpice` contains spice files for the filtering and conditioning circuit.
- `aStar` contains files for the unused pathfinding algorithm A*.
- `psoc student pack` contains the files for the firmware and PCB.
    - `.\altium` contains PCB files.
    - `.\matlab` contains MATLAB files for validating the pathfinding algorithms.
    - `.\datasheets` and `.\daughter board` contain files for more information about the hardware being used in the project.
- `psoc student pack\psoc_code_base\CS301_Class.cydsn` contains the code directly being loaded onto the PSoC.


## Notes

Refer to `Pathfinding Robot Report.pdf` for a thorough deep dive into the development of the project.

## Demonstration

![Demo](./Demonstration.MOV)