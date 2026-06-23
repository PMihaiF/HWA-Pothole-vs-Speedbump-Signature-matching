# Road Anomaly Detector

A small project that uses raw accelerometer data to detect when a car hits a pothole or a speedbump. 

It includes a Python visualizer that works like a media player. You can play, pause, rewind, and fast-forward through the sensor data, while a little car animation shows you exactly when and what type of anomaly was detected on the road.

Data is recorded with [Phyphox](https://phyphox.org/) using an experiment that combines the **Acceleration (with g)** and **Location** sensors. When you export a recording, Phyphox produces `Accelerometer.csv`, `Location.csv`, and `time.csv` — all three should sit in the same folder as the script.

## What's inside
- `visualize_groapa.py`: The main Python script for the interactive UI and visualization.
- `detectie_groapa.cpp`: The core detection algorithm written in C++ (if you just want to look at or compile the raw logic).
- `Accelerometer.csv`: Acceleration (x, y, z, with g) sample data exported from Phyphox.
- `Location.csv`: GPS samples (lat/lon, height, velocity) exported from Phyphox, used to display real driving speed.
- `time.csv`: Phyphox event/clock log, used to sync playback to the real recording time.
- `car.png`: A small image asset for the UI.

If `Location.csv` has no valid GPS velocity fix for the whole recording (e.g. a short indoor test), the visualizer automatically falls back to estimating speed from the accelerometer data.

## How to run it

First, make sure you have the required Python libraries installed (```bashpip install matplotlib numpy pillow)
Then run the visualizer (python visualize_groapa.py)

## Controls 

Play/Pause, <<, >>: Navigate through the timeline just like a video player.
Scroll: Zoom in and out on the graph.
Click & Drag: Pan around the timeline manually.
The UI will flash red for potholes (↓) and orange for speedbumps (↑).