# Chess Arm

A robot arm that plays chess against a person on a real board with real pieces.

Junior project, Electrical and Computer Engineering Program, School of Computer Science, Mathematics and Engineering (MACS[E]), Free University of Tbilisi, 2026.

Authors: Luka Mosiashvili and Giorgi Begoidze.

![The six kinds of piece in the simulator](pieces_preview.png)

## What it does

1. The player makes a move by hand.
2. A camera takes a picture before the move and one after it. The program finds the squares that changed and picks the legal move that explains the change. It does not recognise the pieces.
3. A chess engine chooses the reply.
4. The arm first makes the move in a physics simulator. The poses of that motion are recorded.
5. The calibration corrections are added, the poses become servo numbers and the real arm repeats the motion.

## Hardware

| Part | What it is |
|---|---|
| Arm | 3D-printed, 6 joints, 7 hobby servos (two in the shoulder, mirrored) |
| Servo driver | Arduino Nano, text commands over USB at 115200 baud |
| Computer on the arm | Raspberry Pi 5 with a Camera Module 3 Wide |
| Power | 3S lithium battery with 5 V step-down converters, a separate one for the servos |
| Main computer | A laptop that runs the simulator, the planning, the camera analysis, the engine and the control page |
| Board and pieces | 30 mm squares, printed pieces at 90 % size |

## Files

| File | Purpose |
|---|---|
| `robot.py` | Model of the arm: dimensions, forward and inverse kinematics, the board, the simulator scene |
| `sim.py` | Physics simulation (MuJoCo): plan of a move, pick, carry, place, rest pose |
| `control.py` | Runs the commands: move, capture, calibration actions, manual control |
| `real_arm.py` | Bridge to the real arm: angles to servo numbers, calibration fit, command lines |
| `camera_test.py` | Camera: homography, difference of pictures, move recognition |
| `play.py` | The game: engine, order of moves, special moves |
| `web_ui.py` | The control page in the browser (port 8001) |
| `calibrate.py`, `calibrate_base.py`, `calibrate_tilt.py`, `calibrate_board.py` | Calibration of the joints, the base, the tilt and the board |
| `learn_grips.py`, `import_set.py` | Choice of the grip for each piece; analysis of the piece files |
| `app.py` | Server on the Raspberry Pi: camera, serial link to the Arduino, its own page on port 8000 |
| `arm_fast.py` | Addition to `app.py`: takes a whole move, returns a clean camera frame. This is the file that is started on the Pi |
| `arm_control.ino` | Firmware of the Arduino |
| `arm.bat`, `arm_start.ps1` | Start everything from Windows |
| `*.json` | Saved calibration, board position, grips and settings of our arm |
| `pieces/` | The chess set used in the simulator (see credits) |
| `meshes/` | Place for the arm's mesh files. They are not included (see below) |
| `print/` | Our own printed parts: camera mast, board spacers, holders for captured pieces, and the scripts for the chess fingers |

## Running the simulator

```
pip install -r requirements.txt
python demo.py --headless        # moves every kind of piece and prints where it landed
python control.py                # 3D window and a control panel
python control.py web            # the control page at http://localhost:8001
```

The simulator needs the arm's mesh files in `meshes/`. See the next section.

## Arm files that are not included

The mechanical design of the arm is **"Robotic Arm with Servo & Arduino" by Emre Kalem**, published on MakerWorld:
https://makerworld.com/models/1134925

It is published under the Standard Digital File License, which does not allow the files to be shared again. They are therefore not in this repository. To run the simulator, download them from the page above and copy them into `meshes/` under these names:

| Original file | Name in `meshes/` |
|---|---|
| `Alt_Kasa.stl` | `case.stl` |
| `Alt_Govde.stl` | `turntable.stl` |
| `Tabla_Alt.stl` | `turntable_ring.stl` |
| `Alt_Kol.stl` | `upper_arm.stl` |
| `On_Kol.stl` | `forearm.stl` |
| `Bilek.stl` | `wrist.stl` |
| `El.stl` | `hand_top.stl` |
| `El_Ust.stl` | `hand_bottom.stl` |

The two fingers are our own change to the original finger: a tall V-grooved jaw is added to it. Because they are built on the original part, the finished files are not included either. Build them from the files you downloaded:

```
pip install numpy trimesh shapely
python print/gripper/build_chess_finger_v2.py <folder with the arm STL files> fingers
python print/gripper/make_finger_meshes.py fingers meshes
```

The first command writes `chess_finger_v2_A.stl` and `chess_finger_v2_B.stl` for printing. The second writes `finger_left.stl` and `finger_right.stl` for the simulator.

## Credits: everything in this project that we did not make

### Designs

| What | Author | Source | Licence | In this repository |
|---|---|---|---|---|
| Arm, mechanical design | Emre Kalem | https://makerworld.com/models/1134925 | Standard Digital File License | No, download from the source |
| Chess pieces, "Chess Set" | Jacob G | https://www.printables.com/model/32741-chess-set | CC BY-ND 4.0 | Yes, the original files, unchanged, in `pieces/` |

### Software

| What | Used for | Source | Licence |
|---|---|---|---|
| MuJoCo | Physics simulation | https://mujoco.org | Apache 2.0 |
| python-chess | Rules of chess, legal moves, link to a UCI engine | https://python-chess.readthedocs.io | GPL 3.0 |
| NumPy | Numerical work, calibration fit, picture arithmetic | https://numpy.org | BSD 3-Clause |
| Pillow | Reading and writing pictures | https://python-pillow.org | MIT-CMU |
| trimesh | Analysis of the piece files in `import_set.py`, building the printed parts | https://trimesh.org | MIT |
| Shapely | Outline of the chess finger in `build_chess_finger_v2.py` | https://shapely.readthedocs.io | BSD 3-Clause |
| Stockfish | Optional chess engine. Not included | https://stockfishchess.org | GPL 3.0 |
| Arduino Servo library | Servo signals in the firmware | https://docs.arduino.cc/libraries/servo/ | LGPL 2.1 |
| Flask | Web server on the Raspberry Pi | https://flask.palletsprojects.com | BSD 3-Clause |
| Picamera2 | Camera on the Raspberry Pi | https://github.com/raspberrypi/picamera2 | BSD 2-Clause |
| pySerial | Serial link from the Raspberry Pi to the Arduino | https://pyserial.readthedocs.io | BSD 3-Clause |
| OpenCV | Video stream of the server on the Raspberry Pi | https://opencv.org | Apache 2.0 |
| Ultralytics YOLO11 | Object detector tried at the start. Not used for chess | https://github.com/ultralytics/ultralytics | AGPL 3.0 |
| PyTorch | Ran the YOLO11 detector | https://pytorch.org | BSD 3-Clause |
| Python standard library | Web server of the control page (`http.server`), `tkinter`, `urllib`, `json` | https://www.python.org | PSF |

### Methods

| Method | Reference |
|---|---|
| Choosing a move by search and scoring | C. E. Shannon, "Programming a computer for playing chess," 1950 |
| Inverse kinematics | J. J. Craig, *Introduction to Robotics: Mechanics and Control* |
| Homography, camera pose from a plane | R. Hartley and A. Zisserman, *Multiple View Geometry in Computer Vision*; Z. Zhang, "A flexible new technique for camera calibration," 2000 |
| Least-squares fit of the joint calibration | D. W. Marquardt, "An algorithm for least-squares estimation of nonlinear parameters," 1963 |
| Inverse-distance blending of the corrections | D. Shepard, "A two-dimensional interpolation function for irregularly-spaced data," 1968 |
| Physics engine | E. Todorov, T. Erez and Y. Tassa, "MuJoCo: A physics engine for model-based control," 2012 |
