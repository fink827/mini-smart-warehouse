# Overhead camera

A camera above the board checks that every robot is where the controller thinks it is. The dashboard warns when a robot is more than 0.4 cells (64 mm) off its route, or stands facing the wrong way, for a second. It only warns: robots keep driving until you press Pause.

It uses printed ArUco markers ([markers.pdf](markers.pdf)):

| Markers | Where |
| --- | --- |
| 4 corners | On the board: 80 mm outside columns 0 and 6, halfway between rows 0 and 1 (top) and rows 4 and 5 (bottom) |
| 1 per robot | On top, centred above the wheel axle, "FRONT" towards the front |
| 1 per pod | On top, in the middle. A pod hides the robot under it, so the pod's marker stands in for a robot that carries one |

The corner markers show how the board lies in the picture. Raised markers look shifted away from the middle (a pod near the edge by almost half a cell); knowing the camera's height corrects that.

Setting it up:

1. `pip install -r requirements-camera.txt` (OpenCV, about 100 MB; nothing else needs it)
2. Print the sheet at 100% and check its 100 mm line with a ruler. Cut along the gray lines and keep the white border: the camera needs it.
3. Measure the four values under "Overhead camera" in `warehouse/config.py`.
4. `python -m camera.check` takes a picture and says what it sees. In `results/camera-check.jpg`, the green lines must lie on the tape.
5. `python -m controller.live --camera 0`

In drawn pictures of the board the positions are right to within 4 mm. In 16 simulated hours with uneven speeds, stuck robots and about 1,500 lost connections there was no false alarm. It hasn't seen a real board yet, and lens distortion isn't corrected.
