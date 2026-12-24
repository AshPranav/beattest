# Arm Studio • Connect and calibrate the right arm

**Use [Start Arm Studio.cmd](<Start Arm Studio.cmd>) for hardware tests.** The older Start.cmd opens recorded playback. You only need Arm Studio for calibration. Keep tk.py closed.

## Connect the device

1. Secure the three IMUs in the usual mounting positions on the right upper arm, forearm and hand. Power on the tracker. This assumes the tracker and receiver already have your project's firmware installed.
2. Plug the receiver ESP32 into the PC with a USB data cable. Close tk.py, serial monitors and any other program using its COM port.
3. Double-click **Start Arm Studio.cmd** in arm-viewer. Leave the terminal open. The local page opens at http://127.0.0.1:8766/.
4. Click **Refresh**, choose the receiver's COM port and click **Connect**. If several ports appear, unplug the receiver, refresh, then reconnect and refresh. Choose the port that reappears.
5. Wait for **3 IMUs** at the top right. Opening a port alone does not mean the tracker is sending data.

## Calibrate

Click **Start calibration** or double-press the tracker button within 0.45 seconds to start the guide. For each pose, keep your elbow and wrist straight, hold still, then click **Capture pose** with your other hand or press and release the tracker button. Use one method per step. Leave at least half a second between presses.

| Step | Hold your right arm |
| --- | --- |
| 1 • Down | At your side, pointing toward the floor |
| 2 • Right | Out to your right at shoulder height, like half a T |
| 3 • Forward | Straight ahead at shoulder height |

Keep your torso facing the same way and avoid rolling your wrist. Follow the prompt after each capture. The 3D arm appears after the third pose. If you miss a pose, click **Restart**. After calibration, **Recalibrate** or a double press starts the sequence again.

![Calibration screen with a simulated receiver](guide.png)

## Check the result

- Straighten your arm. Elbow bend should be near 0°. Bend it into an L and look for about 90°. Straighten your wrist to check for about 0° wrist deviation.
- Point forward. If the elbow reads close to zero but the arm points sideways, the bend can be right while the direction is wrong. Use **Top** or **Side** to check.
- **Largest direction miss** shows how far the most off-target sensor pointed from the requested pose after calibration. The down pose is aligned by design. The warning above 15° is a viewer hint. It does not measure the error in your elbow angle. The old recording's 52° miss is not applied to your live session.
- If the direction looks wrong, check the mounts and redo all three poses without restarting the tracker between poses. Calibration lasts for this connection only.
- Try **Joint overlay**, **Right saber** and **Tip trail** for slow test swings. The shoulder stays fixed and the fingers are modeled.

## Optional SteamVR test

Start SteamVR with your existing arm driver installed and active. A single tracker press sends a trigger after calibration. After checking the arm, click **Send to SteamVR**. Arm Studio sends the calibrated right wrist position and hand orientation through the same local UDP port 50000 used by tk.py. Check that the right controller moves in SteamVR before opening Beat Saber. The switch confirms sending only. It cannot confirm that SteamVR received the packets. It does not install the driver or calibrate the headset or game settings.

Click **Stop sending** and **Disconnect** when finished. Recalibrating also turns sending off. Closing only the browser tab leaves the server running. Press Ctrl+C in the launcher terminal to stop it and release the files and port.

## If something goes wrong

| Symptom | What to check |
| --- | --- |
| No receiver detected | Try a data cable and another USB port. Check Windows Device Manager under Ports and click Refresh. |
| Access denied or busy | Close the previous viewer, tk.py or serial monitor using the same port. |
| Waiting for right-arm data | Confirm the correct port, tracker power, right controller pairing and all three sensors. If unplugged, disconnect and reconnect in the app. |
| Poses too similar | Repeat the poses with the arm fully extended in each distinct direction. |
| Launcher cannot start | Use the Python environment that runs tk.py with NumPy, SciPy, Matplotlib, Tk and pyserial. Three.js is local to this folder. If port 8766 is occupied, run python -B studio.py --port 8767 from arm-viewer. |

The new launcher reads the original toolkit and uses its actual calibration stages, pose math and optional relay. No Blender or project file edits are required.
