# Arm Studio

## First-time setup on Windows

Use Python 3.11+ with Tk, Node.js 20+ and Git. Keep the arm-driver and beattest repositories side by side. From the beattest root, run the following in PowerShell. If you already have an arm-driver checkout, use a separate clean parent directory for this setup so you keep local work intact.

```powershell
git clone --no-checkout https://github.com/kidfromjupiter/arm-driver.git ../arm-driver
git -C ../arm-driver checkout --detach 9dd21c5632b8d63c64f7fa70d6dc292c2266c2ba
cd arm-viewer
python -m pip install -r requirements.txt
npm ci --ignore-scripts
```

Use **Start Arm Studio.cmd** for [live IMU setup and calibration](README-IMU.md). The new driver uses a 34-byte packet with the trigger state. Use a matching SteamVR driver build for optional forwarding. Live hardware and in-game operation still need verification.

## Recorded replay

Double-click Start.cmd to open the local viewer. Keep its terminal open. Ctrl+C in that terminal stops the viewer and releases the Windows read locks. The default address is http://127.0.0.1:8765/. Use Start.cmd --port 8766 if occupied.

Replay starts paused at the largest elbow bend (frame 74, zero-based index 73). Press Play to loop. Click the graph to seek, drag the model to rotate or scroll to zoom. Joint overlay shows the raw toolkit chain. The hand endpoint follows the straight 15 cm segment even when the modeled fingers curl. Enable Right saber and Tip trail to review the swing.

## Legacy direct serial preview

From this directory run `python -B viewer.py --serial COM4` with the correct port. Only one program can own the serial port. Close any other receiver client first. The viewer never sends to SteamVR. Press and release once at each prompt, holding straight down, right and forward in order. Allow at least half a second between presses. Another press restarts calibration. The serial path has been tested with injected right-side samples only.

## Data and limits

Windows read-sharing handles protect driver_toolkit Python files and test_data text captures during the session. No file attributes or repository settings are changed. Python bytecode writes are disabled.

The adapter imports the existing tk.py math, reads its length literal and uses the reader packet layout. Replay averages each calibration recording and assumes 50 Hz. The forward reference misses by up to 52.3 degrees. Repeat calibration in one session before relying on measurements. Angles measure direction changes, not axial roll. The shoulder is fixed. Skin deformation, palm alignment, finger grip and saber offset are visual estimates.

The local [MakeHuman mesh](https://github.com/makehumancommunity/makehuman/tree/master/makehuman/data/3dobjs) and [rig and weights](https://github.com/makehumancommunity/makehuman/tree/master/makehuman/data/rigs) supply the arm geometry. See the source asset headers for credits. mesh.py fits the arm, closes the shoulder and poses the fingers. Three.js renders the weighted vertices. No Blender or internet connection is needed at runtime.

Use the same Python environment as tk.py (NumPy, SciPy, matplotlib, Tk and pyserial). Three.js is installed locally by npm ci. To restore JS dependencies use npm ci. Run python -B test_studio.py and node test_studio.cjs to check guided calibration. Run python -B check.py for simulated receiver checks and node test.cjs for the Edge replay test. The latter regenerates the three preview PNGs here.
