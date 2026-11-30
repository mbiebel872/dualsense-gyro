# DualSense Gyro for vJoy

Use a wired DualSense as one virtual controller in Windows. Both sticks, the
D-pad, buttons, triggers, and three gyro axes are available together.

## Install on x64 Windows 10 or 11

1. Extract the ZIP into a folder and open **Install.cmd**.
2. Follow the signed vJoy setup prompts if vJoy is missing.
3. Plug the DualSense in over USB, open **DualSense Gyro** from the Start menu,
   and click **Start**.

Setup downloads the official embeddable x64 Python runtime into
`%LOCALAPPDATA%\DualSenseGyro` and checks its SHA-256 against Python.org.
It downloads the signed vJoy installer from BrunnerInnovation when needed.
An existing compatible vJoy device is reused. On a fresh driver installation
setup configures the default device. On an existing installation it can create
a profile in a free slot. Device configuration may prompt for administrator
permission.

The app window displays calibration prompts, gyro angles, raw sensor counts,
and the eight vJoy axis values. Click **Stop** to center and release the virtual
controller. Setup saves the vJoy device choice for the app.

If Windows marks the extracted setup script as downloaded, review the script
and use **Properties → Unblock** on `Install.ps1` before running the launcher.
`Install.cmd -Plan` shows the setup plan without installing anything.

## Controls

| Input | Unified vJoy output |
| --- | --- |
| Left stick | X / Y |
| Right stick | Rx / Ry |
| Gyro | Z / Rz / Slider |
| L2 / R2 | Dial, negative for L2 and positive for R2, centered when released |
| D-pad | Continuous POV |
| Face buttons, shoulders, and stick clicks | vJoy buttons |

Press mic mute to turn gyro on or off. Hold the controller still during each
calibration. The script centers the gyro at the current pose. When running the
script directly, press Ctrl+C in the console to exit.

Run `joy.cpl` and open **vJoy Device → Properties** to check the output.
With Python and vJoy already installed, the utility also runs directly.

```powershell
py -3 .\DualSenseGyro.py --unified --device 1
py -3 .\DualSenseGyro.py --self-test
```

## Dependencies and references

- [Python 3.14.10 for Windows](https://www.python.org/downloads/release/python-31410/)
- [Signed vJoy 2.2.2.0 for Windows 10 and 11](https://github.com/BrunnerInnovation/vJoy/releases/tag/v2.2.2.0)
- [DualSense USB report layout](https://github.com/nondebug/dualsense)
