# Orange Pi setup: the camera computer

## Read this first

**What this is:** how to set up the Orange Pi so it finds AprilTags in camera pictures and sends the results to the roboRIO.

**Who it is for:** anyone setting up cameras. You do not need to have done any other example or guide first. You do need the robot to be wired and powered (setup step 0 in examples/00_00_robotsettings).

**What you need:**

- The Orange Pi (Orange Pi 5 or similar, as chosen by the team), a microSD card (32 GB or bigger), and a card reader for the laptop
- One or two USB cameras (global shutter cameras are best, for example the Arducam OV9281)
- A regulated 5 V power supply for the Pi, rated for the current the Pi model needs (check its manual), not wired straight to the PDH
- One Ethernet cable from the Pi to the robot's radio or the network switch
- A Windows laptop with internet access
- A printed AprilTag, and a printed calibration board (step 6)
- A ruler or tape measure, a pen, and the checklist at the end of this page

## Where the pieces are

Everything the Pi does is done by PhotonVision, a program made by another team and already built. You do not write or copy any Python onto the Pi. You install PhotonVision, then fill in settings on a web page. The only code you write is on the roboRIO, and it is already in this project.

| Computer | What runs on it | Where it comes from | What it does |
|---|---|---|---|
| Orange Pi | PhotonVision | Downloaded and flashed onto the microSD card (step 1) | Reads the camera pictures, finds the AprilTags, works out where the camera is, and publishes the results on the robot network |
| roboRIO | This project | Your laptop: py -m robotpy deploy | Reads the results (easyswerve/vision/vision.py), corrects the robot's position, and drives the wheels (aim, drive to a tag, autos) |

The two computers are joined only by the network cable. The link between them is the camera name: the name you type in PhotonVision must be exactly the name in CAMERAS in robot_settings.py.

## Steps

### 1. Put PhotonVision on the microSD card

1. On the laptop, open the PhotonVision releases page (search for PhotonVision releases on GitHub). Pick the newest release, or the version your mentor chose. Write the version number in the checklist.
2. Download the image file for your Orange Pi model. The file name ends in .img.xz and names the model, for example OrangePi5.
3. Download and install balenaEtcher (free) on the laptop.
4. Put the microSD card in the reader. Start balenaEtcher, press Flash from file, pick the downloaded .img.xz file, pick the microSD card, and press Flash. Wait until it says it finished. Pick the right drive: Etcher erases it.
5. Put the card into the Orange Pi.

### 2. Connect and power the Pi

1. Plug the Ethernet cable from the Pi into the robot's radio (or the switch that connects to the radio).
2. Plug the cameras into the Pi's USB ports.
3. Power the Pi from the regulated 5 V supply. Wait about 2 minutes the first time.
4. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug the laptop into the same switch.

### 3. Open the PhotonVision page

1. On the laptop open a web browser and type: http://photonvision.local:5800
2. If the page does not open, use the Pi's address instead (the static one from step 4, or ask a mentor to look it up on the radio's page), followed by :5800, for example http://10.12.34.11:5800 with your own team number.
3. You see the PhotonVision page with a Dashboard, Cameras, Settings and Documentation tab. The names of the tabs and buttons can differ a little between versions.

### 4. Settings: team number and network

1. Open the Settings tab.
2. Type your team number in the team number box.
3. Under networking, set the IP mode to static and enter an address of the form 10.TE.AM.11 (team number 1234 gives 10.12.34.11). A fixed address means the Pi is always found at the same place. Follow PhotonVision's networking guide for the exact boxes.
4. Press Save. The Pi may restart its network. Reopen the page at the new address.
5. Write the PhotonVision version shown on the Settings page in the checklist.

### 5. Name each camera

1. Open the Cameras tab. Each camera appears as a card.
2. Give each camera a short name with no spaces. For the default robot_settings.py use front for the camera on the front and back for the camera on the back.
3. Write the names in the checklist, exactly as typed. Capital letters count.
4. In robot_settings.py, the name in CAMERAS must be exactly the same. If you chose different names, change them there. Example 47 checks this for you.

### 6. Calibrate each camera

A camera lens bends the picture a little. Calibration measures that, so distances come out right. Without it the robot's position will be wrong.

1. Print the calibration board that PhotonVision's calibration page offers (a chessboard or charuco pattern). Print it at 100 percent size, with no scaling. Tape it flat on a stiff board. Measure one square with a ruler and check it matches what the page says.
2. On the Cameras tab pick the resolution you will use during matches (for example 1280 x 720), and write it in the checklist. Calibrate at that same resolution: if you change the resolution later, calibrate again.
3. Follow the calibration steps on the page: hold the board in front of the camera and take about 12 pictures with the board at different angles and distances. Press Calculate.
4. Look at the error number it reports. Smaller is better; PhotonVision's documentation says what a good value is. If it is large, redo it with a flatter board and sharper pictures.
5. Write the error number in the checklist.

### 7. Set up the AprilTag pipeline

1. On the Dashboard pick a camera.
2. Set the pipeline type to AprilTag.
3. Set the tag family to 36h11 (the family used by the game).
4. Turn on 3D mode.
5. Turn on multi-target estimation (the box says "Do Multi-Target Estimation"), so the Pi combines all the tags it sees into one position.
6. Hold the printed AprilTag in front of the camera. The page should outline it and show its number. If it does not, check that the camera sees a bright, flat, undamaged tag and that the exposure is not too bright or dark.
7. Repeat for the other camera.

### 8. Match the roboRIO to the Pi

1. In pyproject.toml remove the # in front of photonlibpy, and make its version the same as the PhotonVision version in the checklist.
2. In robot_settings.py set VISION_ENABLED = True.
3. In the VS Code terminal run (needs internet): py -m robotpy sync
4. Measure where each camera is on the robot and enter it in CAMERAS (docs/VISION.md, section 4).
5. Copy example 47 onto the robot: copy examples\47_piconnection\robot.py robot.py, then py -m robotpy deploy.
6. Read the console. All three lines should be good: the Pi on the network, your camera names published, and each camera connected. Fix anything it flags using the example's README.

### 9. Check that it works end to end

1. Example 32 shows what each camera sees.
2. Example 33 compares the wheels-only position with the camera-corrected one.
3. Example 38 aims the robot at a tag and holds a distance, and example 45 searches for a tag and drives to it. These are the examples that move the robot using the cameras.

## Checklist

Fill this in and keep it with the robot. It is the first thing to check when vision stops working.

| Item | Value |
|---|---|
| PhotonVision version on the Pi | |
| photonlibpy version in pyproject.toml (must match) | |
| Pi's address (static) | |
| Team number set on the Pi | |
| Camera 1 name (exactly) | |
| Camera 2 name (exactly) | |
| Resolution used | |
| Calibration error, camera 1 | |
| Calibration error, camera 2 | |
| Pipeline: AprilTag, 36h11, 3D on, multi-target on | yes / no |
| Names match robot_settings.py (example 47) | yes / no |
| Camera positions measured and entered | yes / no |

## When something goes wrong

| What you see | Likely cause and fix |
|---|---|
| The web page will not open | The laptop is not on the robot network, the Pi is not powered or booted (wait 2 minutes), or the address is wrong. Check the Pi's power light and the Ethernet link light. |
| Example 47 line 1 shows no Pi | The Ethernet cable is not in the radio or switch, or the team number on the Pi is wrong. |
| Example 47 line 3 says NOT on the Pi | The name in robot_settings.py is not the same as in PhotonVision. Fix one so they match exactly. |
| Example 47 says name found but no pictures | Camera unplugged, or the photonlibpy version does not match the PhotonVision version. |
| Tags found, but the robot position jumps | Camera not calibrated at the resolution in use, or the camera position in robot_settings.py is not measured (docs/VISION.md, section 4). |
| Works, then the Pi restarts in the middle of a drive | The Pi's power dips. Use a regulated supply on its own wire, and check the connectors. |

[Back to the vision guide](../docs/VISION.md)
