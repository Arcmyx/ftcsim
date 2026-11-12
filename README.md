# ftcsim — FTC OpMode + Limelight 3A simulator (plain Java, Windows)

## Run
Needs JDK 17+.

**3D viewer (JavaFX via Gradle):** open this folder in Android Studio (File > Open), let Gradle sync
(Gradle JVM = 17+), then run Gradle task `application > run`, or run `org.ftcsim.viewer.ViewerApp`.
Working directory must be this folder (it reads `sim-config.json`).

**Headless (no JavaFX, no Gradle):** PowerShell, from this folder:

    $f = Get-ChildItem -Recurse src -Filter *.java | Where-Object { $_.FullName -notmatch 'viewer' } | ForEach-Object FullName
    javac -encoding UTF-8 -d out $f
    java -cp out org.ftcsim.app.HeadlessMain sim-config.json --seconds 30

## Viewer controls
INIT / START / STOP / RESET buttons. Keyboard = gamepad1:
W/A/S/D left stick, J/L right stick x, I/K right stick y, F right bumper, G left bumper,
arrows d-pad, Z/X/C/V = a/b/x/y. Mouse drag = orbit, scroll = zoom.
INIT always resets the field (balls, pose, hardwareMap) and re-creates your OpMode.

## Your OpMode
`src/main/java/org/firstinspires/ftc/teamcode/testopmodes/HiveVision.java` is a verbatim copy.
Replace it with your file (same package) or point `opMode` in sim-config.json at another class.
Only the SDK APIs shimmed here exist; anything else will not compile until a shim is added.

## sim-config.json
Ball diameters, robot dimensions, intake zone, Limelight mount (x/y/z, tilt, yaw, roll), FOV,
resolution, fps, latency, class ids/names, ball layout (explicit list or seeded random),
extra hardwareMap motors, wheel driveSign. Units: inches/degrees.

## Pipeline modelled
camera frame at `fps` -> pinhole projection of every ball -> bounding box (clamped to image)
-> tx/ty/ta/corners -> held for capture+targeting latency -> Control Hub poll at setPollRateHz
-> LLResult (controlHubTimeStamp = poll time, so getStaleness() = ms since poll).

## Not verified against real hardware (check before trusting)
- getStaleness() unit (assumed ms) and whether the SDK subtracts latency.
- Detector `conf` scale (sim emits 0..1), txp/typ sign/origin (sim: offset from crosshair, typ + = up),
  `pts` corner order (sim: TL, TR, BR, BL), pipelineType string, class names.
- ta is percent of image area, taken from the clamped bounding box.
- Mecanum model is X-pattern roller only; no wheel slip, no robot-ball or robot-wall bounce (walls clamp).
