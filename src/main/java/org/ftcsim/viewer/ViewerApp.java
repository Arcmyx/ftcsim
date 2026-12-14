package org.ftcsim.viewer;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.application.Platform;
import javafx.geometry.Insets;
import javafx.scene.AmbientLight;
import javafx.scene.Group;
import javafx.scene.PerspectiveCamera;
import javafx.scene.PointLight;
import javafx.scene.Scene;
import javafx.scene.SceneAntialiasing;
import javafx.scene.SubScene;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.TextArea;
import javafx.scene.image.Image;
import javafx.scene.image.WritableImage;
import javafx.scene.input.KeyCode;
import javafx.scene.input.KeyEvent;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Pane;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.paint.PhongMaterial;
import javafx.scene.shape.Box;
import javafx.scene.shape.CullFace;
import javafx.scene.shape.MeshView;
import javafx.scene.shape.Sphere;
import javafx.scene.shape.TriangleMesh;
import javafx.scene.transform.Affine;
import javafx.scene.transform.Rotate;
import javafx.scene.transform.Translate;
import javafx.stage.Stage;
import org.ftcsim.config.ConfigLoader;
import org.ftcsim.config.SimConfig;
import org.ftcsim.hardware.BallCounter;
import org.ftcsim.runner.OpModeRunner;
import org.ftcsim.runner.SimTelemetry;
import org.ftcsim.sim.Ball;
import org.ftcsim.sim.BallType;
import org.ftcsim.sim.CameraSim;
import org.ftcsim.sim.Pose;
import org.ftcsim.sim.Simulator;

/**
 * JavaFX 3D viewer + controls. Field coordinates (x right, y up, z up-from-floor) are placed under
 * a root Affine that maps them into JavaFX's (x right, y down, z into screen) space.
 * Arg 0 (optional): path to sim-config.json.
 */
public class ViewerApp extends Application {
    private SimConfig cfg;
    private Simulator sim;
    private SimTelemetry tel;
    private OpModeRunner runner;
    private final Gamepad g1 = new Gamepad(), g2 = new Gamepad();
    private final Set<KeyCode> keys = new HashSet<>();

    private Group fieldRoot, robotGroup, ballLayer, wallGroup, glassRobot;
    private final Map<Integer, Sphere> ballNodes = new HashMap<>();
    private final Rotate rotY = new Rotate(0, Rotate.Y_AXIS);
    private final Rotate rotX = new Rotate(-50, Rotate.X_AXIS);
    private final Translate camT = new Translate(0, 0, -260);
    private double dragX, dragY;

    private Canvas llCanvas;
    private TextArea telArea;
    private Label statusLabel;
    private long lastUi;

    public static void main(String[] args) { launch(args); }

    @Override
    public void start(Stage stage) throws Exception {
        List<String> raw = getParameters().getRaw();
        Path path = Paths.get(raw.isEmpty() ? "sim-config.json" : raw.get(0));
        cfg = ConfigLoader.load(path);
        sim = new Simulator(cfg);
        sim.start();
        tel = new SimTelemetry();
        runner = new OpModeRunner(sim, tel, g1, g2);

        SubScene sub = build3D();
        Pane center = new Pane(sub);
        sub.widthProperty().bind(center.widthProperty());
        sub.heightProperty().bind(center.heightProperty());

        Button init = new Button("INIT"), start = new Button("START"), stop = new Button("STOP"), reset = new Button("RESET");
        for (Button b : new Button[]{init, start, stop, reset}) b.setFocusTraversable(false);
        init.setOnAction(e -> runner.init(cfg.opMode));
        start.setOnAction(e -> runner.start());
        stop.setOnAction(e -> runner.stop());
        reset.setOnAction(e -> { runner.stop(); sim.reset(); tel.reset(); });

        statusLabel = new Label();
        statusLabel.setStyle("-fx-font-family: monospace;");
        llCanvas = new Canvas(320, 240);
        telArea = new TextArea();
        telArea.setEditable(false);
        telArea.setFocusTraversable(false);
        telArea.setPrefRowCount(10);
        telArea.setStyle("-fx-font-family: monospace;");
        Label help = new Label("Keys: W/A/S/D left stick | J/L right stick x | I/K right stick y\n"
                + "F right bumper | G left bumper | arrows d-pad | Z/X/C/V a/b/x/y\n"
                + "Numpad 0 launch one ball | Numpad 1 launch all balls\n"
                + "Mouse: drag = orbit, scroll = zoom");
        help.setWrapText(true);

        VBox right = new VBox(8, new Label(cfg.opMode), new HBox(6, init, start, stop, reset),
                statusLabel, new Label("Limelight view"), llCanvas, new Label("Telemetry"), telArea, help);
        right.setPadding(new Insets(8));
        right.setPrefWidth(350);

        BorderPane root = new BorderPane();
        root.setCenter(center);
        root.setRight(right);

        Scene scene = new Scene(root, 1280, 780);
        scene.addEventFilter(KeyEvent.KEY_PRESSED, e -> {
            // keys.add is false for OS auto-repeat events, so launches fire once per physical press.
            if (keys.add(e.getCode())) onKeyDown(e.getCode());
            e.consume();
        });
        scene.addEventFilter(KeyEvent.KEY_RELEASED, e -> { keys.remove(e.getCode()); e.consume(); });
        stage.setTitle("FTC Sim");
        stage.setScene(scene);
        stage.setOnCloseRequest(e -> {
            runner.stop();
            sim.shutdown();
            Platform.exit();
            System.exit(0);
        });
        stage.show();

        new AnimationTimer() {
            @Override public void handle(long now) {
                updateInput();
                updateScene();
                drawLimelight();
                if (now - lastUi > 100_000_000L) {
                    lastUi = now;
                    updateText();
                }
            }
        }.start();
    }

    // ------------------------------------------------------------------ 3D scene
    private SubScene build3D() {
        double size = cfg.fieldSizeIn;
        Group world3D = new Group();

        fieldRoot = new Group();
        fieldRoot.getTransforms().add(new Affine(1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0));

        Box floor = new Box(size, size, 0.6);
        floor.setTranslateZ(-0.3);
        floor.getTransforms().add(new Rotate(180, Rotate.Z_AXIS));
        PhongMaterial floorMat = new PhongMaterial(Color.WHITE);
        Image fieldImg = loadDefaultFieldTexture();
        if (fieldImg != null) {
            floorMat.setDiffuseMap(fieldImg);
        } else {
            floorMat.setDiffuseMap(tileTexture((int) Math.max(1, Math.round(size / 24.0))));
        }
        floor.setMaterial(floorMat);
        fieldRoot.getChildren().add(floor);
        ballLayer = new Group();
        wallGroup = new Group();
        fieldRoot.getChildren().add(ballLayer);

        PhongMaterial wallMat = mat(Color.color(0.75, 0.78, 0.82, 0.55));
        double wt = 0.5, wh = 12;
        addBox(size + 2 * wt, wt, wh, 0, size / 2 + wt / 2, wh / 2, wallMat);
        addBox(size + 2 * wt, wt, wh, 0, -size / 2 - wt / 2, wh / 2, wallMat);
        addBox(wt, size, wh, size / 2 + wt / 2, 0, wh / 2, wallMat);
        addBox(wt, size, wh, -size / 2 - wt / 2, 0, wh / 2, wallMat);

        buildRobot();
        // Draw order matters for translucency: opaque things first, glass (walls, intake zone, FOV cone) last.
        fieldRoot.getChildren().addAll(robotGroup, wallGroup, glassRobot);
        world3D.getChildren().add(fieldRoot);

        AmbientLight amb = new AmbientLight(Color.gray(0.45));
        PointLight p1 = new PointLight(Color.gray(0.8));
        p1.setTranslateY(-400);
        p1.setTranslateZ(-120);
        PointLight p2 = new PointLight(Color.gray(0.4));
        p2.setTranslateY(-300);
        p2.setTranslateZ(200);
        p2.setTranslateX(200);
        world3D.getChildren().addAll(amb, p1, p2);

        PerspectiveCamera cam = new PerspectiveCamera(true);
        cam.setNearClip(1);
        cam.setFarClip(4000);
        cam.setFieldOfView(35);
        cam.getTransforms().addAll(rotY, rotX, camT);
        world3D.getChildren().add(cam);

        SubScene sub = new SubScene(world3D, 900, 700, true, SceneAntialiasing.BALANCED);
        sub.setFill(Color.web("#1b1e23"));
        sub.setCamera(cam);
        sub.setOnMousePressed(e -> { dragX = e.getSceneX(); dragY = e.getSceneY(); });
        sub.setOnMouseDragged(e -> {
            rotY.setAngle(rotY.getAngle() - (e.getSceneX() - dragX) * 0.4);
            rotX.setAngle(Math.max(-89, Math.min(-5, rotX.getAngle() - (e.getSceneY() - dragY) * 0.3)));
            dragX = e.getSceneX();
            dragY = e.getSceneY();
        });
        sub.setOnScroll(e -> camT.setZ(Math.max(-900, Math.min(-60, camT.getZ() + e.getDeltaY() * 0.5))));
        return sub;
    }

    private void buildRobot() {
        SimConfig.Robot r = cfg.robot;
        SimConfig.Limelight l = cfg.limelight;
        robotGroup = new Group();
        glassRobot = new Group();

        Box body = new Box(r.lengthIn, r.widthIn, r.heightIn);
        body.setMaterial(mat(Color.web("#8896a8")));
        body.setTranslateZ(1.0 + r.heightIn / 2);
        robotGroup.getChildren().add(body);

        double d = cfg.robot.wheelDiameterIn;
        PhongMaterial wm = mat(Color.web("#222222"));
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                Box w = new Box(d, 1.8, d);
                w.setMaterial(wm);
                w.setTranslateX(sx * (r.lengthIn / 2 - d / 2 - 0.3));
                w.setTranslateY(sy * (r.widthIn / 2 + 0.2));
                w.setTranslateZ(d / 2);
                robotGroup.getChildren().add(w);
            }
        }

        double x0 = r.lengthIn / 2 - r.intakeInsetIn, x1 = r.lengthIn / 2 + r.intakeReachIn;
        Box zone = new Box(x1 - x0, r.intakeWidthIn, 3);
        zone.setMaterial(mat(Color.color(0.1, 0.9, 0.3, 0.55)));
        zone.setTranslateX((x0 + x1) / 2);
        zone.setTranslateZ(1.5);
        glassRobot.getChildren().add(zone);

        Box cam = new Box(1.5, 2.5, 1.5);
        cam.setMaterial(mat(Color.ORANGE));
        cam.setTranslateX(l.mountX);
        cam.setTranslateY(l.mountY);
        cam.setTranslateZ(l.mountZ);
        robotGroup.getChildren().add(cam);

        // FOV pyramid: apex at the camera, four far corners at 60 in.
        CameraSim cs = sim.hardware().camera;
        TriangleMesh mesh = new TriangleMesh();
        float[] pts = new float[15];
        pts[0] = (float) l.mountX; pts[1] = (float) l.mountY; pts[2] = (float) l.mountZ;
        int[][] signs = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}};
        for (int k = 0; k < 4; k++) {
            double[] dir = cs.cornerDirRobot(signs[k][0], signs[k][1]);
            pts[3 + 3 * k] = (float) (l.mountX + 60 * dir[0]);
            pts[4 + 3 * k] = (float) (l.mountY + 60 * dir[1]);
            pts[5 + 3 * k] = (float) (l.mountZ + 60 * dir[2]);
        }
        mesh.getPoints().setAll(pts);
        mesh.getTexCoords().setAll(0f, 0f);
        mesh.getFaces().setAll(
                0, 0, 1, 0, 2, 0,
                0, 0, 2, 0, 3, 0,
                0, 0, 3, 0, 4, 0,
                0, 0, 4, 0, 1, 0);
        MeshView fov = new MeshView(mesh);
        fov.setCullFace(CullFace.NONE);
        fov.setMaterial(mat(Color.color(1.0, 0.9, 0.2, 0.12)));
        glassRobot.getChildren().add(fov);
    }

    private void addBox(double sx, double sy, double sz, double x, double y, double z, PhongMaterial m) {
        Box b = new Box(sx, sy, sz);
        b.setMaterial(m);
        b.setTranslateX(x);
        b.setTranslateY(y);
        b.setTranslateZ(z);
        wallGroup.getChildren().add(b);
    }

    private static PhongMaterial mat(Color c) {
        PhongMaterial m = new PhongMaterial(c);
        m.setSpecularColor(Color.gray(0.3));
        return m;
    }

    private static Image loadDefaultFieldTexture() {
        File f = new File("biobuzz-field.png");
        if (f.exists()) {
            try {
                return new Image(f.toURI().toString());
            } catch (Exception ignored) {}
        }
        return null;
    }

    private static Image tileTexture(int tiles) {
        int px = 1024;
        Canvas c = new Canvas(px, px);
        GraphicsContext g = c.getGraphicsContext2D();
        double t = px / (double) tiles;
        for (int i = 0; i < tiles; i++) {
            for (int j = 0; j < tiles; j++) {
                g.setFill(((i + j) % 2 == 0) ? Color.web("#4b5563") : Color.web("#566170"));
                g.fillRect(i * t, j * t, t, t);
            }
        }
        g.setStroke(Color.web("#2b3037"));
        g.setLineWidth(3);
        for (int i = 0; i <= tiles; i++) {
            g.strokeLine(i * t, 0, i * t, px);
            g.strokeLine(0, i * t, px, i * t);
        }
        WritableImage img = new WritableImage(px, px);
        c.snapshot(null, img);
        return img;
    }

    // ------------------------------------------------------------------ per-frame updates
    private float axis(KeyCode pos, KeyCode neg) {
        return (keys.contains(pos) ? 1f : 0f) - (keys.contains(neg) ? 1f : 0f);
    }

    /** One-shot (edge-triggered) key actions that are not gamepad state. */
    private void onKeyDown(KeyCode code) {
        BallCounter counter = sim.hardware().ballCounter;
        if (code == KeyCode.NUMPAD0) counter.launchOne();
        else if (code == KeyCode.NUMPAD1) counter.launchAll();
    }

    private void updateInput() {
        g1.left_stick_x = axis(KeyCode.D, KeyCode.A);
        g1.left_stick_y = axis(KeyCode.S, KeyCode.W);      // SDK: stick up = -1
        g1.right_stick_x = axis(KeyCode.L, KeyCode.J);
        g1.right_stick_y = axis(KeyCode.K, KeyCode.I);
        g1.right_bumper = keys.contains(KeyCode.F);
        g1.left_bumper = keys.contains(KeyCode.G);
        g1.dpad_up = keys.contains(KeyCode.UP);
        g1.dpad_down = keys.contains(KeyCode.DOWN);
        g1.dpad_left = keys.contains(KeyCode.LEFT);
        g1.dpad_right = keys.contains(KeyCode.RIGHT);
        g1.a = keys.contains(KeyCode.Z);
        g1.b = keys.contains(KeyCode.X);
        g1.x = keys.contains(KeyCode.C);
        g1.y = keys.contains(KeyCode.V);
    }

    private void updateScene() {
        Pose p = sim.pose();
        robotGroup.getTransforms().setAll(new Translate(p.x, p.y, 0), new Rotate(Math.toDegrees(p.heading), Rotate.Z_AXIS));
        glassRobot.getTransforms().setAll(new Translate(p.x, p.y, 0), new Rotate(Math.toDegrees(p.heading), Rotate.Z_AXIS));

        List<Ball> balls = sim.balls();
        Set<Integer> alive = new HashSet<>();
        for (Ball b : balls) {
            alive.add(b.id);
            if (!ballNodes.containsKey(b.id)) {
                Sphere s = new Sphere(b.radius, 24);
                s.setMaterial(mat(colorFor(b.type)));
                s.setTranslateX(b.x);
                s.setTranslateY(b.y);
                s.setTranslateZ(b.radius);
                ballLayer.getChildren().add(s);
                ballNodes.put(b.id, s);
            }
        }
        ballNodes.entrySet().removeIf(en -> {
            if (alive.contains(en.getKey())) return false;
            ballLayer.getChildren().remove(en.getValue());
            return true;
        });
    }

    private static Color colorFor(BallType t) {
        switch (t) {
            case POLLEN: return Color.web("#f5c400");
            case NECTAR_RED: return Color.web("#d62828");
            default: return Color.web("#1d4ed8");
        }
    }

    private void drawLimelight() {
        GraphicsContext g = llCanvas.getGraphicsContext2D();
        double W = cfg.limelight.widthPx, H = cfg.limelight.heightPx;
        double sx = llCanvas.getWidth() / W, sy = llCanvas.getHeight() / H;
        g.setFill(Color.web("#20242b"));
        g.fillRect(0, 0, llCanvas.getWidth(), llCanvas.getHeight());
        g.setStroke(Color.web("#555b66"));
        g.setLineWidth(1);
        g.strokeLine(cfg.limelight.crosshairX * sx, 0, cfg.limelight.crosshairX * sx, llCanvas.getHeight());
        g.strokeLine(0, cfg.limelight.crosshairY * sy, llCanvas.getWidth(), cfg.limelight.crosshairY * sy);
        CameraSim.Frame fr = sim.hardware().camera.lastAvailable();
        if (fr == null) return;
        for (CameraSim.Det d : fr.dets) {
            g.setFill(colorFor(d.type));
            g.fillOval(d.x0 * sx, d.y0 * sy, (d.x1 - d.x0) * sx, (d.y1 - d.y0) * sy);
            g.setStroke(Color.LIME);
            g.setLineWidth(1.5);
            g.strokeRect(d.x0 * sx, d.y0 * sy, (d.x1 - d.x0) * sx, (d.y1 - d.y0) * sy);
            g.setFill(Color.WHITE);
            g.fillText(String.format("%s %.0f%% ta=%.5f", d.className, d.conf * 100, d.ta), d.x0 * sx, Math.max(10, d.y0 * sy - 2));
        }
    }

    private void updateText() {
        Pose p = sim.pose();
        CameraSim cam = sim.hardware().camera;
        GoBildaPinpointDriver pp = sim.hardware().pinpoint;
        String ppStr = pp != null ? String.format("%nPinpoint: x=%.1fmm, y=%.1fmm, hd=%.1f° (%s)", 
                pp.getPosX(), pp.getPosY(), Math.toDegrees(pp.getHeading()), pp.getDeviceStatus()) : "";
        String err = runner.error() == null ? "" : "\n" + runner.error();
        BallCounter bc = sim.hardware().ballCounter;
        statusLabel.setText(String.format(
                "state: %s   t=%.1fs%npose: (%.1f, %.1f) %.0f deg%nballs left: %d   collected: P%d R%d B%d%nheld: %d/%d%ncamera: %.0f fps, pipeline %d%s%s",
                runner.state(), sim.simSeconds(), p.x, p.y, Math.toDegrees(p.heading),
                sim.world().remaining(), sim.world().collectedPollen(), sim.world().collectedRed(), sim.world().collectedBlue(),
                bc.getBallCount(), bc.getCapacity(),
                cam.getMeasuredFps(), cam.getPipeline(), ppStr, err));
        telArea.setText(String.join("\n", tel.latest()));
    }
}