/**
 * Reads AprilTag detections and field position from a Limelight 3A connected
 * directly to this computer (USB network interface or ethernet).
 *
 * The Limelight does the vision solving itself and serves results over HTTP,
 * so this only has to find the camera, optionally push a .fmap field map, and
 * print what comes back.
 *
 * No libraries needed. Run it straight from source:
 *
 *   java LimelightPosition.java --scan
 *   java LimelightPosition.java --ip 172.28.0.1
 *   java LimelightPosition.java --ip 172.28.0.1 --fieldmap ftc2025DECODE.fmap
 *   java LimelightPosition.java --ip 172.28.0.1 --raw
 *
 * If reported distance is off by a constant percentage, the camera is solving
 * against the wrong tag size. Give it the real one:
 *
 *   java LimelightPosition.java --ip 172.28.0.1 --tagsize-mm 170
 *
 * If the error is NOT a constant percentage, it is a calibration problem. Measure
 * at two or more distances and fit a correction (pairs are actual:reported, in cm):
 *
 *   java LimelightPosition.java --ip 172.28.0.1 --fit "50:75,150:212"
 */

import java.io.IOException;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.net.UnknownHostException;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.InterfaceAddress;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;

public class LimelightPosition {

    private static final int API_PORT = 5807;        // Limelight REST/JSON API
    private static final int DASHBOARD_PORT = 5801;  // Limelight web dashboard
    private static final double METERS_TO_INCHES = 39.3701;

    private static final HttpClient HTTP = HttpClient.newBuilder()
            .connectTimeout(Duration.ofSeconds(2))
            .build();

    public static void main(String[] args) throws Exception {
        String host = argValue(args, "--ip");
        String fieldmap = argValue(args, "--fieldmap");
        boolean raw = hasFlag(args, "--raw");
        boolean scan = hasFlag(args, "--scan");
        double hz = parseDouble(argValue(args, "--hz"), 4.0);

        // Reported distance scales linearly with the tag size the camera was told to
        // expect, so a mismatch shows up as a constant percentage error.
        double actualMm = parseDouble(argValue(args, "--tagsize-mm"), 0);
        double assumedMm = parseDouble(argValue(args, "--assumed-mm"), 165.1);
        double scale = actualMm > 0 ? actualMm / assumedMm : 1.0;
        if (scale != 1.0) {
            System.out.printf("Correcting distances x%.4f (tag is %.1f mm, camera assumes %.1f mm)%n",
                    scale, actualMm, assumedMm);
        }

        // Measure the real lens-to-tag distance, pass it here, and the reported value
        // reveals what tag size the camera is actually solving against.
        double calibrateCm = parseDouble(argValue(args, "--calibrate"), 0);
        if (calibrateCm > 0) {
            System.out.printf("Calibrating against a real distance of %.1f cm%n", calibrateCm);
        }

        // How far the outtake sits above the camera (negative if below), so the aim
        // angle is measured from the launch point rather than the lens.
        double outtakeOffsetCm = parseDouble(argValue(args, "--outtake-offset"), 0);
        if (outtakeOffsetCm != 0) {
            System.out.printf("Outtake is %.1f cm %s the camera%n",
                    Math.abs(outtakeOffsetCm), outtakeOffsetCm > 0 ? "above" : "below");
        }

        // A tag-size error is a pure scale factor. A calibration error also carries an
        // offset, so correcting it needs a fitted line rather than one multiplier.
        double slope = 1.0 / scale;
        double offset = 0.0;
        double[] fit = fitLine(argValue(args, "--fit"));
        if (fit != null) {
            slope = fit[0];
            offset = fit[1];
            System.out.printf("Applying fit: actual = (reported %+.2f) / %.4f%n", -offset, slope);
        }

        if (host == null || scan) {
            System.out.println("Looking for a Limelight...");
            host = discover();
            if (host == null) {
                System.err.println("""

                        No Limelight found.
                          - Is it powered? USB 2.0 from a PC may not supply enough current.
                          - Look for a new network adapter appearing when you plug it in.
                          - If you know the address, pass it with --ip.""");
                System.exit(1);
            }
            System.out.println("Found Limelight at " + host);
        }

        System.out.println("Dashboard: http://" + host + ":" + DASHBOARD_PORT);

        if (fieldmap != null) {
            uploadFieldmap(host, fieldmap);
        }

        String url = "http://" + host + ":" + API_PORT + "/results";
        long intervalMs = (long) (1000.0 / Math.max(hz, 0.1));
        System.out.println("Polling " + url + "  (Ctrl+C to stop)\n");

        while (true) {
            try {
                String body = get(url);
                if (raw) {
                    System.out.println(body.length() > 4000 ? body.substring(0, 4000) : body);
                } else {
                    describe(Json.parse(body), slope, offset, assumedMm, calibrateCm,
                            outtakeOffsetCm).forEach(System.out::println);
                }
            } catch (Exception e) {
                System.out.println("read failed: " + e.getMessage());
            }
            System.out.println("-".repeat(70));
            Thread.sleep(intervalMs);
        }
    }

    // ---------- Limelight ----------

    private static String get(String url) throws IOException, InterruptedException {
        HttpRequest request = HttpRequest.newBuilder(URI.create(url))
                .timeout(Duration.ofSeconds(2))
                .GET()
                .build();
        return HTTP.send(request, HttpResponse.BodyHandlers.ofString()).body();
    }

    /** Pushes the .fmap so the camera can turn tag sightings into a field position. */
    private static void uploadFieldmap(String host, String path) {
        try {
            byte[] payload = Files.readAllBytes(Path.of(path));
            Json.parse(new String(payload)); // fail fast on a malformed map

            HttpRequest request = HttpRequest.newBuilder(
                            URI.create("http://" + host + ":" + API_PORT + "/upload-fieldmap"))
                    .timeout(Duration.ofSeconds(10))
                    .header("Content-Type", "application/json")
                    .POST(HttpRequest.BodyPublishers.ofByteArray(payload))
                    .build();

            HttpResponse<String> response = HTTP.send(request, HttpResponse.BodyHandlers.ofString());
            String body = response.body();
            System.out.println("Field map upload -> HTTP " + response.statusCode() + " "
                    + (body.length() > 200 ? body.substring(0, 200) : body));
        } catch (Exception e) {
            System.err.println("Field map upload FAILED: " + e);
        }
    }

    // ---------- discovery ----------

    private static String discover() {
        List<String> candidates = new ArrayList<>();
        for (String name : new String[]{"limelight.local", "limelight-a.local"}) {
            try {
                candidates.add(InetAddress.getByName(name).getHostAddress());
            } catch (UnknownHostException ignored) {
                // mDNS not resolvable here; fall through to the fixed defaults.
            }
        }
        Collections.addAll(candidates, "172.28.0.1", "172.29.0.1", "10.0.0.11");

        for (String candidate : candidates) {
            if (portOpen(candidate, API_PORT, 350)) {
                return candidate;
            }
        }
        return sweepLocalSubnets();
    }

    /** Sweeps each local IPv4 /24 for the API port. */
    private static String sweepLocalSubnets() {
        ExecutorService pool = Executors.newFixedThreadPool(128);
        try {
            for (String prefix : localSubnetPrefixes()) {
                System.out.println("  sweeping " + prefix + "0/24 ...");
                List<Future<String>> futures = new ArrayList<>();
                for (int host = 1; host <= 254; host++) {
                    String address = prefix + host;
                    futures.add(pool.submit(() -> portOpen(address, API_PORT, 300) ? address : null));
                }
                for (Future<String> future : futures) {
                    try {
                        String found = future.get();
                        if (found != null) {
                            return found;
                        }
                    } catch (Exception ignored) {
                        // A failed probe just means that address is not the camera.
                    }
                }
            }
        } finally {
            pool.shutdownNow();
            try {
                pool.awaitTermination(1, TimeUnit.SECONDS);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
        return null;
    }

    private static List<String> localSubnetPrefixes() {
        List<String> prefixes = new ArrayList<>();
        try {
            for (NetworkInterface nic : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!nic.isUp() || nic.isLoopback()) {
                    continue;
                }
                for (InterfaceAddress address : nic.getInterfaceAddresses()) {
                    if (!(address.getAddress() instanceof java.net.Inet4Address)) {
                        continue;
                    }
                    String ip = address.getAddress().getHostAddress();
                    String prefix = ip.substring(0, ip.lastIndexOf('.') + 1);
                    if (!prefixes.contains(prefix)) {
                        prefixes.add(prefix);
                    }
                }
            }
        } catch (Exception ignored) {
            // Nothing enumerable; discovery will just report not-found.
        }
        return prefixes;
    }

    private static boolean portOpen(String host, int port, int timeoutMs) {
        try (Socket socket = new Socket()) {
            socket.connect(new InetSocketAddress(host, port), timeoutMs);
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    // ---------- output ----------

    private static List<String> describe(Object results, double slope, double offset,
                                         double assumedMm, double calibrateCm,
                                         double outtakeOffsetCm) {
        List<String> lines = new ArrayList<>();

        Object botpose = find(results, "botpose", "botpose_wpiblue", "botpose_orb");
        Object tagCount = find(results, "botpose_tagcount", "botposeTagCount");
        Object tagsRaw = find(results, "Fiducial", "fiducialResults", "Fiducials");

        List<Object> tags = new ArrayList<>();
        if (tagsRaw instanceof List<?> list) {
            tags.addAll(list);
        } else if (tagsRaw instanceof Map) {
            tags.add(tagsRaw);
        }

        if (tags.isEmpty()) {
            lines.add("no tag detected");
        }

        for (Object tag : tags) {
            if (!(tag instanceof Map<?, ?> map)) {
                continue;
            }
            String id = trimNumber(firstOf(map, "fID", "fiducialID", "id"));
            double tx = number(firstOf(map, "tx"), 0);
            double ty = number(firstOf(map, "ty"), 0);

            // Camera space first: with a bare camera there is no robot-space offset
            // configured, so t6t_rs can come back zeroed or meaningless.
            Object pose = firstOf(map, "t6t_cs", "t6t_rs");
            List<Double> xyz = numbers(pose);
            if (xyz.size() >= 3) {
                // Limelight camera space is [x, y, z] = [right, down, forward] in metres.
                // Confirmed against the camera: tx == atan(x / z).
                double rawSide = xyz.get(0) * 100.0;
                double rawVert = xyz.get(1) * 100.0;
                double rawForward = xyz.get(2) * 100.0;
                double rawRange = Math.sqrt(rawSide * rawSide + rawVert * rawVert
                        + rawForward * rawForward);

                // Scale the whole vector by one ratio so the geometry stays consistent.
                double correctedRange = (rawRange - offset) / slope;
                double ratio = rawRange > 0.01 ? correctedRange / rawRange : 1.0;
                double sideCm = rawSide * ratio;
                double vertCm = rawVert * ratio;
                double forwardCm = rawForward * ratio;

                lines.add(String.format(
                        "tag %s: fwd %6.1f cm (%5.1f in) | range %6.1f cm"
                                + " | side %+6.1f | vert %+6.1f cm | tx %6.2f ty %6.2f",
                        id, forwardCm, forwardCm / 2.54, correctedRange,
                        sideCm, vertCm, tx, ty));

                // Aim: vert is positive downwards, so a tag above the lens is -vert.
                // Ground distance assumes the camera is mounted level.
                double groundCm = Math.hypot(forwardCm, sideCm);
                double riseCm = -vertCm - outtakeOffsetCm;
                double aimDeg = Math.toDegrees(Math.atan2(riseCm, groundCm));
                lines.add(String.format(
                        "  aim: tip %s %5.1f deg | target %+6.1f cm vs outtake"
                                + " | ground %6.1f cm",
                        aimDeg >= 0 ? "UP  " : "DOWN", Math.abs(aimDeg), riseCm, groundCm));

                // Elements 3-5 are rotation in degrees about the same x/y/z axes:
                // about x = pitch (tag tilted up/down), about y = yaw (tag turned
                // left/right), about z = roll (tag spun in the image plane).
                if (xyz.size() >= 6) {
                    double pitch = xyz.get(3);
                    double yaw = xyz.get(4);
                    double roll = xyz.get(5);
                    lines.add(String.format(
                            "  facing: yaw %+6.1f | pitch %+6.1f | roll %+6.1f deg%s",
                            yaw, pitch, roll,
                            Math.abs(yaw) < 5 ? "   (square to camera)" : ""));
                }

                if (offset != 0.0 || slope != 1.0) {
                    lines.add(String.format(
                            "  -> camera reported fwd %.1f cm before correction", forwardCm));
                }

                // Work back from the camera's own number to the tag size that would make
                // it agree with the tape measure.
                if (calibrateCm > 0 && forwardCm > 0.01) {
                    lines.add(String.format(
                            "  -> camera says %.1f cm, actual %.1f cm | off by %+.0f%%"
                                    + " | implied tag size %.1f mm",
                            forwardCm, calibrateCm, (forwardCm / calibrateCm - 1) * 100,
                            assumedMm * calibrateCm / forwardCm));
                }
            } else {
                lines.add(String.format("tag %s: tx %6.2f  ty %6.2f  (no pose data)", id, tx, ty));
            }
        }

        // The camera always sends a botpose array; it is all zeros with no field map,
        // so tag count is what says whether the position is real.
        List<Double> pose = numbers(botpose);
        double mappedTags = tagCount instanceof Number n ? n.doubleValue() : 0;
        if (pose.size() >= 6 && mappedTags > 0) {
            lines.add(String.format(
                    "FIELD POSITION: x %7.2f in  y %7.2f in  heading %6.1f deg  (%.0f tags)",
                    pose.get(0) * METERS_TO_INCHES,
                    pose.get(1) * METERS_TO_INCHES,
                    pose.get(5),
                    mappedTags));
        } else if (!tags.isEmpty()) {
            lines.add("FIELD POSITION: none - tag is not in a loaded field map");
        }

        return lines;
    }

    // ---------- helpers ----------

    /** Limelight key names vary by firmware, so try several and look inside "Results". */
    private static Object find(Object data, String... keys) {
        if (!(data instanceof Map<?, ?> map)) {
            return null;
        }
        for (String key : keys) {
            if (map.containsKey(key)) {
                return map.get(key);
            }
        }
        return map.containsKey("Results") ? find(map.get("Results"), keys) : null;
    }

    private static Object firstOf(Map<?, ?> map, String... keys) {
        for (String key : keys) {
            if (map.containsKey(key)) {
                return map.get(key);
            }
        }
        return null;
    }

    private static List<Double> numbers(Object value) {
        List<Double> out = new ArrayList<>();
        if (value instanceof List<?> list) {
            for (Object item : list) {
                if (item instanceof Number n) {
                    out.add(n.doubleValue());
                }
            }
        }
        return out;
    }

    private static double number(Object value, double fallback) {
        return value instanceof Number n ? n.doubleValue() : fallback;
    }

    private static String trimNumber(Object value) {
        if (value instanceof Number n) {
            return String.valueOf((long) n.doubleValue());
        }
        return String.valueOf(value);
    }

    private static String argValue(String[] args, String name) {
        for (int i = 0; i < args.length - 1; i++) {
            if (args[i].equals(name)) {
                return args[i + 1];
            }
        }
        return null;
    }

    private static boolean hasFlag(String[] args, String name) {
        for (String arg : args) {
            if (arg.equals(name)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Least-squares fit of "actual:reported,actual:reported,..." pairs in cm.
     * Returns {slope, intercept} of reported = slope * actual + intercept.
     */
    private static double[] fitLine(String spec) {
        if (spec == null || spec.isBlank()) {
            return null;
        }
        List<double[]> points = new ArrayList<>();
        for (String pair : spec.split(",")) {
            String[] halves = pair.trim().split(":");
            if (halves.length == 2) {
                points.add(new double[]{
                        Double.parseDouble(halves[0].trim()),
                        Double.parseDouble(halves[1].trim())});
            }
        }
        if (points.size() < 2) {
            System.err.println("--fit needs at least two actual:reported pairs");
            return null;
        }

        double n = points.size();
        double sumActual = 0, sumReported = 0, sumProduct = 0, sumActualSquared = 0;
        for (double[] point : points) {
            sumActual += point[0];
            sumReported += point[1];
            sumProduct += point[0] * point[1];
            sumActualSquared += point[0] * point[0];
        }

        double denominator = n * sumActualSquared - sumActual * sumActual;
        if (Math.abs(denominator) < 1e-9) {
            System.err.println("--fit points must be at different distances");
            return null;
        }
        double slope = (n * sumProduct - sumActual * sumReported) / denominator;
        double intercept = (sumReported - slope * sumActual) / n;
        return new double[]{slope, intercept};
    }

    private static double parseDouble(String value, double fallback) {
        try {
            return value == null ? fallback : Double.parseDouble(value);
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    /** Minimal JSON reader, so this stays dependency-free. */
    static final class Json {
        private final String text;
        private int index;

        private Json(String text) {
            this.text = text;
        }

        static Object parse(String text) {
            Json parser = new Json(text);
            parser.skipWhitespace();
            return parser.readValue();
        }

        private Object readValue() {
            skipWhitespace();
            char c = text.charAt(index);
            return switch (c) {
                case '{' -> readObject();
                case '[' -> readArray();
                case '"' -> readString();
                case 't' -> readLiteral("true", Boolean.TRUE);
                case 'f' -> readLiteral("false", Boolean.FALSE);
                case 'n' -> readLiteral("null", null);
                default -> readNumber();
            };
        }

        private Map<String, Object> readObject() {
            Map<String, Object> map = new java.util.LinkedHashMap<>();
            index++; // '{'
            skipWhitespace();
            if (text.charAt(index) == '}') {
                index++;
                return map;
            }
            while (true) {
                skipWhitespace();
                String key = readString();
                skipWhitespace();
                index++; // ':'
                map.put(key, readValue());
                skipWhitespace();
                if (text.charAt(index) == ',') {
                    index++;
                } else {
                    index++; // '}'
                    return map;
                }
            }
        }

        private List<Object> readArray() {
            List<Object> list = new ArrayList<>();
            index++; // '['
            skipWhitespace();
            if (text.charAt(index) == ']') {
                index++;
                return list;
            }
            while (true) {
                list.add(readValue());
                skipWhitespace();
                if (text.charAt(index) == ',') {
                    index++;
                } else {
                    index++; // ']'
                    return list;
                }
            }
        }

        private String readString() {
            StringBuilder out = new StringBuilder();
            index++; // opening quote
            while (true) {
                char c = text.charAt(index++);
                if (c == '"') {
                    return out.toString();
                }
                if (c != '\\') {
                    out.append(c);
                    continue;
                }
                char escape = text.charAt(index++);
                switch (escape) {
                    case 'n' -> out.append('\n');
                    case 't' -> out.append('\t');
                    case 'r' -> out.append('\r');
                    case 'b' -> out.append('\b');
                    case 'f' -> out.append('\f');
                    case 'u' -> {
                        out.append((char) Integer.parseInt(text.substring(index, index + 4), 16));
                        index += 4;
                    }
                    default -> out.append(escape);
                }
            }
        }

        private Object readLiteral(String literal, Object value) {
            index += literal.length();
            return value;
        }

        private Double readNumber() {
            int start = index;
            while (index < text.length() && "+-.eE0123456789".indexOf(text.charAt(index)) >= 0) {
                index++;
            }
            return Double.valueOf(text.substring(start, index));
        }

        private void skipWhitespace() {
            while (index < text.length() && Character.isWhitespace(text.charAt(index))) {
                index++;
            }
        }
    }
}
