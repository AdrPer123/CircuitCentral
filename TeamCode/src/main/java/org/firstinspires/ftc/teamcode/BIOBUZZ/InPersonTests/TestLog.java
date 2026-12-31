package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Saves the data of one test run as a CSV file, so nobody has to copy numbers off the screen.
 *
 * Files go in /sdcard/InPersonTests on the Control Hub, named by test and run number, for example
 * flywheel_burst_run03.csv. An older file is never overwritten. There is no date in the name because
 * the Control Hub's clock can be wrong.
 *
 * File layout: lines starting with # (program, branch, settings, results), one header row, then the rows.
 *
 * Rows stay in memory until save(), so call save() when a run ends and again in stop(), never every loop.
 * To copy the files to the laptop: adb pull /sdcard/InPersonTests
 */
public class TestLog {

    /** The git branch this code is on. Change it if the code moves to another branch. */
    public static final String GIT_BRANCH = "in-person-tests";
    public static final int MAX_ROWS = 20000;

    private static final String FOLDER_NAME = "InPersonTests";

    private final String testName;
    private final String columns;
    private final List<String> commentLines = new ArrayList<>();
    private final List<String> rows = new ArrayList<>();
    private File file = null;           // picked at the first save
    private boolean hasUnsavedData = false;
    private boolean rowsWereDropped = false;
    private String saveStatus = "not saved yet";

    /**
     * @param testName    start of the file name, for example "flywheel_burst"
     * @param programName the program's name on the Driver Station
     * @param columns     the header row, with units in the names. The first one must be time_s.
     */
    public TestLog(String testName, String programName, String columns) {
        this.testName = testName;
        this.columns = columns;
        addNote("program", programName);
        addNote("git_branch", GIT_BRANCH);
    }

    /** Adds a "# name: value" line at the top of the file. Use it for settings, labels and results. */
    public void addNote(String name, Object value) {
        commentLines.add("# " + name + ": " + String.valueOf(value).replace('\n', ' '));
        hasUnsavedData = true;
    }

    /** Adds one finished CSV row. After MAX_ROWS rows, new ones are dropped and the screen says so. */
    public void addRow(String row) {
        if (isFull()) {
            rowsWereDropped = true;
            return;
        }
        rows.add(row);
        hasUnsavedData = true;
    }

    /** Changes the newest row, for example to mark a shot as a misfire. */
    public void replaceLastRow(String row) {
        if (rows.isEmpty()) return;
        rows.set(rows.size() - 1, row);
        hasUnsavedData = true;
    }

    public boolean isFull() {
        return rows.size() >= MAX_ROWS;
    }

    /** Writes the whole file. Does nothing if there are no rows, or nothing changed since the last save. */
    public void save() {
        if (rows.isEmpty() || !hasUnsavedData) return;
        try {
            File folder = new File(AppUtil.ROOT_FOLDER, FOLDER_NAME);
            if (!folder.isDirectory() && !folder.mkdirs()) {
                throw new IOException("could not create " + folder.getPath());
            }
            if (file == null) file = nextFreeFile(folder);

            // Write a temporary file first: if the app dies halfway, the last good save is still there.
            File temporary = new File(folder, file.getName() + ".tmp");
            try (BufferedWriter out = new BufferedWriter(new FileWriter(temporary, false))) {
                for (String line : commentLines) out.write(line + "\n");
                if (rowsWereDropped) out.write("# warning: stopped collecting at " + MAX_ROWS + " rows\n");
                out.write(columns + "\n");
                for (String row : rows) out.write(row + "\n");
            }
            if (!temporary.renameTo(file)) {
                // Some file systems won't replace an existing file. This file is our own earlier save.
                if (file.exists() && !file.delete()) throw new IOException("could not replace " + file.getName());
                if (!temporary.renameTo(file)) throw new IOException("could not rename " + temporary.getName());
            }

            hasUnsavedData = false;
            saveStatus = "SAVED";
        } catch (IOException | RuntimeException e) {
            saveStatus = "SAVE FAILED: " + e.getMessage();
        }
    }

    /** One line for the screen: file name, rows, and whether it saved. */
    public String status() {
        String name = file == null ? testName + "_run??" : file.getName();
        String state = hasUnsavedData && saveStatus.equals("SAVED") ? "SAVED, newer rows not saved yet" : saveStatus;
        String full = isFull() ? " | FULL: stopped collecting at " + MAX_ROWS + " rows" : "";
        return String.format(Locale.US, "%s | %d rows | %s%s", name, rows.size(), state, full);
    }

    /** One CSV cell. A missing reading (NaN) becomes an empty cell. */
    public static String cell(double value, int decimals) {
        if (Double.isNaN(value)) return "";
        return String.format(Locale.US, "%." + decimals + "f", value);
    }

    /** One more than the highest run number in the folder, so run numbers always go up. */
    private File nextFreeFile(File folder) throws IOException {
        String prefix = testName + "_run";
        String ending = ".csv";
        String[] names = folder.list();
        if (names == null) throw new IOException("could not read " + folder.getPath());
        int highest = 0;
        for (String name : names) {
            if (!name.startsWith(prefix) || !name.endsWith(ending)) continue;
            try {
                highest = Math.max(highest,
                        Integer.parseInt(name.substring(prefix.length(), name.length() - ending.length())));
            } catch (NumberFormatException e) {
                // Someone renamed this file, so it has no run number. Skip it.
            }
        }
        return new File(folder, String.format(Locale.US, "%s%02d%s", prefix, highest + 1, ending));
    }
}
