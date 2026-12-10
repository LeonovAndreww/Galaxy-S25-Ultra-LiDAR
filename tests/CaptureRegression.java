package com.vavin.vl53live;

import java.io.File;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;

/** Desktop regression for JPEG ownership and pose matching, using real scan files. */
public final class CaptureRegression {
    private static final long SECOND = 1_000_000_000L;
    private static final byte[] JPEG = {1, 2, 3};
    private static final float[] T = {0, 0, 0}, Q = {0, 0, 0, 1};

    private static void require(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static float[] pose(float x) {
        return new float[]{x,0,0,0,0,0,1,500,501,150,151};
    }

    private static RawScan.Writer writer(File directory) throws Exception {
        RawScan.Writer writer = RawScan.Writer.create(directory, "same_second", 0, 45, null);
        writer.tof(DepthFrame.of(SECOND, new int[64], new int[64]), T, Q, 120, 1400, 45, false);
        return writer;
    }

    public static void main(String[] args) throws Exception {
        File directory = Files.createTempDirectory("s25-capture").toFile();
        RawScan.Writer first = writer(directory), second = writer(directory);
        require(!first.file.equals(second.file), "same-second recordings must not reuse a path");
        FullPhotoGate gate = new FullPhotoGate();
        try {
            gate.begin(first);
            gate.observe(SECOND, pose(0), true);
            require(gate.claim(SECOND - 1) == null, "older JPEG must not satisfy a request");
            FullPhotoGate.Shot waiting = gate.claim(SECOND + 1);
            require(waiting != null, "new JPEG can wait for its exact pose");
            require(gate.claim(SECOND + 2) == null, "at most one retained JPEG");
            FutureTask<Integer> queued = new FutureTask<>(() -> gate.store(waiting, 320, 240, JPEG));
            Thread worker = new Thread(queued);
            worker.start();
            long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(1);
            while (worker.getState() != Thread.State.TIMED_WAITING && !queued.isDone()
                    && System.nanoTime() < deadline) Thread.yield();
            require(worker.getState() == Thread.State.TIMED_WAITING, "old callback is waiting for its pose");

            gate.stop();
            gate.begin(second);
            // Reuse the timestamp deliberately: the old claim must not see this pose/writer.
            gate.observe(SECOND + 1, pose(1), true);
            require(queued.get(2, TimeUnit.SECONDS) == 0, "stopped callback must be rejected");
            require(gate.count() == 0, "old callback must not affect new scan count");

            FullPhotoGate.Shot newShot = gate.claim(SECOND + 1);
            require(newShot != null, "new session can claim its JPEG");
            require(gate.store(newShot, 320, 240, JPEG) == 1, "new session accepts its own photo");
            require(gate.store(newShot, 320, 240, JPEG) == 0, "same photo cannot be stored twice");
            gate.observe(2 * SECOND + 1, pose(2), true);
            FullPhotoGate.Shot reconfigured = gate.claim(2 * SECOND + 1);
            require(reconfigured != null, "second view becomes eligible");
            gate.cameraClosed();
            require(gate.store(reconfigured, 320, 240, JPEG) == 0, "old camera callback invalidated");
            require(gate.count() == 1, "camera reconfiguration must not reset scan count");
            gate.observe(3 * SECOND + 1, pose(3), true);
            gate.observe(3 * SECOND + 2, pose(3), false);
            require(gate.claim(3 * SECOND + 2) == null, "moving frame cancels pending request");

            require(second.finish(), "new scan finalizes");
            gate.observe(4 * SECOND + 1, pose(4), true);
            FullPhotoGate.Shot closedWriter = gate.claim(4 * SECOND + 1);
            require(closedWriter != null, "simulate a writer closing after photo reservation");
            require(gate.store(closedWriter, 320, 240, JPEG) == 0 && gate.count() == 1 && gate.missed() == 1,
                    "writer rejection is not counted as a retained photo");

            gate.stop();
            require(first.finish(), "old scan finalizes");
            require(photos(first.file).isEmpty(), "old scan contains no cross-session photo");
            require(photos(second.file).equals(List.of(SECOND + 1)), "new file contains exactly its own photo");
        } finally {
            first.close();
            second.close();
            first.file.delete();
            second.file.delete();
            directory.delete();
        }
        System.out.println("Capture regression checks passed");
    }

    private static List<Long> photos(File file) throws Exception {
        List<Long> photos = new ArrayList<>();
        RawScan.read(file, new RawScan.Sink() {
            public void tof(DepthFrame f,float[] t,float[] q,int near,int limit,float angle,boolean fast) {}
            public void calibration(float[] tof,float[] ar,int n) {}
            public void depth(short[] d,byte[] c,short[] dense,int w,int h,float fx,float fy,float cx,float cy,float[] t,float[] q) {}
            public void photo(PhotoMesh.Frame photo) {}
            public void fullPhoto(long ts,float[] t,float[] q,float fx,float fy,float cx,float cy,int w,int h,byte[] jpeg) {
                photos.add(ts);
                require(t[0] == 1 && fy == 501 && cx == 150 && w == 320 && java.util.Arrays.equals(jpeg, JPEG),
                        "serialized JPEG preserves camera metadata");
            }
            public boolean progress(long read,long total) { return true; }
        }, null);
        return photos;
    }
}
