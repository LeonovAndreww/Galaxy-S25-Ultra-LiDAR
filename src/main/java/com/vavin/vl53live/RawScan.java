package com.vavin.vl53live;

import java.io.*;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.zip.*;

/**
 * Records what a scan measured (ToF zones, ARCore depth, colour frames, all with poses) so the
 * model can be rebuilt later, for example with the neural network switched on.
 *
 * File: gzip stream of "S25RAW" + version + flags, then tagged records, ending with 'E'.
 */
final class RawScan {
    static final String EXT = ".s25raw";
    private static final String MAGIC = "S25RAW";
    private static final int VERSION = 1;
    static final int FLAG_DEPTH = 1, FLAG_ATLAS = 2;
    private static final byte TOF = 'T', CALIB = 'C', DEPTH = 'D', PHOTO = 'P', FULL = 'H', END = 'E';

    private static final int MAX_CALIBRATION_ZONES = 64, MAX_DEPTH_PIXELS = 4_000_000,
        MAX_PHOTO_BYTES = 8_000_000, MAX_FULL_PIXELS = 64_000_000, MAX_FULL_BYTES = 40_000_000;

    interface PhotoCodec {
        byte[] encode(int[] rgb, int w, int h);
        int[] decode(byte[] data, int w, int h);
    }

    static final class Header {
        final int version, flags;
        final float fov;
        final long started;
        Header(int version, int flags, float fov, long started) {
            this.version = version; this.flags = flags; this.fov = fov; this.started = started;
        }
        boolean depth() { return (flags & FLAG_DEPTH) != 0; }
        boolean atlas() { return (flags & FLAG_ATLAS) != 0; }
    }

    /** Writes records on its own thread; when the disk falls behind, depth frames are skipped first. */
    static final class Writer implements Closeable {
        private static final int MAX_PENDING = 48, RESERVED_SENSOR_SLOTS = 16;
        private Future<Boolean> completion;
        final File file;
        private final DataOutputStream out;
        private final ExecutorService io = Executors.newSingleThreadExecutor(r -> new Thread(r, "raw-scan"));
        private final AtomicInteger pending = new AtomicInteger();
        /** full photos waiting for the disk, in bytes: 48 of them would be 240 MB of heap */
        private final java.util.concurrent.atomic.AtomicLong pendingFull = new java.util.concurrent.atomic.AtomicLong();
        private static final long MAX_PENDING_FULL = 24L << 20;
        private final PhotoCodec codec;
        private volatile boolean failed, closed;
        volatile int tof, depth, photos, full, skipped;

        static Writer create(File directory, String prefix, int flags, float fov, PhotoCodec codec) throws IOException {
            File file = File.createTempFile(prefix + "_", EXT, directory);
            try {
                return new Writer(file, flags, fov, codec);
            } catch (IOException | RuntimeException e) {
                file.delete();
                throw e;
            }
        }

        Writer(File file, int flags, float fov, PhotoCodec codec) throws IOException {
            this.file = file;
            this.codec = codec;
            // fastest deflate level: JPEGs barely compress anyway, and the default level costs a
            // core (and heat) for every 5 MB full-resolution photo
            out = new DataOutputStream(new BufferedOutputStream(new GZIPOutputStream(new FileOutputStream(file), 1 << 16) {
                { def.setLevel(Deflater.BEST_SPEED); }
            }, 1 << 16));
            out.writeUTF(MAGIC);
            out.writeInt(VERSION);
            out.writeInt(flags);
            out.writeFloat(fov);
            out.writeLong(System.currentTimeMillis());
        }
        boolean ok() { return !failed && !closed; }

        private interface Job { void run(DataOutputStream o) throws IOException; }
        // Admission and the finalizer are scheduled under the writer monitor. Only
        // the I/O worker touches the stream after its header is written.
        private boolean submit(Job job, boolean bulk) {
            return submit(job, bulk, () -> {});
        }

        private boolean submit(Job job, boolean bulk, Runnable release) {
            if (!ok()) return false;
            int limit = bulk ? MAX_PENDING - RESERVED_SENSOR_SLOTS : MAX_PENDING;
            if (pending.get() >= limit) { skipped++; return false; }
            pending.incrementAndGet();
            io.execute(() -> {
                try { if (!failed) job.run(out); }
                catch (IOException | RuntimeException e) { failed = true; }
                finally {
                    release.run();
                    pending.decrementAndGet();
                }
            });
            return true;
        }

        synchronized void tof(DepthFrame f, float[] t, float[] q, int near, int limit, float angle, boolean fast) {
            int[] mm = f.mm.clone(), flags = f.flags.clone();
            float[] tt = t.clone(), qq = q.clone();
            long ts = f.timeNs;
            if (submit(o -> {
                o.writeByte(TOF);
                o.writeLong(ts);
                writeFloats(o, tt); writeFloats(o, qq);
                o.writeInt(near); o.writeInt(limit); o.writeFloat(angle); o.writeBoolean(fast);
                for (int i = 0; i < 64; i++) { o.writeShort(mm[i]); o.writeByte(flags[i]); }
            }, false)) tof++;
        }
        synchronized void calibration(float[] tofM, float[] arM, int n) {
            float[] a = Arrays.copyOf(tofM, n), b = Arrays.copyOf(arM, n);
            submit(o -> {
                o.writeByte(CALIB);
                o.writeInt(n);
                writeFloats(o, a); writeFloats(o, b);
            }, false);
        }
        synchronized void depth(long ts, short[] depthMm, byte[] conf, short[] dense, int w, int h, float fx, float fy, float cx, float cy,
                   float[] t, float[] q) {
            if (submit(o -> {
                o.writeByte(DEPTH);
                o.writeLong(ts);
                o.writeInt(w); o.writeInt(h);
                o.writeFloat(fx); o.writeFloat(fy); o.writeFloat(cx); o.writeFloat(cy);
                writeFloats(o, t); writeFloats(o, q);
                writeShorts(o, depthMm);
                o.write(conf);
                o.writeBoolean(dense != null);
                if (dense != null) writeShorts(o, dense);
            }, true)) depth++;
        }
        synchronized void photo(PhotoMesh.Frame f) {
            if (submit(o -> {
                byte[] jpeg = codec.encode(f.rgb, PhotoMesh.W, PhotoMesh.H);
                if (jpeg == null) return;
                o.writeByte(PHOTO);
                o.writeLong(f.ts);
                writeFloats(o, f.t); writeFloats(o, f.q);
                o.writeFloat(f.fx); o.writeFloat(f.fy); o.writeFloat(f.cx); o.writeFloat(f.cy);
                o.writeInt(jpeg.length);
                o.write(jpeg);
            }, true)) photos++;
        }
        /** A full-resolution camera frame, already JPEG: for photogrammetry on a PC. */
        synchronized boolean fullPhoto(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy, int w, int h, byte[] jpeg) {
            float[] tt = t.clone(), qq = q.clone();
            if (pendingFull.get() + jpeg.length > MAX_PENDING_FULL) { skipped++; return false; }
            pendingFull.addAndGet(jpeg.length);
            if (submit(o -> {
                o.writeByte(FULL);
                o.writeLong(ts);
                writeFloats(o, tt); writeFloats(o, qq);
                o.writeFloat(fx); o.writeFloat(fy); o.writeFloat(cx); o.writeFloat(cy);
                o.writeInt(w); o.writeInt(h);
                o.writeInt(jpeg.length);
                o.write(jpeg);
            }, true, () -> pendingFull.addAndGet(-jpeg.length))) { full++; return true; }
            pendingFull.addAndGet(-jpeg.length);
            return false;
        }
        private synchronized Future<Boolean> complete(boolean keep) {
            if (completion != null) return completion;
            closed = true;
            completion = io.submit(() -> {
                try {
                    if (keep && !failed) out.writeByte(END);
                } catch (IOException e) {
                    failed = true;
                } finally {
                    try { out.close(); }
                    catch (IOException e) { failed = true; }
                }
                boolean saved = keep && !failed && tof > 0;
                if (!saved) file.delete();
                return saved;
            });
            io.shutdown();
            return completion;
        }

        private static boolean await(Future<Boolean> completion) {
            try { return completion.get(30, TimeUnit.SECONDS); }
            catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            catch (TimeoutException | ExecutionException e) {
                // Never close the stream from the waiter while the writer still owns it.
            }
            return false;
        }

        /** Reports success only once the I/O worker has drained and closed the file. */
        boolean finish() {
            return await(complete(true));
        }

        /** Discards an unfinished scan. Closing an already finalized scan is a no-op. */
        @Override public void close() {
            await(complete(false));
        }
    }

    interface Sink {
        void tof(DepthFrame f, float[] t, float[] q, int near, int limit, float angle, boolean fast);
        void calibration(float[] tof, float[] ar, int n);
        void depth(short[] depth, byte[] conf, short[] dense, int w, int h, float fx, float fy, float cx, float cy, float[] t, float[] q);
        void photo(PhotoMesh.Frame f);
        /** full-resolution frames are only for the PC; the app skips them */
        default void fullPhoto(long ts, float[] t, float[] q, float fx, float fy, float cx, float cy, int w, int h, byte[] jpeg) {}
        /** returns false to stop reading */
        boolean progress(long read, long total);
    }

    static Header header(File file) throws IOException {
        try (DataInputStream in = open(file)) { return header(in); }
    }
    private static DataInputStream open(File file) throws IOException {
        return new DataInputStream(new BufferedInputStream(new GZIPInputStream(new FileInputStream(file), 1 << 16), 1 << 16));
    }
    private static Header header(DataInputStream in) throws IOException {
        if (!MAGIC.equals(in.readUTF())) throw new IOException("not a raw scan");
        int version = in.readInt();
        if (version != VERSION) throw new IOException("unsupported raw scan version " + version);
        return new Header(version, in.readInt(), in.readFloat(), in.readLong());
    }

    /** Replays a file into the sink. A truncated file (app killed mid-scan) replays what is there. */
    static Header read(File file, Sink sink, PhotoCodec codec) throws IOException {
        long total = Math.max(1, file.length());
        try (FileInputStream fin = new FileInputStream(file);
             DataInputStream in = new DataInputStream(new BufferedInputStream(new GZIPInputStream(fin, 1 << 16), 1 << 16))) {
            Header h = header(in);
            int records = 0;
            while (true) {
                int tag;
                try { tag = in.readByte(); }
                catch (EOFException e) { break; }
                if (tag == END) break;
                try {
                    if (tag == TOF) {
                        long ts = in.readLong();
                        float[] t = readFloats(in, 3), q = readFloats(in, 4);
                        int near = in.readInt(), limit = in.readInt();
                        float angle = in.readFloat();
                        boolean fast = in.readBoolean();
                        int[] mm = new int[64], flags = new int[64];
                        for (int i = 0; i < 64; i++) { mm[i] = in.readShort() & 0xffff; flags[i] = in.readByte(); }
                        sink.tof(DepthFrame.of(ts, mm, flags), t, q, near, limit, angle, fast);
                    }
                    else if (tag == CALIB) {
                        int n = in.readInt();
                        checkSize(n, MAX_CALIBRATION_ZONES, "calibration");
                        sink.calibration(readFloats(in, n), readFloats(in, n), n);
                    }
                    else if (tag == DEPTH) {
                        in.readLong();
                        int w = in.readInt(), hh = in.readInt();
                        int pixels = checkDimensions(w, hh, MAX_DEPTH_PIXELS, "depth");
                        float fx = in.readFloat(), fy = in.readFloat(), cx = in.readFloat(), cy = in.readFloat();
                        float[] t = readFloats(in, 3), q = readFloats(in, 4);
                        short[] d = readShorts(in, pixels);
                        byte[] c = new byte[pixels];
                        in.readFully(c);
                        short[] dense = in.readBoolean() ? readShorts(in, pixels) : null;
                        sink.depth(d, c, dense, w, hh, fx, fy, cx, cy, t, q);
                    }
                    else if (tag == PHOTO) {
                        long ts = in.readLong();
                        float[] t = readFloats(in, 3), q = readFloats(in, 4);
                        float fx = in.readFloat(), fy = in.readFloat(), cx = in.readFloat(), cy = in.readFloat();
                        int n = in.readInt();
                        checkSize(n, MAX_PHOTO_BYTES, "photo");
                        byte[] jpeg = new byte[n];
                        in.readFully(jpeg);
                        int[] rgb = codec.decode(jpeg, PhotoMesh.W, PhotoMesh.H);
                        if (rgb != null) sink.photo(new PhotoMesh.Frame(ts, t, q, fx, fy, cx, cy, rgb));
                    }
                    else if (tag == FULL) {
                        long ts = in.readLong();
                        float[] t = readFloats(in, 3), q = readFloats(in, 4);
                        float fx = in.readFloat(), fy = in.readFloat(), cx = in.readFloat(), cy = in.readFloat();
                        int w = in.readInt(), hh = in.readInt(), n = in.readInt();
                        checkDimensions(w, hh, MAX_FULL_PIXELS, "full photo dimensions");
                        checkSize(n, MAX_FULL_BYTES, "full photo");
                        byte[] jpeg = new byte[n];
                        in.readFully(jpeg);
                        sink.fullPhoto(ts, t, q, fx, fy, cx, cy, w, hh, jpeg);
                    }
                    else throw new IOException("bad record " + tag);
                }
                catch (EOFException e) { break; }
                if (++records % 32 == 0 && !sink.progress(fin.getChannel().position(), total)) break;
            }
            return h;
        }
    }

    private static int checkDimensions(int w, int h, int max, String kind) throws IOException {
        long pixels = w > 0 && h > 0 ? (long) w * h : 0;
        checkSize(pixels, max, kind);
        return (int) pixels;
    }

    private static void checkSize(long n, int max, String kind) throws IOException {
        if (n <= 0 || n > max) throw new IOException("bad " + kind + " size");
    }

    /** Raw scans live in the app's own folder; only the newest few are kept. */
    static File[] list(File dir) {
        File[] files = dir == null ? null : dir.listFiles((d, n) -> n.endsWith(EXT));
        if (files == null) return new File[0];
        Arrays.sort(files, (a, b) -> Long.compare(b.lastModified(), a.lastModified()));
        return files;
    }
    static void prune(File dir, int keep) {
        File[] files = list(dir);
        for (int i = keep; i < files.length; i++) files[i].delete();
    }

    private static void writeFloats(DataOutputStream o, float[] v) throws IOException { for (float x : v) o.writeFloat(x); }
    private static void writeShorts(DataOutputStream o, short[] v) throws IOException {
        byte[] b = new byte[v.length * 2];
        for (int i = 0; i < v.length; i++) { b[2 * i] = (byte) (v[i] >> 8); b[2 * i + 1] = (byte) v[i]; }
        o.write(b);
    }
    private static float[] readFloats(DataInputStream in, int n) throws IOException {
        float[] v = new float[n];
        for (int i = 0; i < n; i++) v[i] = in.readFloat();
        return v;
    }
    private static short[] readShorts(DataInputStream in, int n) throws IOException {
        byte[] b = new byte[n * 2];
        in.readFully(b);
        short[] v = new short[n];
        for (int i = 0; i < n; i++) v[i] = (short) ((b[2 * i] << 8) | (b[2 * i + 1] & 0xff));
        return v;
    }
}
