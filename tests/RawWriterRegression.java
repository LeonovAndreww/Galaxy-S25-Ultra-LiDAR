package com.vavin.vl53live;

import java.io.File;
import java.nio.file.Files;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;

/** Exercises the writer queue and finalization with a blocked disk-side job. */
public final class RawWriterRegression {
    public static void main(String[] args) throws Exception {
        File directory = Files.createTempDirectory("s25-writer").toFile();
        CountDownLatch started = new CountDownLatch(1), release = new CountDownLatch(1);
        RawScan.PhotoCodec codec = new RawScan.PhotoCodec() {
            public byte[] encode(int[] data, int w, int h) {
                started.countDown();
                try {
                    if (!release.await(4, TimeUnit.SECONDS)) throw new IllegalStateException("test stalled");
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    throw new IllegalStateException(e);
                }
                return new byte[]{1};
            }
            public int[] decode(byte[] data, int w, int h) { return null; }
        };
        RawScan.Writer writer = RawScan.Writer.create(directory, "bounded", 0, 45, codec);
        float[] t = {0,0,0}, q = {0,0,0,1};
        try {
            PhotoMesh.Frame photo = new PhotoMesh.Frame(1,t,q,500,500,250,250,
                                                        new int[PhotoMesh.W * PhotoMesh.H]);
            writer.photo(photo);
            check(started.await(2, TimeUnit.SECONDS), "consumer entered blocked job");
            for (int i = 0; i < 256; i++) writer.photo(photo);
            check(writer.photos == 32 && writer.skipped == 225, "photos cannot fill reserved slots");
            for (int i = 0; i < 256; i++)
                writer.tof(DepthFrame.of(i, new int[64], new int[64]), t, q, 120, 1400, 45, false);
            check(writer.tof == 16 && writer.skipped == 465, "sensor frames also have a hard ceiling");

            FutureTask<Boolean> task = new FutureTask<>(writer::finish);
            new Thread(task).start();
            long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(2);
            while (writer.ok() && System.nanoTime() < deadline) Thread.yield();
            check(!writer.ok() && !task.isDone(), "finish seals admission while the stream drains");
            writer.tof(DepthFrame.of(999, new int[64], new int[64]), t, q, 120, 1400, 45, false);
            check(writer.tof == 16, "no records can queue after the end marker");
            release.countDown();
            check(task.get(2, TimeUnit.SECONDS), "finalizer works even when the queue was full");
            check(writer.finish(), "finish is idempotent");
            writer.close();
            check(writer.file.isFile(), "close does not erase a finished scan");
            int[] replayed = {0};
            RawScan.read(writer.file, new RawScan.Sink() {
                public void tof(DepthFrame f,float[] t,float[] q,int near,int limit,float angle,boolean fast) { replayed[0]++; }
                public void calibration(float[] tof,float[] ar,int n) {}
                public void depth(short[] d,byte[] c,short[] dense,int w,int h,float fx,float fy,float cx,float cy,float[] t,float[] q) {}
                public void photo(PhotoMesh.Frame p) {}
                public boolean progress(long read,long total) { return true; }
            }, codec);
            check(replayed[0] == 16, "all admitted sensor records are readable");
        } finally {
            release.countDown();
            writer.close();
            writer.file.delete();
            directory.delete();
        }
        System.out.println("Raw writer regression checks passed");
    }

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }
}
