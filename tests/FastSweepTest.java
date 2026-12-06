package com.vavin.vl53live;
/** быстрый режим принимает согласованные проходы, не ослабляя проверку неподвижной сцены. */
public class FastSweepTest {
    public static void main(String[] args) {
        long time = 100_000_000L;
        float[] q = {
            0, 0, 0, 1
        };
        ScanMap moving = new ScanMap();
        for (int k = 0; k < 3; k++) {
            moving.add(ScanMapTest.plane(time, 400, k), new float[] {
                k * .007f, 0, 0
            }, q, 200, 850, 45, false);
            time += 66_000_000L;
        }
        if (moving.size() < 32) throw new AssertionError("fast scan did not confirm from 3 independent coherent packets: "
            + moving.size());
        ScanMap stopped = new ScanMap();
        time = 100_000_000L;
        for (int k = 0; k < 3; k++) {
            stopped.add(ScanMapTest.plane(time, 400, k), new float[3], q, 200, 850, 45, false);
            time += 66_000_000L;
        }
        if (stopped.size() != 0) throw new AssertionError("stationary scans must still require four observations");
        // точный режим сохраняет узкий радиус объединения и правило четырёх наблюдений.
        ScanMap precise = new ScanMap();
        time = 100_000_000L;
        for (int k = 0; k < 3; k++) {
            precise.add(ScanMapTest.plane(time, 400, k), new float[] {
                k * .007f, 0, 0
            }, q, 200, 850, 45, false, false);
            time += 66_000_000L;
        }
        if (precise.size() != 0) throw new AssertionError("precise mode confirmed before four observations");
        // одинаковые пакеты не становятся новыми наблюдениями даже при движении.
        ScanMap repeated = new ScanMap();
        time = 100_000_000L;
        for (int k = 0; k < 9; k++) {
            repeated.add(ScanMapTest.plane(time, 400, 0), new float[] {
                k * .007f, 0, 0
            }, q, 200, 850, 45, false);
            time += 66_000_000L;
        }
        if (repeated.size() != 0) throw new AssertionError("metadata repeats were mistaken for fresh range packets");
        System.out.println("FastSweep v0.12: high-confidence moving patch confirmed in 3 packets, stationary and repeated-packet safety retained");
    }
}
