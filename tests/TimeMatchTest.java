package com.vavin.vl53live;
public class TimeMatchTest {
    public static void main(String[] args) {
        java.util.TreeMap<Long, Integer> p = new java.util.TreeMap<> ();
        p.put(100_000_000L, 1);
        p.put(133_000_000L, 2);
        if (TimeMatch.nearest(p, 100_000_000L).getValue() != 1 || TimeMatch.nearest(p, 125_000_000L).getValue() != 2
            || !TimeMatch.allowed(20_000_000L) || TimeMatch.allowed(- 20_000_001L)) throw new AssertionError("timestamp matching");
        System.out.println("TimeMatch tests passed");
    }
}
