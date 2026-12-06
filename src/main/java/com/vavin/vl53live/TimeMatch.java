package com.vavin.vl53live;

import java.util.Map;
import java.util.NavigableMap;

// сопоставляем временные метки камеры и измерений.
final class TimeMatch {
    static final long MAX_NS = 20_000_000L;
    static <T> Map.Entry<Long, T> nearest(NavigableMap<Long, T> poses, long ts) {
        Map.Entry<Long, T> lo = poses.floorEntry(ts), hi = poses.ceilingEntry(ts);
        return lo == null ? hi: hi == null ? lo: ts - lo.getKey() <= hi.getKey() - ts ? lo: hi;
    }
    static boolean allowed(long delta) {
        return delta >= - MAX_NS && delta <= MAX_NS;
    }
}
