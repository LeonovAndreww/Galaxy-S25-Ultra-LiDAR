package com.vavin.vl53live;
/** по мере роста карты перестраиваем сетку реже, чтобы не мешать сканированию. */

// обновляем предпросмотр по нагрузке, иначе главным экспонатом станет тормозящий интерфейс.
final class MeshUpdatePolicy {
    private MeshUpdatePolicy() {
    }
    static int intervalMs(int confirmed) {
        if (confirmed < 1500) return 300;
        if (confirmed < 4500) return 420;
        if (confirmed < 10000) return 600;
        if (confirmed < 22000) return 850;
        return 1100;
    }
    static float previewStep(int confirmed) {
        if (confirmed < 2500) return .0075f;
        if (confirmed < 7500) return .009f;
        if (confirmed < 15000) return .011f;
        return .014f;
    }
}
